#!/usr/bin/env python3
import time
import json
import asyncio
import websockets
import argparse
import http
import os
import signal
import ssl
import sys
from urllib.parse import parse_qs, urlparse

import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.utilities import remove_ros_args
from rclpy.executors import ExternalShutdownException

import traceback

# all the phones/browsers currently connected
CLIENTS = set()
LOOP = None
# set from the command line in main()
ARGS = None

# states the robot can be in
VALID_STATES = {
    "idle",
    "delivered",
    "navigation",
    "autonomous_recovery",
    "waiting_for_intervention",
    "assisted_recovery",
    "cancellation",
    }

# the one shared robot state; the robot's supervisor owns it (via /supervision/event), the bridge only relays it
STATE = {
    "robot_id":  "unknown",
    "state": "idle",
    "mission_status": "Waiting for the robot",
    "location": "unknown",
    "destination": None,
    "failure_reason": None,
    "destinations": [],
    "alt_destinations": [],
    "last_command": None,
    "last_ack": "Waiting for the robot",
    "mock": False,
    "updated_at": time.time(),
    }

# the ros node
class SupervisionBridgeNode(Node):
    def __init__(self):
        super().__init__("supervision_web_bridge")
        # transient local: the supervisor's latest state arrives even if it was published before the bridge started
        self.create_subscription(String, "/supervision/event", self.on_supervisor_event,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(String, "/supervision/operator_command", 10)
    
    # listen for status messages from robot
    def on_supervisor_event(self, msg: String):
        event = json.loads(msg.data)
        prev_state = STATE["state"]
        # the supervisor repeats its state every second; only changes go to the phones
        changed = any(STATE.get(key) != value for key, value in event.items() if key != "updated_at")
        STATE.update(event)
        STATE["updated_at"] = time.time()
        if not changed:
            return
        
        msg_type = (
            "intervention_event"
            if STATE["state"] == "waiting_for_intervention" and prev_state != "waiting_for_intervention"
            else "state_update"
            )
        if LOOP is not None:
            asyncio.run_coroutine_threadsafe(
                broadcast({"type": msg_type, "payload": STATE}),
                LOOP,
                )
    
    # send commands to robot
    def publish_operator_command(self, cmd: dict):
        out = String()
        out.data = json.dumps(cmd)
        self.cmd_pub.publish(out)

# send a message to every connected client
async def broadcast(payload: dict):
    # if nobody connected, do nothing
    if len(CLIENTS) == 0:
        return
    message = json.dumps(payload)
    # send message to all live clients (handle dead ones with return_exceptions)
    await asyncio.gather(*(client.send(message) for client in CLIENTS), return_exceptions=True)

# fake a block route to test alerting
async def trigger_mock_failure():
    STATE["state"] = "waiting_for_intervention"
    STATE["mission_status"] = "Route obstructed"
    STATE["location"] = "Main St (South Side)"
    STATE["failure_reason"] = "Autonomous recovery failure after too many attempts"
    STATE["updated_at"] = time.time()
    await broadcast({"type": "intervention_event", "payload": STATE})

# receive operator command
async def apply_command(cmd: dict, ros_node: SupervisionBridgeNode):
    action = cmd.get("action")
    STATE["last_command"] = action
    STATE["updated_at"] = time.time()
    # the robot decides whether it can carry out the command (start_mission, retry_goal, alt_destination,
    # abort_mission); its next event updates STATE, including the acknowledgement in last_ack
    ros_node.publish_operator_command({"action": action, "destination": cmd.get("destination")})
    
# run once per connected client
async def handle_client(websocket, ros_node: SupervisionBridgeNode):
    # with a token set, the page must connect with ?token=<token>
    if ARGS.token and parse_qs(urlparse(websocket.path).query).get("token", [""])[0] != ARGS.token:
        await websocket.close(4001, "unauthorized")
        return
    CLIENTS.add(websocket)
    # print ("client joined", len(CLIENTS))
    try:
        # start by giving new client current state
        await websocket.send(json.dumps({"type": "state_update", "payload": STATE}))
        # listen for messages until they leave
        async for raw_msg in websocket:
            data = json.loads(raw_msg)
            msg_type = data.get("type")
            if msg_type == "command":
                await apply_command(data, ros_node)
            # the mock messages change the shown state without the robot; only for testing the UI with --mock
            elif msg_type == "simulate_failure" and ARGS.mock:
                await trigger_mock_failure()
            elif msg_type == "reset_normal" and ARGS.mock:
                # return to normal driving
                STATE["state"] = "navigation"
                STATE["mission_status"] = f"Delivering to {STATE['destination']}"
                STATE["failure_reason"] = None
                STATE["last_ack"] = "Reset to normal navigation"
                STATE["updated_at"] = time.time()
                await broadcast({"type": "state_update", "payload": STATE})
    except websockets.ConnectionClosed:
        # a phone that sleeps or drops off the network leaves without a close handshake
        pass
    finally:
        # clean up on disconnection
        CLIENTS.discard(websocket)

# run a background thread to process ros callbacks
def start_ros_spin(ros_node: SupervisionBridgeNode):
    try:
        rclpy.spin(ros_node)
    except ExternalShutdownException:
        # main() shut rclpy down on exit
        pass
    except Exception:
        traceback.print_exc()

# serve the app's page on the same port; WebSocket upgrades go on to handle_client
def serve_page(path, request_headers):
    if request_headers.get("Upgrade", "").lower() == "websocket":
        return None
    if urlparse(path).path not in ("/", "/index.html"):
        return http.HTTPStatus.NOT_FOUND, [], b"not found\n"
    with open(os.path.join(ARGS.web_root, "index.html"), "rb") as page:
        return http.HTTPStatus.OK, [("Content-Type", "text/html; charset=utf-8")], page.read()

def parse_args():
    parser = argparse.ArgumentParser(description="WebSocket bridge between the delivery app and the robot's supervisor")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token", default=os.environ.get("SUPERVISION_TOKEN", ""),
                        help="access token the app must send as ?token=...; empty allows anyone on the network")
    parser.add_argument("--cert", default="", help="TLS certificate (PEM); with --key, serves https/wss")
    parser.add_argument("--key", default="", help="TLS private key (PEM)")
    parser.add_argument("--web-root", default=os.path.dirname(os.path.abspath(__file__)), help="folder with index.html")
    parser.add_argument("--mock", default="false", help="true enables the UI's mock failure buttons")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    args.mock = args.mock.lower() in ("true", "1", "yes")
    return args

# start the server
async def main():
    global LOOP
    LOOP = asyncio.get_running_loop()
    STATE["mock"] = ARGS.mock
    rclpy.init()
    ros_node = SupervisionBridgeNode()
    # stop cleanly on Ctrl-C and on SIGTERM (docker stop, systemd, launch's shutdown); this replaces rclpy's
    # handlers, which would end ROS but leave the server running (SIGTERM) or crash out of asyncio (Ctrl-C)
    stop = LOOP.create_future()
    for stop_signal in (signal.SIGINT, signal.SIGTERM):
        LOOP.add_signal_handler(stop_signal, lambda: stop.done() or stop.set_result(None))
    
    spin_thread = threading.Thread(target=start_ros_spin, args=(ros_node,), daemon=True)
    spin_thread.start()
    
    try:
        # use 0.0.0.0 so a phone on the same wifi can reach it using this machines ip
        tls = None
        if ARGS.cert and ARGS.key:
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(ARGS.cert, ARGS.key)
        async with websockets.serve(lambda ws, path=None: handle_client(ws, ros_node), ARGS.host, ARGS.port,
                                    process_request=serve_page, ssl=tls):
            scheme = "https" if tls else "http"
            print(f"ROS 2 WebSocket bridge: open {scheme}://<this machine>:{ARGS.port}/ "
                  f"({'token required' if ARGS.token else 'no token: anyone on the network can command the robot'})", flush=True)
            await stop
    finally:
        # Ctrl-C in a terminal reaches the bridge twice (from the terminal, then passed on by ros2 launch);
        # keep ignoring it after asyncio closes, or a late second one kills the exiting process
        LOOP.remove_signal_handler(signal.SIGINT)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        # end the ROS thread first (rclpy.spin returns once rclpy is shut down), then destroy the node
        rclpy.try_shutdown()
        spin_thread.join(timeout=2.0)
        ros_node.destroy_node()

if __name__ == "__main__":
    ARGS = parse_args()
    asyncio.run(main())