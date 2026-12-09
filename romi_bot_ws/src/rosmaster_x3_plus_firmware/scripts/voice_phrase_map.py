#!/usr/bin/env python3
"""Maps the Yahboom voice module's phrase IDs to what it actually says, by ear, saving as it goes.

It plays a phrase (AA 55 FF <ID> FB at 115200 baud) and asks what you heard:

    text + Enter    records it and plays the next ID
    Enter alone     records the ID as silent and plays the next
    r               plays it again
    b               goes back one ID (shows what was recorded) and plays it
    g 0x60          goes to an ID and plays it
    q               quits (everything answered is already saved)

Every answer is written to the JSON file at once, and a run picks up at the first ID not yet answered, so it
can be stopped and resumed. Standard library only: runs on the Jetson's own Python (the user in group dialout),
with the robot's launch stopped or the voice node not running.

    python3 voice_phrase_map.py                          IDs 0x51-0x8A, into ~/voice_phrases.json
    python3 voice_phrase_map.py --recheck                only the IDs recorded as silent, again
    python3 voice_phrase_map.py --say 0x58               speaks one phrase and exits ("I am ready" here)
    python3 voice_phrase_map.py --listen 30              prints what the module sends for 30 s (say "Hi Yahboom":
                                                         AA 55 03 00 FB when its serial link works)
    python3 voice_phrase_map.py --first 0x01 --last 0x50 --file phrases.json --port /dev/x3_voice
"""
import argparse
import glob
import json
import os
import select
import termios
import time

SILENT = ""


def find_port():
    """The voice module's CH340 (USB 1a86:7522), whatever ttyUSB number it has."""
    for tty in sorted(glob.glob("/sys/class/tty/ttyUSB*")):
        usb = os.path.realpath(os.path.join(tty, "device", "..", ".."))
        try:
            with open(os.path.join(usb, "idVendor")) as vendor, open(os.path.join(usb, "idProduct")) as product:
                if vendor.read().strip() == "1a86" and product.read().strip() == "7522":
                    return "/dev/" + os.path.basename(tty)
        except OSError:
            continue
    return None


class VoiceModule:
    def __init__(self, path):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = attributes[1] = attributes[3] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[4] = attributes[5] = termios.B115200
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)

    def speak(self, phrase):
        os.write(self.fd, bytes([0xAA, 0x55, 0xFF, phrase, 0xFB]))

    def listen(self, seconds):
        """Prints what the module sends for `seconds`, as hex."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ready, _, _ = select.select([self.fd], [], [], 0.2)
            if ready:
                print(time.strftime("%H:%M:%S"), os.read(self.fd, 256).hex(" ").upper(), flush=True)


def load(path):
    try:
        with open(path) as file:
            return {int(key, 16): value for key, value in json.load(file).items()}
    except FileNotFoundError:
        return {}


def save(path, phrases):
    """Writes atomically, sorted by ID, so the file is always whole."""
    temporary = path + ".tmp"
    with open(temporary, "w") as file:
        json.dump({f"0x{key:02X}": phrases[key] for key in sorted(phrases)}, file, indent=2)
        file.write("\n")
    os.replace(temporary, path)


def recheck(module, phrases, path, silent):
    """Plays each silent ID again: text records it, Enter alone keeps it silent, r again, b back, q quits."""
    print(f"rechecking {len(silent)} silent IDs; answers in {path}")
    print("type what you heard + Enter | Enter alone: still silent | r: again | b: back | q: quit")
    index = 0
    while 0 <= index < len(silent):
        current = silent[index]
        module.speak(current)
        try:
            answer = input(f"0x{current:02X} [was: {phrases[current] or 'silent'}]> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        command = answer.lower()
        if command == "q":
            break
        if command == "r":
            continue
        if command == "b":
            index = max(0, index - 1)
            continue
        phrases[current] = answer
        save(path, phrases)
        index += 1
    heard = sum(1 for value in phrases.values() if value)
    print(f"saved {len(phrases)} IDs ({heard} with a phrase) in {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", help="the voice module's serial port (found by its USB ID when left out)")
    parser.add_argument("--first", default="0x51", help="first ID (default 0x51)")
    parser.add_argument("--last", default="0x8A", help="last ID (default 0x8A)")
    parser.add_argument("--file", default=os.path.expanduser("~/voice_phrases.json"),
                        help="where the answers go (default ~/voice_phrases.json)")
    parser.add_argument("--recheck", action="store_true",
                        help="go through only the IDs recorded as silent (a phrase dropped once may play now)")
    parser.add_argument("--say", help="speak one phrase ID and exit, e.g. 0x58")
    parser.add_argument("--listen", type=float, default=0.0, help="print what the module sends for this many s")
    arguments = parser.parse_args()
    first, last = int(arguments.first, 0), int(arguments.last, 0)
    port = arguments.port or find_port()
    if not port:
        parser.error("no voice module found (USB 1a86:7522): give --port")
    module = VoiceModule(port)
    if arguments.say is not None or arguments.listen:
        if arguments.say is not None:
            module.speak(int(arguments.say, 0))
            print(f"sent AA 55 FF {int(arguments.say, 0):02X} FB to {port}")
        if arguments.listen:
            print(f"listening on {port} for {arguments.listen:g} s")
            module.listen(arguments.listen)
        return
    phrases = load(arguments.file)
    if arguments.recheck:
        recheck(module, phrases, arguments.file, [key for key in sorted(phrases) if first <= key <= last
                                                   and phrases[key] == SILENT])
        return
    current = next((phrase for phrase in range(first, last + 1) if phrase not in phrases), None)
    if current is None:
        print(f"every ID {first:#04x}-{last:#04x} is answered in {arguments.file}; 'g <ID>' to revisit one")
        current = first
    print(f"voice module on {port}; answers in {arguments.file}")
    print("type what you heard + Enter | Enter alone: silent | r: again | b: back | g <ID>: go to | q: quit")

    module.speak(current)
    while True:
        known = phrases.get(current)
        shown = "" if known is None else f" [was: {known or 'silent'}]"
        try:
            answer = input(f"0x{current:02X}{shown}> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        command = answer.lower()
        if command == "q":
            break
        if command == "r":
            module.speak(current)
            continue
        if command == "b":
            current = max(first, current - 1)
            module.speak(current)
            continue
        if command.startswith("g "):
            try:
                current = int(command[2:].strip(), 0)
            except ValueError:
                print("g needs an ID, e.g. g 0x60")
                continue
            module.speak(current)
            continue
        phrases[current] = answer if answer else SILENT
        save(arguments.file, phrases)
        if current >= last:
            print(f"reached {last:#04x}: done ('g <ID>' to revisit, q to quit)")
            continue
        current += 1
        module.speak(current)

    heard = sum(1 for value in phrases.values() if value)
    print(f"saved {len(phrases)} IDs ({heard} with a phrase) in {arguments.file}")


if __name__ == "__main__":
    main()
