"""The picture of the map that goes to the operator with an alert: where the robot is, the path it first planned and
the one it was following when it got stuck, and what its lidar sees that is not on the map, with the obstacles on
those paths marked as blocking them."""
import cv2
import numpy as np

# colours in OpenCV's blue, green, red order; the app's page has the same ones in its legend
FREE = (245, 245, 245)
UNKNOWN = (170, 170, 170)
WALL = (40, 40, 40)
PATH = (225, 105, 65)
FIRST_PATH = (240, 190, 150)
ROBOT = (87, 139, 46)
DESTINATION = (160, 32, 160)
NOT_ON_MAP = (0, 140, 255)
BLOCKING = (30, 0, 220)

IMAGE_SIZE = 640  # pixels, the longer side
MARGIN = 1.0  # metres shown around the robot's surroundings, the path and the destination
SURROUNDINGS = 1.5  # metres around the robot that are always shown, besides the margin
WALL_TOLERANCE = 0.2  # metres from a wall on the map within which a lidar point is that wall
WALL_TOLERANCE_OBSTACLE = 0.1  # the same for points joined to an obstacle, which may reach to the wall
PATH_CLEARANCE = 0.2  # metres from the path within which something blocks it: the robot's radius, 0.1, and some room
SAME_OBSTACLE = 0.3  # metres between lidar points of one obstacle: the robot doesn't fit through a smaller gap
BLOCKING_POINTS = 3  # fewer lidar points than this on the path are noise


def whole_obstacle(points, part):
    """The points joined to the ones in part by gaps under SAME_OBSTACLE, with part."""
    found = np.zeros(len(points), dtype=bool)
    edge = part
    while len(edge) > 0:
        near = np.linalg.norm(points[:, None, :] - edge[None, :, :], axis=2).min(axis=1) < SAME_OBSTACLE
        edge = points[near & ~found]
        found |= near
    return points[found]


def points_not_on_map(grid, points):
    """The points (N x 2, metres, map frame) that lie in the map's free space, away from its walls, with the rest of
    their obstacles up to the walls."""
    if len(points) == 0:
        return points
    info = grid.info
    cells = np.array(grid.data, dtype=np.int8).reshape(info.height, info.width)
    distance_to_wall = cv2.distanceTransform((cells < 50).astype(np.uint8), cv2.DIST_L2, 5) * info.resolution
    columns = np.floor((points[:, 0] - info.origin.position.x) / info.resolution).astype(int)
    rows = np.floor((points[:, 1] - info.origin.position.y) / info.resolution).astype(int)
    inside = (columns >= 0) & (columns < info.width) & (rows >= 0) & (rows < info.height)
    points, columns, rows = points[inside], columns[inside], rows[inside]
    free, distance_to_wall = cells[rows, columns] == 0, distance_to_wall[rows, columns]
    return whole_obstacle(points[free & (distance_to_wall > WALL_TOLERANCE_OBSTACLE)],
                          points[free & (distance_to_wall > WALL_TOLERANCE)])


def points_on_path(points, path):
    """The points within PATH_CLEARANCE of the path's points (nav2 spaces these about a map cell apart)."""
    if len(points) == 0 or len(path) == 0:
        return points[:0]
    distances = np.linalg.norm(points[:, None, :] - path[None, :, :], axis=2).min(axis=1)
    blocking = points[distances < PATH_CLEARANCE]
    return blocking if len(blocking) >= BLOCKING_POINTS else points[:0]


def draw_situation_map(grid, robot, scan_points, first_path, path, destination):
    """A BGR image, or None if the robot is not on the map.

    grid: nav_msgs/OccupancyGrid. robot: x, y, yaw. scan_points, first_path and path: N x 2 arrays. destination: x, y.
    All in metres and radians in the map frame."""
    info = grid.info
    origin = np.array([info.origin.position.x, info.origin.position.y])
    map_size = np.array([info.width, info.height])
    robot_position = np.array(robot[:2])
    destination = np.array(destination)
    destination_cell = (destination - origin) / info.resolution
    shown = [robot_position - SURROUNDINGS, robot_position + SURROUNDINGS, *first_path, *path]
    if np.all(destination_cell >= 0) and np.all(destination_cell < map_size):
        shown.append(destination)
    first = np.floor((np.min(shown, axis=0) - MARGIN - origin) / info.resolution).astype(int).clip(0, map_size)
    last = np.ceil((np.max(shown, axis=0) + MARGIN - origin) / info.resolution).astype(int).clip(0, map_size)
    if np.any(last <= first):
        return None

    cells = np.array(grid.data, dtype=np.int8).reshape(info.height, info.width)[first[1]:last[1], first[0]:last[0]]
    image = np.full((*cells.shape, 3), FREE, dtype=np.uint8)
    image[cells < 0] = UNKNOWN
    image[cells >= 50] = WALL
    scale = IMAGE_SIZE / max(cells.shape)
    width, height = (round(int(size) * scale) for size in last - first)
    # the map's rows go up, the image's go down
    image = cv2.resize(cv2.flip(image, 0), (width, height), interpolation=cv2.INTER_NEAREST)

    def pixels(points):
        in_cells = (np.asarray(points, dtype=float).reshape(-1, 2) - origin) / info.resolution - first
        return np.round(np.column_stack([in_cells[:, 0] * scale, height - in_cells[:, 1] * scale])).astype(int)

    for points, color, thickness in ((first_path, FIRST_PATH, 8), (path, PATH, 4)):
        if len(points) > 1:
            cv2.polylines(image, [pixels(points).reshape(-1, 1, 2)], False, color, thickness, cv2.LINE_AA)
    cv2.drawMarker(image, pixels(destination)[0].tolist(), DESTINATION, cv2.MARKER_TILTED_CROSS, 22, 6, cv2.LINE_AA)

    obstacle = points_not_on_map(grid, scan_points)
    blocking = np.concatenate([points_on_path(obstacle, first_path), points_on_path(obstacle, path)])
    for point in pixels(obstacle).tolist():
        cv2.circle(image, point, 4, NOT_ON_MAP, -1, cv2.LINE_AA)
    for point in pixels(whole_obstacle(obstacle, blocking)).tolist():
        cv2.circle(image, point, 5, BLOCKING, -1, cv2.LINE_AA)

    # the robot: a disc, larger than life when the map is small, with an arrow the way it faces
    center = pixels(robot_position)[0]
    radius = max(8, round(0.1 / info.resolution * scale))
    ahead = center + 4.0 * radius * np.array([np.cos(robot[2]), -np.sin(robot[2])])
    cv2.arrowedLine(image, center.tolist(), np.round(ahead).astype(int).tolist(), ROBOT, 4, cv2.LINE_AA, tipLength=0.4)
    cv2.circle(image, center.tolist(), radius, ROBOT, -1, cv2.LINE_AA)

    if len(blocking) > 0:
        # a ring around the part on a path nearest the robot
        nearest = blocking[np.argmin(np.linalg.norm(blocking - robot_position, axis=1))]
        ring_center = pixels(nearest)[0].tolist()
        cv2.circle(image, ring_center, 26, BLOCKING, 3, cv2.LINE_AA)
        text_width = cv2.getTextSize("BLOCKED", cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)[0][0]
        text_at = (min(max(ring_center[0] - text_width // 2, 4), width - text_width - 4),
                   ring_center[1] - 34 if ring_center[1] > 60 else ring_center[1] + 48)
        cv2.putText(image, "BLOCKED", text_at, cv2.FONT_HERSHEY_SIMPLEX, 0.6, FREE, 6, cv2.LINE_AA)
        cv2.putText(image, "BLOCKED", text_at, cv2.FONT_HERSHEY_SIMPLEX, 0.6, BLOCKING, 2, cv2.LINE_AA)
    return image
