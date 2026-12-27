"""Helps the robot before a trip: "am I lost?" "am I stuck in a tight corner?"
and "am I inside a private room?"

go_to.py uses this. It is needed when somebody moved the robot, or when its wheels slipped.
"""
import heapq
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.srv import ClearEntireCostmap, Toggle
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

CONFIG = Path(get_package_share_directory('coffee_robot_navigation')) / 'config'
LIDAR_X = -0.02          # the LiDAR sits 2 cm behind the wheel axle
# The robot's outline seen from above, measured from the middle of the wheel axle
OUTLINE = [(0.14, 0.08), (0.09, 0.23), (-0.09, 0.23), (-0.22, 0.14), (-0.27, 0.0),
           (-0.22, -0.14), (-0.09, -0.23), (0.09, -0.23), (0.14, -0.08)]
TIGHT = 0.34             # with something this close to the axle, Nav2 cannot plan a route
ROOMY = 0.40             # the rescue is finished when we have this much space
CELL = 0.01              # detail of the small picture used for planning a way out


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def outline_points():
    """Points every 2 cm or so along the robot's outline."""
    points = []
    for (x1, y1), (x2, y2) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
        for t in np.linspace(0, 1, 10, endpoint=False):
            points.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1)))
    return np.array(points)


class Rescue:
    def __init__(self, node):
        self.node = node
        self.scan = self.odom = self.map = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), 1)
        node.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 1)
        node.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        # The start of the speed chain, so the smoother and collision monitor still apply
        self.cmd_pub = node.create_publisher(TwistStamped, '/cmd_vel_nav', 1)
        self.zones = yaml.safe_load((CONFIG / 'zones.yaml').read_text())
        self.markers = yaml.safe_load((CONFIG / 'markers.yaml').read_text())['markers']
        self.seen = {}  # marker number -> time of the picture
        node.create_subscription(
            AprilTagDetectionArray, '/detections', self.on_markers, 1)
        self.room_rule = node.create_client(
            SetBool, '/global_costmap/private_filter/toggle_filter')
        self.leaving_room = False

    # ---- small helpers ----

    def on_map(self, msg):
        """Prepare the map: for every square, the distance to the nearest wall in metres."""
        grid = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        self.cell = msg.info.resolution
        self.origin = msg.info.origin.position.x, msg.info.origin.position.y
        self.walls = grid > 50
        self.free = (grid >= 0) & (grid < 50)
        self.wall_distance = self.cell * cv2.distanceTransform(
            (~self.walls).astype(np.uint8), cv2.DIST_L2, 5)
        self.map = msg

    def on_markers(self, msg):
        for found in msg.detections:
            if found.id in self.markers:
                self.seen[found.id] = msg.header.stamp

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def fresh_scan(self):
        """Wait for a new scan. Returns laser points as x ahead and y left of the axle."""
        self.scan = None
        give_up = time.monotonic() + 20
        while self.scan is None or self.odom is None or self.map is None:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if time.monotonic() > give_up:
                raise RuntimeError('No LiDAR, position or map data')
        r = np.array(self.scan.ranges)
        angle = self.scan.angle_min + np.arange(len(r)) * self.scan.angle_increment
        ok = np.isfinite(r)
        return np.column_stack([r[ok] * np.cos(angle[ok]) + LIDAR_X, r[ok] * np.sin(angle[ok])])

    def believed_pose(self):
        for _ in range(100):
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
                return t.translation.x, t.translation.y, yaw_of(t.rotation)
            except TransformException:
                self.spin(0.1)
        raise RuntimeError('The robot has no position on the map')

    def call(self, kind, name, request):
        client = self.node.create_client(kind, name)
        if client.wait_for_service(timeout_sec=3):
            rclpy.spin_until_future_complete(
                self.node, client.call_async(request), timeout_sec=3)

    # ---- 1. Am I lost? ----

    def match(self, points, x, y, yaw):
        """If the robot stood here, how many laser points would lie on a wall? (0 to 1)

        x and y may be arrays, to try many positions at once.
        """
        x, y = np.atleast_1d(x), np.atleast_1d(y)
        c, s = math.cos(yaw), math.sin(yaw)
        px = x[:, None] + c * points[:, 0] - s * points[:, 1]
        py = y[:, None] + s * points[:, 0] + c * points[:, 1]
        col = ((px - self.origin[0]) / self.cell).astype(int)
        row = ((py - self.origin[1]) / self.cell).astype(int)
        h, w = self.walls.shape
        inside = (col >= 0) & (row >= 0) & (col < w) & (row < h)
        distance = np.where(
            inside, self.wall_distance[np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)], 9.0)
        # Full marks on the wall, falling to zero at 20 cm away
        return np.clip(1 - distance / 0.2, 0, 1).mean(axis=1)

    def realistic(self, x, y, yaw):
        """Could the laser really see this from here? (0 to 1)

        match() only asks whether the points lie on walls. Here we follow every beam on the
        map: it must not pass through a wall on its way. This rejects look-alike places.
        """
        r = np.array(self.scan.ranges)
        angle = yaw + self.scan.angle_min + np.arange(len(r)) * self.scan.angle_increment
        # A beam without an echo should be free all the way to the end of the LiDAR's range
        length = np.where(np.isfinite(r), r, self.scan.range_max) - 0.25
        steps = np.arange(0.1, self.scan.range_max, self.cell)
        col = ((x + LIDAR_X * math.cos(yaw) + np.outer(np.cos(angle), steps)
                - self.origin[0]) / self.cell).astype(int)
        row = ((y + LIDAR_X * math.sin(yaw) + np.outer(np.sin(angle), steps)
                - self.origin[1]) / self.cell).astype(int)
        h, w = self.walls.shape
        inside = (col >= 0) & (row >= 0) & (col < w) & (row < h)
        wall = inside & self.walls[np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)]
        blocked = (wall & (steps < length[:, None])).any(axis=1)
        return 1 - blocked.mean()

    def fit(self, points, x, y, yaw):
        """How well does this position explain what the laser sees? (0 to 1)"""
        return float(self.match(points, x, y, yaw)[0]) * self.realistic(x, y, yaw)

    def search(self, points):
        """Try the whole map. Returns the best different places as (score, x, y, yaw)."""
        def pick(options, how_many):
            """The best ones that are really different places, not the same one again."""
            chosen = []
            for option in sorted(options, reverse=True):
                if not any(self.same_place(option, c) for c in chosen):
                    chosen.append(option)
                    if len(chosen) == how_many:
                        break
            return chosen

        some = points[::max(1, len(points) // 60)]
        row, col = np.nonzero(self.free[::2, ::2])  # every 10 cm
        xs = self.origin[0] + (2 * col + 0.5) * self.cell
        ys = self.origin[1] + (2 * row + 0.5) * self.cell
        found = []
        for yaw in np.radians(np.arange(-180, 180, 5)):
            scores = self.match(some, xs, ys, yaw)
            found += [(scores[i], xs[i], ys[i], yaw) for i in np.argsort(scores)[-40:]]
        # Refine the best places with smaller steps
        refined = []
        for _, x, y, yaw in pick(found, 40):
            o = np.arange(-0.1, 0.101, 0.02)
            gx, gy = [v.ravel() for v in np.meshgrid(x + o, y + o)]
            best = (0.0, x, y, yaw)
            for turn in np.radians(np.arange(-5, 5.1, 1)):
                scores = self.match(points[::3], gx, gy, yaw + turn)
                i = int(np.argmax(scores))
                best = max(best, (float(scores[i]), gx[i], gy[i], yaw + turn))
            refined.append((best[0] * self.realistic(*best[1:]), *best[1:]))
        return pick(refined, 5)

    @staticmethod
    def same_place(a, b):
        return math.hypot(a[1] - b[1], a[2] - b[2]) < 0.5 and abs(wrap(a[3] - b[3])) < 0.4

    def check_position(self):
        """Find out where we are, and correct our position if needed. False = lost.

        From the surest clue to the least sure: a marker in view, the laser matching the place
        where we think we are, the laser matching one single place on the map, and finally
        turning around to look for a marker.
        """
        points = self.fresh_scan()
        x, y, yaw = self.believed_pose()
        now = self.fit(points, x, y, yaw)

        def is_here(place):
            """Is this the place where we already think we are?"""
            return (math.hypot(place[0] - x, place[1] - y) < 0.5
                    and abs(wrap(place[2] - yaw)) < 0.4)

        def accept(place, how):
            print(f'Found myself at ({place[0]:.2f}, {place[1]:.2f}) {how}. '
                  f'I thought I was at ({x:.2f}, {y:.2f}).', flush=True)
            self.set_position(*place)
            return True

        marker = self.position_from_marker(points)
        if marker and marker[0] > 0.6 and (now <= 0.6 or not is_here(marker[1:])):
            return accept(marker[1:], 'with a marker')
        if now > 0.6:
            return True
        print(f'The LiDAR does not match my position on the map ({now:.0%}). Looking around ...',
              flush=True)
        best = self.search(points)
        score, *place = best[0]
        # Another place that fits almost as well means that we cannot be sure ...
        unsure = len(best) > 1 and best[1][0] > score - 0.08
        # ... unless the best one is right here and we face the same way. Then the wheels just
        # slipped: that moves us a little, and the gyro still knows our direction.
        slipped = (math.hypot(place[0] - x, place[1] - y) < 1.0
                   and abs(wrap(place[2] - yaw)) < 0.5)
        if score > 0.75 and (slipped or not unsure):
            return accept(place, 'with the laser')
        # People or boxes around us also lower the match. If no other place is better, we are
        # probably right.
        if now > 0.4 and score < now + 0.1:
            return True
        print('Several places look like this one. Turning to look for a marker ...', flush=True)
        if not self.leave_tight_spot():
            return False
        marker = self.look_around()
        return accept(marker[1:], 'with a marker') if marker else False

    def position_from_marker(self, points):
        """Use a marker in view. Returns (fit, x, y, yaw), or None.

        A marker says for certain which part of the office this is, but its angle is only
        rough. So the laser does the fine work, and also confirms that the marker is right.
        """
        self.seen.clear()
        self.spin(1.5)
        best = None
        for number, stamp in list(self.seen.items()):
            try:
                t = self.tf.lookup_transform(
                    'base_footprint', f'tag36h11:{number}', Time.from_msg(stamp)).transform
            except TransformException:
                continue
            tx, ty = t.translation.x, t.translation.y  # where the marker is, seen from us
            q = t.rotation
            # The direction the marker looks. It must point towards us, not away.
            nx, ny = 2 * (q.x * q.z + q.w * q.y), 2 * (q.y * q.z - q.w * q.x)
            if nx * tx + ny * ty > 0:
                nx, ny = -nx, -ny
            mx, my, facing = self.markers[number]
            rough = math.radians(facing) - math.atan2(ny, nx)
            o = np.arange(-0.2, 0.201, 0.04)
            for yaw in rough + np.radians(np.arange(-30, 31, 1)):
                # With this direction, where must we stand to see the marker there?
                x = mx - math.cos(yaw) * tx + math.sin(yaw) * ty
                y = my - math.sin(yaw) * tx - math.cos(yaw) * ty
                gx, gy = [v.ravel() for v in np.meshgrid(x + o, y + o)]
                scores = self.match(points, gx, gy, yaw)
                i = int(np.argmax(scores))
                if best is None or scores[i] > best[0]:
                    best = (float(scores[i]), float(gx[i]), float(gy[i]), wrap(yaw))
        if best is None:
            return None
        return self.fit(points, *best[1:]), *best[1:]

    def look_around(self):
        """Turn once on the spot, in steps, until a marker gives us our position."""
        for step in range(8):
            place = self.position_from_marker(self.fresh_scan())
            if place and place[0] > 0.6:
                return place
            if step < 7:
                things = self.fresh_scan()
                if len(things) and np.hypot(*things.T).min() < TIGHT:
                    return None  # no room to turn safely
                if not self.do_move('turn', math.radians(45)):
                    return None
        return None

    def set_position(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.02 ** 2  # sure to about 2 cm
        msg.pose.covariance[35] = 0.02 ** 2
        while self.pose_pub.get_subscription_count() == 0:
            self.spin(0.1)
        self.pose_pub.publish(msg)
        self.spin(2)
        self.forget_obstacles()

    def forget_obstacles(self):
        """Obstacles were noted at the wrong place, so start again."""
        for name in ('global', 'local'):
            self.call(ClearEntireCostmap, f'/{name}_costmap/clear_entirely_{name}_costmap',
                      ClearEntireCostmap.Request())
        self.spin(1.5)

    # ---- 2. Am I stuck in a tight corner? ----

    def things_nearby(self):
        """Everything solid within 1.5 m, seen from the robot (x ahead, y left)."""
        points = self.fresh_scan()
        x, y, yaw = self.believed_pose()
        extra = []
        for x1, y1, x2, y2 in self.zones['glass']:  # invisible, so take it from the list
            n = int(math.hypot(x2 - x1, y2 - y1) / 0.02)
            extra.append(np.column_stack([np.linspace(x1, x2, n), np.linspace(y1, y2, n)]))
        row, col = np.nonzero(self.walls)
        walls = np.column_stack([self.origin[0] + (col + 0.5) * self.cell,
                                 self.origin[1] + (row + 0.5) * self.cell])
        c, s = math.cos(yaw), math.sin(yaw)

        def from_robot(p):
            d = p - (x, y)
            return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])

        walls = from_robot(walls)
        # The LiDAR is more exact than the map. Use the map only behind us, where it is blind.
        behind = np.abs(np.arctan2(walls[:, 1], walls[:, 0] - LIDAR_X)) > math.radians(133)
        everything = np.vstack([points, walls[behind]] + [from_robot(e) for e in extra])
        return everything[np.hypot(*everything.T) < 1.5]

    def plan_way_out(self, things):
        """Find a series of small moves to a roomier place, without touching anything.

        Works like route planning, but over position AND direction, with the true outline.
        Returns [('turn', radians) or ('drive', metres), ...] or None.
        """
        n = int(3.0 / CELL)
        solid = np.ones((n, n), np.uint8)
        index = np.clip(((things + 1.5) / CELL).astype(int), 0, n - 1)
        solid[index[:, 1], index[:, 0]] = 0
        room = CELL * cv2.distanceTransform(solid, cv2.DIST_L2, 5)
        outline = outline_points()

        def space(px, py):
            col = np.clip(((px + 1.5) / CELL).astype(int), 0, n - 1)
            row = np.clip(((py + 1.5) / CELL).astype(int), 0, n - 1)
            return room[row, col].min()

        def gap(x, y, yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            return space(x + c * outline[:, 0] - s * outline[:, 1],
                         y + s * outline[:, 0] + c * outline[:, 1])

        # Keep 3 cm away. If we already touch something, at least do not get any closer.
        needed = min(0.03, gap(0, 0, 0) - 0.005)
        turn, drive = math.radians(10), 0.04
        moves = [('turn', turn), ('turn', -turn), ('drive', drive), ('drive', -drive)]
        queue, count = [(0.0, 0, (0.0, 0.0, 0.0), None, None)], 0
        came_from, done = {}, set()
        while queue:
            cost, _, (x, y, yaw), parent, move = heapq.heappop(queue)
            key = round(x / 0.03), round(y / 0.03), round(wrap(yaw) / turn) % 36
            if key in done:
                continue
            done.add(key)
            came_from[key] = parent, move
            if space(np.array([x]), np.array([y])) > ROOMY:
                steps = []
                while move:
                    if steps and steps[-1][0] == move[0]:
                        steps[-1][1] += move[1]
                    else:
                        steps.append([move[0], move[1]])
                    key = parent
                    parent, move = came_from[key]
                return steps[::-1]
            for kind, amount in moves:
                new = ((x, y, yaw + amount) if kind == 'turn' else
                       (x + amount * math.cos(yaw), y + amount * math.sin(yaw), yaw))
                if max(abs(new[0]), abs(new[1])) > 1.0 or gap(*new) < needed:
                    continue
                price = 1.0 if amount > 0 or kind == 'turn' else 1.5  # prefer forwards
                price += 1.0 if move and kind != move[0] else 0.0     # and few changes
                count += 1
                heapq.heappush(queue, (cost + price, count, new, key, (kind, amount)))
        return None

    def do_move(self, kind, amount):
        """Turn or drive slowly by this amount. Returns False if the robot does not move."""
        def where():
            p = self.odom.pose.pose
            return p.position.x, p.position.y, yaw_of(p.orientation)

        start, last_progress, best = where(), time.monotonic(), 0.0
        try:
            while True:
                x, y, yaw = where()
                moved = (abs(wrap(yaw - start[2])) if kind == 'turn'
                         else math.hypot(x - start[0], y - start[1]))
                if moved > abs(amount) - 0.01:
                    return True
                if moved > best + 0.01:
                    best, last_progress = moved, time.monotonic()
                if time.monotonic() - last_progress > 5:
                    return False
                msg = TwistStamped()
                msg.header.stamp = self.node.get_clock().now().to_msg()
                msg.header.frame_id = 'base_footprint'
                if kind == 'turn':
                    msg.twist.angular.z = math.copysign(0.4, amount)
                else:
                    msg.twist.linear.x = math.copysign(0.08, amount)
                self.cmd_pub.publish(msg)
                self.spin(0.05)
        finally:
            stop = TwistStamped()
            stop.header.stamp = self.node.get_clock().now().to_msg()
            self.cmd_pub.publish(stop)
            self.spin(0.6)

    def leave_tight_spot(self):
        """Creep out of a corner if necessary. False = could not get out."""
        monitor_on = True
        try:
            for attempt in range(12):
                things = self.things_nearby()
                limit = TIGHT if attempt == 0 else ROOMY - 0.02
                if not len(things) or np.hypot(*things.T).min() > limit:
                    return True
                if attempt == 0:
                    print('I am in a tight spot. Moving out slowly ...', flush=True)
                steps = self.plan_way_out(things)
                if not steps:
                    return False
                kind, amount = steps[0]
                # Do one short move, then look again and make a new plan
                most = 0.8 if kind == 'turn' else 0.25
                if self.do_move(kind, max(-most, min(most, amount))):
                    continue
                if not monitor_on:
                    return False
                # The collision monitor blocks every move while something touches the robot,
                # even moving away. Our own plan never gets closer, so switch it off briefly.
                monitor_on = False
                self.call(Toggle, '/collision_monitor/toggle', Toggle.Request(enable=False))
            return False
        finally:
            if not monitor_on:
                self.call(Toggle, '/collision_monitor/toggle', Toggle.Request(enable=True))

    # ---- 3. Am I inside a private room? ----

    def in_private_room(self, x, y, margin=0.0):
        return any(x1 - margin < x < x2 + margin and y1 - margin < y < y2 + margin
                   for x1, y1, x2, y2 in self.zones['private'])

    def allow_leaving_room(self):
        """Private rooms are forbidden, so from inside one there is no legal route at all.

        In that case, switch the rule off. back_to_normal() switches it on again.
        """
        x, y, _ = self.believed_pose()
        self.leaving_room = self.in_private_room(x, y)
        if self.leaving_room:
            print('I am inside a private room. Driving out ...', flush=True)
        self.room_rule.wait_for_service(timeout_sec=5)
        rclpy.spin_until_future_complete(self.node, self.room_rule.call_async(
            SetBool.Request(data=not self.leaving_room)), timeout_sec=5)
        if self.leaving_room:
            self.spin(2)  # let the planner's map update

    def back_to_normal(self, x, y):
        """Called during the trip: forbid private rooms again once we are out."""
        if self.leaving_room and not self.in_private_room(x, y, margin=0.4):
            self.leaving_room = False
            self.room_rule.call_async(SetBool.Request(data=True))

    def prepare(self):
        """Do all checks. Returns None if all is well, or the problem as text."""
        if not self.check_position():
            return ('LOST: I cannot find my position on the map. Drive me into the corridor, or '
                    'click "2D Pose Estimate" in RViz and draw an arrow where I really am.')
        if not self.leave_tight_spot():
            return 'STUCK: I cannot get out of this spot without touching something. Please move me.'
        self.allow_leaving_room()
        return None
