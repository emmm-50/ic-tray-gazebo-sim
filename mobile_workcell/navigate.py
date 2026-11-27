#!/usr/bin/env python3
"""A/rack reference-route navigator. All control poses are in workcell TF."""
import argparse
import csv
import json
import heapq
import math
import time
from pathlib import Path

from layout_geometry import DEFAULT_AMR, DEFAULT_B1_CONFIG, amr_start, b1_dock, load_b1_dock, navigation_boxes as boxes, parse_sdf, pose as sdf_pose
from dock_tolerance import tolerance_from_config, dock_error, dock_center, within_tolerance

ROBOT_HALF_LENGTH = 0.37
ROBOT_HALF_WIDTH = 0.245
PLANNING_MARGIN = 0.03
ROBOT_RADIUS = math.hypot(ROBOT_HALF_LENGTH, ROBOT_HALF_WIDTH) + PLANNING_MARGIN
A_APPROACH_XY = (-1.45, -1.2)

def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))

def compose(a, b):
    c, s = (math.cos(a[2]), math.sin(a[2]))
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))

def overlaps(a, b):
    ax, ay, aa, ahx, ahy = a
    bx, by, ba, bhx, bhy = b[:5]
    au = (math.cos(aa), math.sin(aa))
    av = (-au[1], au[0])
    bu = (math.cos(ba), math.sin(ba))
    bv = (-bu[1], bu[0])
    dx, dy = (bx - ax, by - ay)
    for ux, uy in (au, av, bu, bv):
        d = abs(dx * ux + dy * uy)
        ra = ahx * abs(au[0] * ux + au[1] * uy) + ahy * abs(av[0] * ux + av[1] * uy)
        rb = bhx * abs(bu[0] * ux + bu[1] * uy) + bhy * abs(bv[0] * ux + bv[1] * uy)
        if d >= ra + rb:
            return False
    return True

def check_route(obstacles, start=None):
    start = amr_start() if start is None else start
    segments = [(start, (*A_APPROACH_XY, math.pi))]
    for a, b in segments:
        distance = math.hypot(b[0] - a[0], b[1] - a[1])
        da = wrap(b[2] - a[2])
        steps = max(1, math.ceil(distance / 0.01), math.ceil(abs(da) / 0.02))
        for i in range(steps + 1):
            t = i / steps
            p = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * da,
                 ROBOT_HALF_LENGTH, ROBOT_HALF_WIDTH)
            for obstacle in obstacles:
                if overlaps(p, obstacle):
                    raise RuntimeError(f'reference route collision at {p[:3]} with {obstacle}')
    print(f'A escape: checked {len(obstacles)} obstacle boxes', flush=True)


def point_clear(obstacles, x, y, radius=ROBOT_RADIUS):
    if not (-3.55 + radius <= x <= 3.55 - radius and -2.25 + radius <= y <= 2.8 - radius):
        return False
    for ox, oy, a, hx, hy, _ in obstacles:
        c, s = math.cos(a), math.sin(a)
        dx, dy = x - ox, y - oy
        u = abs(c * dx + s * dy) - hx
        v = abs(-s * dx + c * dy) - hy
        if math.hypot(max(u, 0), max(v, 0)) <= radius:
            return False
    return True

def redock_path_clear(obstacles, start, target):
    # Inflate by half the sample interval to cover the gaps between samples.
    distance = math.dist(start[:2], target[:2])
    n = max(1, math.ceil(distance / 0.01))
    return all(point_clear(obstacles, start[0] + (target[0] - start[0]) * i / n,
                           start[1] + (target[1] - start[1]) * i / n,
                           ROBOT_RADIUS + distance / (2 * n)) for i in range(n + 1))

def settle_decision(pose, dock, tolerance, retried, obstacles):
    """Accept a settled pose or select one checked retry; reject a failed retry."""
    if tolerance is None:
        return 'accept', None
    error = dock_error(pose, dock)
    if within_tolerance(pose, dock, tolerance):
        return 'accept', None
    if retried:
        raise RuntimeError(f'dock tolerance still exceeded after retry: {error}')
    target = dock_center(dock, tolerance)
    if not redock_path_clear(obstacles, pose, target):
        raise RuntimeError(f'redock path is blocked: {pose} -> {target}')
    return 'retry', target

def plan_route(obstacles, dock=None, start_xy=A_APPROACH_XY):
    """A* over configuration-space obstacles; simplify with checked sight lines."""
    dock = b1_dock() if dock is None else dock
    resolution = 0.05
    xmin = -3.55
    ymin = -2.25
    nx = 143
    ny = 102
    def free(x, y):
        return point_clear(obstacles, x, y)

    def point(cell):
        return (xmin + cell[0] * resolution, ymin + cell[1] * resolution)

    def cell(p):
        return (round((p[0] - xmin) / resolution), round((p[1] - ymin) / resolution))
    start = cell(start_xy)
    goal = cell(dock[:2])
    cache = {}

    def valid(n):
        if n not in cache:
            cache[n] = 0 <= n[0] < nx and 0 <= n[1] < ny and free(*point(n))
        return cache[n]
    if not valid(start) or not valid(goal):
        raise RuntimeError('route anchor is occupied')
    costs = {start: 0}
    previous = {}
    queue = [(0, start)]
    while queue:
        _, cur = heapq.heappop(queue)
        if cur == goal:
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (cur[0] + dx, cur[1] + dy)
            if not valid(nxt) or (dx and dy and (not valid((cur[0] + dx, cur[1])) or not valid((cur[0], cur[1] + dy)))):
                continue
            g = costs[cur] + math.hypot(dx, dy)
            if g < costs.get(nxt, float('inf')):
                costs[nxt] = g
                previous[nxt] = cur
                heapq.heappush(queue, (g + math.dist(nxt, goal), nxt))
    if goal not in costs:
        raise RuntimeError('no route through reference occupancy grid')
    path = [goal]
    while path[-1] != start:
        path.append(previous[path[-1]])
    path.reverse()
    pts = [point(n) for n in path]
    pts[0] = tuple(start_xy)
    if len(pts) == 1:
        pts.append(tuple(dock[:2]))
    else:
        pts[-1] = tuple(dock[:2])

    def clear(a, b):
        n = max(1, math.ceil(math.dist(a, b) / 0.01))
        return all((free(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n + 1)))
    route = [pts[0]]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and (not clear(pts[i], pts[j])):
            j -= 1
        if not clear(pts[i], pts[j]):
            raise RuntimeError('grid path did not pass continuous clearance check')
        route.append(pts[j])
        i = j
    print('A* reference route:', route, flush=True)
    return route


def dock_approach(dock, approach_distance):
    x, y, yaw = dock
    return (x - approach_distance * math.cos(yaw), y - approach_distance * math.sin(yaw), yaw)


def plan_dock_route(obstacles, dock, approach_distance):
    if not approach_distance:
        return plan_route(obstacles, dock)
    approach = dock_approach(dock, approach_distance)
    if not redock_path_clear(obstacles, approach, dock):
        raise RuntimeError(f'dock approach is blocked: {approach} -> {dock}')
    route = plan_route(obstacles, approach)
    print('Straight dock approach:', approach[:2], '->', dock[:2], flush=True)
    return [*route, dock[:2]]


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

def laser_obstacle(scan, laser_pose, speed=0.16):
    """Return True/False for a usable forward scan, or None if unusable."""
    if not (math.isfinite(scan.range_min) and math.isfinite(scan.range_max)
            and 0 <= scan.range_min < scan.range_max
            and math.isfinite(scan.angle_min) and math.isfinite(scan.angle_increment)
            and scan.angle_increment != 0):
        return None
    lx, ly, _, yaw = laser_pose
    c, s = math.cos(yaw), math.sin(yaw)
    # Allow a slow approach to the fixed rack while preserving the cruise lookahead.
    forward_limit = ROBOT_HALF_LENGTH + min(0.25, 0.06 + 1.2 * speed)
    half_width = ROBOT_HALF_WIDTH + PLANNING_MARGIN
    usable = False
    for i, distance in enumerate(scan.ranges):
        if math.isinf(distance) and distance > 0:
            usable = True  # LaserScan convention for a valid ray with no return.
            continue
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        usable = True
        angle = scan.angle_min + i * scan.angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        bx, by = lx + c * x - s * y, ly + s * x + c * y
        if ROBOT_HALF_LENGTH <= bx <= forward_limit and abs(by) <= half_width:
            return True
    return False if usable else None


def laser_status(scan, received, wall_now, sim_now, laser_pose, speed=0.16):
    if scan is None or received is None or wall_now - received > 0.5:
        return 'stale'
    stamp = scan.header.stamp.sec + scan.header.stamp.nanosec / 1e9
    if sim_now - stamp > 0.5 or stamp - sim_now > 0.1:
        return 'stale'
    blocked = laser_obstacle(scan, laser_pose, speed)
    return 'invalid' if blocked is None else 'obstacle' if blocked else 'clear'


def map_obstacles(grid, transform):
    """Transform occupied map cells into the calibrated workcell frame."""
    origin = grid.info.origin
    tf = transform.transform
    workcell_from_map = (tf.translation.x, tf.translation.y, yaw_from_quaternion(tf.rotation))
    map_from_grid = (origin.position.x, origin.position.y, yaw_from_quaternion(origin.orientation))
    workcell_from_grid = compose(workcell_from_map, map_from_grid)
    resolution = grid.info.resolution
    result = []
    for i, value in enumerate(grid.data):
        if value < 65:
            continue
        x = (i % grid.info.width + 0.5) * resolution
        y = (i // grid.info.width + 0.5) * resolution
        px, py, heading = compose(workcell_from_grid, (x, y, 0))
        result.append((px, py, heading, resolution / 2, resolution / 2, 'slam_map'))
    return result

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--sdf', required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--csv', required=True)
    ap.add_argument('--offline-check', action='store_true')
    ap.add_argument('--destination', choices=('A', 'B1', 'B2'), default='B1')
    ap.add_argument('--static-layout', action='store_true',
                    help='Plan in the fixed simulation layout while tracking workcell TF and live scan')
    ap.add_argument('--nav2', action='store_true', help='Use Nav2 for transit between station approaches')
    ap.add_argument('--scan-docking', action='store_true', help='Use local lidar fitting for station docking')
    ap.add_argument('--from-open-space', action='store_true', help='Start Nav2 transit without backing out of A')
    ap.add_argument('--amr', type=Path, default=DEFAULT_AMR)
    ap.add_argument('--config', type=Path, help='Task YAML, defaults to the selected rack dock')
    ap.add_argument('--initial-offset', type=float, nargs=3, metavar=('DX', 'DY', 'DYAW'))
    args = ap.parse_args()
    if args.from_open_space and not args.nav2:
        ap.error('--from-open-space requires --nav2')
    if args.scan_docking and not args.nav2:
        ap.error('--scan-docking requires --nav2')
    obstacles = boxes(args.sdf)
    amr = parse_sdf(args.amr)
    start = amr_start(amr)
    default_config = DEFAULT_B1_CONFIG.with_name('b2_slot5.yaml') if args.destination == 'B2' else DEFAULT_B1_CONFIG
    dock, settings = load_b1_dock(args.config or default_config)
    rack_dock = dock
    approach_distance = settings.get('dock_approach_distance', 0.0)
    tolerance = tolerance_from_config(settings)
    if args.destination == 'A':
        dock = start
        tolerance = {'x': (-0.01, 0.01), 'y': (-0.01, 0.01), 'yaw': (-0.02, 0.02)}
        if args.initial_offset:
            ap.error('--initial-offset is only supported at the rack')
    if args.initial_offset and tolerance is None:
        ap.error('--initial-offset requires dock_tolerance in --config')
    offset = args.initial_offset or (0.0, 0.0, 0.0)
    precise_arrival = tolerance is not None and args.initial_offset is None
    initial_dock = (dock_center(dock, tolerance) if precise_arrival else
                    (dock[0] + offset[0], dock[1] + offset[1], wrap(dock[2] + offset[2])))
    dock_distance, dock_heading = 0.003, 0.006
    if tolerance is not None:
        # The tightest dock needs room inside its acceptance interval at first stop.
        x_min, x_max = tolerance['x']
        y_min, y_max = tolerance['y']
        yaw_min, yaw_max = tolerance['yaw']
        dock_distance = min(dock_distance, (x_max - x_min) / 3, (y_max - y_min) / 3)
        dock_heading = min(dock_heading, (yaw_max - yaw_min) / 3)
    arrival_distance = dock_distance if precise_arrival else 0.012
    arrival_heading = dock_heading if precise_arrival else 0.012
    stage_goal = ((*A_APPROACH_XY, start[2]) if args.destination == 'A' else
                  dock_approach(initial_dock, approach_distance or 0.75))
    check_route(obstacles, start)
    if args.nav2 and args.destination != 'A' and not redock_path_clear(obstacles, stage_goal, initial_dock):
        raise RuntimeError(f'dock approach is blocked: {stage_goal} -> {initial_dock}')
    if args.offline_check:
        if args.destination == 'A':
            plan_route(obstacles, (*A_APPROACH_XY, 0), rack_dock[:2])
        else:
            plan_dock_route(obstacles, initial_dock, approach_distance)
        return
    laser_pose = sdf_pose(amr.find(".//sensor[@name='laser']"))
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from tf2_ros import Buffer, TransformException, TransformListener
    if args.nav2:
        from nav2_transit import Nav2Transit
    if args.scan_docking:
        import numpy as np
        from scan_match import ScanMatcher, compose as fit_compose, inverse as fit_inverse

    transit_stage = 13

    class Navigator(Node):

        def __init__(self):
            super().__init__('reference_route_navigator', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
            self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
            self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
            self.buf = Buffer()
            self.listener = TransformListener(self.buf, self)
            self.map = None
            if not (args.nav2 or args.static_layout):
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
                self.create_subscription(OccupancyGrid, '/map', self.map_cb, qos)
            self.route = None
            self.waypoint = 1
            self.stage = 1 if args.destination == 'A' else 0
            self.transit = Nav2Transit(self) if args.nav2 else None
            if args.nav2:
                if args.destination == 'A' or args.from_open_space:
                    self.stage = transit_stage
                self.route = [stage_goal[:2], initial_dock[:2]]
            self.odom = None
            self.odom_wall = 0
            self.scan = None
            self.scan_wall = None
            self.matcher = ScanMatcher(args.sdf, laser_pose, interior_walls=True) if args.scan_docking else None
            self.local_from_odom = None
            self.matched_stamp = None
            self.fit_valid = False
            self.laser_hold = None
            self.laser_speed = 0.0
            self.still_since = None
            self.started = time.monotonic()
            self.last_log = 0
            self.done = False
            self.csvfile = open(args.csv, 'w', newline='')
            self.writer = csv.writer(self.csvfile)
            self.writer.writerow(['stage', 'time', 'x', 'y', 'yaw'])
            self.names = ['backout', 'align', 'follow', 'final_yaw', 'settle',
                          'redock_turn', 'redock_line', 'redock_yaw', 'redock_settle',
                          'A_turn', 'A_line', 'A_yaw', 'A_settle', 'nav2_transit']
            self.merged = obstacles if args.nav2 else None
            self.redock_target = None
            self.retried = False
            self.timer = self.create_timer(0.05, self.tick)

        def map_cb(self, msg):
            self.map = msg

        def odom_cb(self, msg):
            self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            self.odom_wall = time.monotonic()

        def scan_cb(self, msg):
            self.scan = msg
            self.scan_wall = time.monotonic()

        def laser_clear(self):
            state = laser_status(self.scan, self.scan_wall, time.monotonic(),
                                 self.get_clock().now().nanoseconds / 1e9, laser_pose, self.laser_speed)
            if state != 'clear':
                if state != self.laser_hold:
                    label = 'obstacle' if state == 'obstacle' else f'scan {state}'
                    print(f'laser {label}: stopped', flush=True)
                self.laser_hold = state
                return False
            if self.laser_hold is not None:
                print('laser clear: resumed', flush=True)
                self.laser_hold = None
            return True

        def command(self, v=0.0, w=0.0):
            if v > 0:
                self.laser_speed = v
            if (v > 0 or (self.laser_hold is not None and w != 0)) and not self.laser_clear():
                v = w = 0.0
            m = Twist()
            m.linear.x = float(v)
            m.angular.z = float(w)
            self.pub.publish(m)

        def advance(self):
            self.command()
            self.stage = transit_stage if self.stage == 0 and self.transit else self.stage + 1
            if self.stage == transit_stage and self.matcher:
                self.local_from_odom = None
                self.matched_stamp = None
                self.fit_valid = False
            self.still_since = None
            print('stage:', self.names[self.stage] if self.stage < len(self.names) else 'done', flush=True)

        def wait_for_pose(self):
            self.still_since = None
            self.command()

        def local_pose(self, now):
            """Fit at scan time, then advance that fit using odometry."""
            scan = self.scan
            if scan is None or self.scan_wall is None or time.monotonic() - self.scan_wall > 0.5:
                return None
            stamp = Time.from_msg(scan.header.stamp)
            if now - stamp.nanoseconds / 1e9 > 0.5 or stamp.nanoseconds / 1e9 - now > 0.1:
                return None
            try:
                if self.matched_stamp != stamp.nanoseconds:
                    odom = self.buf.lookup_transform('odom', 'base_link', stamp).transform
                    odom_pose = np.array([odom.translation.x, odom.translation.y, yaw_from_quaternion(odom.rotation)])
                    if self.local_from_odom is None:
                        initial = self.buf.lookup_transform('workcell', 'base_link', stamp).transform
                        seed = np.array([initial.translation.x, initial.translation.y,
                                         yaw_from_quaternion(initial.rotation)])
                    else:
                        seed = fit_compose(self.local_from_odom, odom_pose)
                    result = self.matcher.fit(scan, seed)
                    if result is None and self.local_from_odom is None:
                        # AMCL can arrive near the station with a biased heading.
                        # Only retry the initial fit; subsequent fits track odometry.
                        candidates = []
                        for yaw_offset in (0.25, -0.25):
                            candidate = self.matcher.fit(scan, seed + np.array([0., 0., yaw_offset]))
                            if candidate is not None:
                                candidates.append(candidate)
                        if candidates:
                            result = min(candidates, key=lambda candidate: candidate[2])
                    self.matched_stamp = stamp.nanoseconds
                    self.fit_valid = result is not None
                    if result is None:
                        return None
                    if self.local_from_odom is None:
                        print(f'local scan fit: pose={result[0].tolist()} '
                              f'match={len(result[1])} median={result[2]:.4f} m', flush=True)
                    self.local_from_odom = fit_compose(result[0], fit_inverse(odom_pose))
                if not self.fit_valid:
                    return None
                latest = self.buf.lookup_transform('odom', 'base_link', Time())
                if now - Time.from_msg(latest.header.stamp).nanoseconds / 1e9 > 0.5:
                    return None
                t = latest.transform
                return fit_compose(self.local_from_odom,
                                   np.array([t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation)]))
            except TransformException:
                return None

        def tick(self):
            if time.monotonic() - self.started > 360:
                self.command()
                raise RuntimeError('navigation timed out')
            now = self.get_clock().now().nanoseconds / 1e9
            if self.matcher and self.stage != transit_stage:
                local = self.local_pose(now)
                if local is None:
                    self.wait_for_pose()
                    return
                x, y, yaw = local
            else:
                try:
                    t = self.buf.lookup_transform('workcell', 'base_link', Time())
                except TransformException:
                    self.wait_for_pose()
                    return
                x = t.transform.translation.x
                y = t.transform.translation.y
                yaw = yaw_from_quaternion(t.transform.rotation)
                stamp = Time.from_msg(t.header.stamp).nanoseconds / 1e9
                if now - stamp > 0.5:
                    self.wait_for_pose()
                    return
            if self.route is None:
                merged = obstacles
                if args.static_layout:
                    print('Planning with the fixed workcell layout', flush=True)
                else:
                    if self.map is None:
                        self.command()
                        return
                    try:
                        map_tf = self.buf.lookup_transform('workcell', self.map.header.frame_id, Time())
                    except TransformException:
                        self.command()
                        return
                    overlay = map_obstacles(self.map, map_tf)
                    merged = obstacles + overlay
                    print(f'SLAM map overlay: {len(overlay)} occupied cells, {self.map.info.width} x {self.map.info.height}, resolution {self.map.info.resolution:.3f} m', flush=True)
                    check_route(merged, start)
                self.merged = merged
                if args.destination == 'A':
                    self.route = plan_route(merged, (*A_APPROACH_XY, 0), (x, y))
                else:
                    self.route = plan_dock_route(merged, initial_dock, approach_distance)
            if now - self.last_log >= 0.1:
                self.writer.writerow([self.names[self.stage], f'{now:.3f}', x, y, yaw])
                self.csvfile.flush()
                self.last_log = now
            if self.odom is None or time.monotonic() - self.odom_wall > 1.0:
                self.wait_for_pose()
                return
            if self.stage == transit_stage:
                if self.transit.arrived(stage_goal):
                    self.command()
                    if abs(self.odom[0]) < 0.005 and abs(self.odom[1]) < 0.01:
                        if self.matcher:
                            local = self.local_pose(now)
                            if local is None:
                                return
                            x, y, yaw = local
                        if not redock_path_clear(obstacles, (x, y, yaw), initial_dock):
                            raise RuntimeError(f'dock approach is blocked from Nav2 stop: {(x, y, yaw)}')
                        self.stage = 9 if args.destination == 'A' else 1
                        print('Nav2 complete, stopped at station approach:', (x, y, yaw),
                              'stage:', self.names[self.stage], flush=True)
                elif self.scan_wall is not None and time.monotonic() - self.scan_wall <= 0.5:
                    self.pub.publish(self.transit.current_velocity())
                else:
                    self.command()
                return
            if self.laser_hold is not None and not self.laser_clear():
                self.command()
                return
            if self.stage in (5, 6, 7) and not redock_path_clear(self.merged, (x, y, yaw), self.redock_target):
                self.command()
                raise RuntimeError('redock path is no longer clear from the current pose')
            if self.stage == 0:
                self.line(x, y, yaw, *A_APPROACH_XY, True, 0.02)
            elif self.stage == 1:
                tx, ty = self.route[self.waypoint]
                self.turn(yaw, math.atan2(ty - y, tx - x))
            elif self.stage == 2:
                tx, ty = self.route[self.waypoint]
                if math.hypot(tx - x, ty - y) < (arrival_distance if self.waypoint == len(self.route) - 1 else 0.025):
                    self.command()
                    if self.waypoint == len(self.route) - 1:
                        self.stage = 9 if args.destination == 'A' else 3
                    else:
                        self.waypoint += 1
                        self.stage = 1
                    print('waypoint:', self.waypoint, 'stage:', self.names[self.stage], flush=True)
                else:
                    self.line(x, y, yaw, tx, ty, False, 0.001)
            elif self.stage == 3:
                self.turn(yaw, initial_dock[2], tolerance=arrival_heading)
            elif self.stage == 9:
                self.turn(yaw, math.atan2(start[1] - y, start[0] - x), tolerance=0.006, speed=0.2)
            elif self.stage == 10:
                self.line(x, y, yaw, start[0], start[1], False, 0.003, speed=0.06)
            elif self.stage == 11:
                self.turn(yaw, start[2], tolerance=0.006, speed=0.2)
            elif self.stage == 5:
                tx, ty, target_yaw = self.redock_target
                heading = math.atan2(ty - y, tx - x) if math.hypot(tx - x, ty - y) > dock_distance else target_yaw
                self.turn(yaw, heading, tolerance=0.006, speed=0.2)
            elif self.stage == 6:
                tx, ty, _ = self.redock_target
                self.line(x, y, yaw, tx, ty, False, dock_distance, speed=0.06)
            elif self.stage == 7:
                self.turn(yaw, self.redock_target[2], tolerance=dock_heading, speed=0.2)
            else:
                self.command()
                if abs(self.odom[0]) < 0.005 and abs(self.odom[1]) < 0.01:
                    if self.still_since is None:
                        self.still_since = time.monotonic()
                    if time.monotonic() - self.still_since > 1.0:
                        self.finish_settle((x, y, yaw))
                else:
                    self.still_since = None

        def finish_settle(self, pose):
            label = 'second' if self.retried else 'first'
            error = dock_error(pose, dock)
            print(f'{label} settled: {pose}, dock error: {error}', flush=True)
            if args.destination == 'A':
                if not within_tolerance(pose, dock, tolerance):
                    raise RuntimeError(f'A dock tolerance exceeded: {error}')
                action, target = 'accept', None
            else:
                action, target = settle_decision(pose, dock, tolerance, self.retried, self.merged)
            if action == 'retry':
                print(f'outside dock tolerance; retrying toward {target}', flush=True)
                self.redock_target = target
                self.retried = True
                self.stage = 5
                self.still_since = None
                return
            if self.retried:
                print('second stop within dock tolerance', flush=True)
            Path(args.output).write_text(json.dumps(dict(zip(('x', 'y', 'yaw'), pose)), indent=2) + '\n')
            print('stopped:', *pose, flush=True)
            self.done = True

        def turn(self, yaw, target, tolerance=0.012, speed=0.45):
            e = wrap(target - yaw)
            if abs(e) < tolerance:
                self.advance()
                return
            self.command(0, max(-speed, min(speed, 1.3 * e)))

        def line(self, x, y, yaw, tx, ty, reverse, tol, speed=0.16):
            dx, dy = (tx - x, ty - y)
            dist = math.hypot(dx, dy)
            if dist < tol:
                self.advance()
                return
            target = math.atan2(dy, dx) + (math.pi if reverse else 0.0)
            error = wrap(target - yaw)
            if abs(error) > 1.1:
                turn_limit = min(0.35, speed * 3)
                self.command(0, max(-turn_limit, min(turn_limit, error)))
                return
            v = min(speed, max(min(0.025, speed / 4), 0.65 * dist)) * max(0.0, math.cos(error))
            steer_limit = min(0.4, speed * 2.5)
            self.command(-v if reverse else v, max(-steer_limit, min(steer_limit, 1.5 * error)))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Navigator()
    try:
        while rclpy.ok() and (not node.done):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        raise SystemExit(130)
    finally:
        if node.transit:
            node.transit.cancel()
        node.command()
        node.csvfile.close()
        node.destroy_node()
        rclpy.try_shutdown()
if __name__ == '__main__':
    main()
