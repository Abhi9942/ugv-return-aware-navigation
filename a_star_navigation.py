#!/usr/bin/env python3
"""
Autonomous navigation layer for the iPhone RGB-D + RTAB-Map system.

Reads  : /rtabmap/map (or /rtabmap/grid_prob_map)  nav_msgs/OccupancyGrid
         TF  map -> base_link  (robot pose from RTAB-Map visual odometry)
         /yolo/markers  visualization_msgs/MarkerArray (objects + 3D position from YOLO)
Writes : /robot/objects        MarkerArray  remembered objects (for RViz)
         /robot/object_list    std_msgs/String  text list of remembered objects
         /robot/direction      std_msgs/String   FORWARD LEFT RIGHT TURN_AROUND STOP ARRIVED
         /robot/planned_path   nav_msgs/Path
         /robot/trail          nav_msgs/Path     breadcrumb trail walked so far
         /robot/goal           geometry_msgs/PoseStamped
         /robot/home           geometry_msgs/PoseStamped (start position)
         /robot/status         std_msgs/String   human readable summary
         /cmd_vel              geometry_msgs/Twist (only if publish_cmd_vel:=true)

Modes (publish a String to /robot/mode):
  EXPLORE     keep moving forward, steering around obstacles (default)
  RETURN      go back to the start position (A*, falls back to retracing the trail)
  GO <object> drive to the nearest detected <object> (e.g. "GO chair"), stopping ~0.8 m away.
              If it has not been seen yet the planner explores until YOLO spots it.
  GOAL        go to (goal_x, goal_y) in the map frame, or a pose from RViz "2D Goal Pose"
  STOP        hold
  HOME_RESET  set home to the current pose

The map frame origin is where the phone was when the system started
(+x = the direction the phone faced at start, +y = left).
"""

import math
import re
import time
import heapq
from collections import deque, Counter

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener, TransformException

SQRT2 = math.sqrt(2.0)
NEIGHBORS = [(-1, -1, SQRT2), (0, -1, 1.0), (1, -1, SQRT2),
             (-1, 0, 1.0), (1, 0, 1.0),
             (-1, 1, SQRT2), (0, 1, 1.0), (1, 1, SQRT2)]


# --------------------------------------------------------------------------
# Pure helpers (no ROS) - easy to unit test
# --------------------------------------------------------------------------
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


GENERIC_NS = {'', 'yolo', 'yolo_3d', 'yolo3d', 'yolo_markers', 'detections', 'detection',
              'objects', 'object', 'markers', 'marker', 'bbox', 'box', 'boxes', 'text',
              'label', 'labels'}


def norm_label(s):
    """'person 0.89 2.18m' -> 'person', 'cell_phone_3' -> 'cell phone'."""
    s = s.strip().lower().replace('_', ' ')
    m = re.match(r'^([a-z][a-z ]*?)(?=\s*[\d(:\[]|$)', s)
    return m.group(1).strip() if m else ''


def label_from_marker(m):
    for c in (m.text, m.ns):
        l = norm_label(c) if isinstance(c, str) else ''
        if l and l not in GENERIC_NS:
            return l
    return ''


def quat_rotate(q, v):
    x, y, z = v
    tx = 2 * (q.y * z - q.z * y)
    ty = 2 * (q.z * x - q.x * z)
    tz = 2 * (q.x * y - q.y * x)
    return (x + q.w * tx + (q.y * tz - q.z * ty),
            y + q.w * ty + (q.z * tx - q.x * tz),
            z + q.w * tz + (q.x * ty - q.y * tx))


def inflate(blocked, r):
    """Grow obstacles by r cells (circular footprint)."""
    if r <= 0:
        return blocked
    h, w = blocked.shape
    out = blocked.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx == 0 and dy == 0) or dx * dx + dy * dy > r * r:
                continue
            dst_y = slice(max(0, dy), h + min(0, dy))
            src_y = slice(max(0, -dy), h - max(0, dy))
            dst_x = slice(max(0, dx), w + min(0, dx))
            src_x = slice(max(0, -dx), w - max(0, dx))
            out[dst_y, dst_x] |= blocked[src_y, src_x]
    return out


def nearest_free(blocked, x, y, max_r=15):
    h, w = blocked.shape
    x = min(max(x, 0), w - 1)
    y = min(max(y, 0), h - 1)
    if not blocked[y, x]:
        return x, y
    for r in range(1, max_r + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if abs(dx) != r and abs(dy) != r:
                    continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h and not blocked[ny, nx]:
                    return nx, ny
    return None


def astar(blocked, weight, start, goal, max_expansions=150000):
    """8-connected A*. Returns (list_of_cells, cost) or None."""
    h, w = blocked.shape
    sx, sy = start
    gx, gy = goal
    if blocked[sy, sx] or blocked[gy, gx]:
        return None
    blk = blocked.tolist()
    wgt = weight.tolist()

    open_heap = [(math.hypot(gx - sx, gy - sy), 0.0, sx, sy)]
    came = {}
    gscore = {start: 0.0}
    closed = set()
    expansions = 0

    while open_heap:
        _, g, x, y = heapq.heappop(open_heap)
        cur = (x, y)
        if cur in closed:
            continue
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            path.reverse()
            return path, g
        closed.add(cur)
        expansions += 1
        if expansions > max_expansions:
            return None
        for dx, dy, c in NEIGHBORS:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or blk[ny][nx]:
                continue
            if dx and dy and (blk[y][nx] or blk[ny][x]):  # no corner cutting
                continue
            ng = g + c * wgt[ny][nx]
            n = (nx, ny)
            if ng < gscore.get(n, float('inf')):
                gscore[n] = ng
                came[n] = cur
                heapq.heappush(open_heap,
                               (ng + math.hypot(gx - nx, gy - ny), ng, nx, ny))
    return None


# --------------------------------------------------------------------------
# Node
# --------------------------------------------------------------------------
class AStarPlanner(Node):
    def __init__(self):
        super().__init__('a_star_navigation')

        d = self.declare_parameter
        d('map_frame', 'map')
        d('base_frame', 'base_link')
        d('mode', 'EXPLORE')
        d('goal_x', 5.0)
        d('goal_y', 0.0)
        d('obstacle_threshold', 50)
        d('inflation_radius', 0.30)       # metres, keep-away distance
        d('unknown_cost', 1.4)            # unknown cells allowed but less preferred
        d('unknown_is_free', True)
        d('explore_distance', 3.0)        # how far ahead EXPLORE aims
        d('goal_tolerance', 0.4)
        d('lookahead', 0.6)               # metres along path used for steering
        d('forward_deg', 20.0)
        d('stop_distance', 0.5)           # obstacle this close ahead -> STOP
        d('window_margin', 3.0)
        d('replan_hz', 3.0)
        d('crumb_spacing', 0.25)
        d('publish_cmd_vel', False)
        d('max_linear', 0.3)
        d('max_angular', 0.8)
        d('map_topic', '/rtabmap/map')
        d('map_topic_alt', '/rtabmap/grid_prob_map')
        d('markers_topic', '/yolo/markers')
        d('object_standoff', 0.8)         # stop this far from the target object (m)
        d('object_ttl', 900.0)            # forget static objects after (s)
        d('dynamic_ttl', 5.0)             # forget moving things (people...) after (s)
        d('dynamic_labels', 'person,dog,cat,bird,horse')
        d('min_obs', 2)                   # detections needed before an object is trusted
        d('object_max_range', 6.0)
        d('merge_radius', 0.8)

        g = lambda n: self.get_parameter(n).value
        self.map_frame = str(g('map_frame'))
        self.base_frame = str(g('base_frame'))
        self.mode = str(g('mode')).upper()
        self.goal = (float(g('goal_x')), float(g('goal_y')))
        self.threshold = int(g('obstacle_threshold'))
        self.inflation = float(g('inflation_radius'))
        self.unknown_cost = float(g('unknown_cost'))
        self.unknown_is_free = bool(g('unknown_is_free'))
        self.explore_dist = float(g('explore_distance'))
        self.tol = float(g('goal_tolerance'))
        self.lookahead = float(g('lookahead'))
        self.fwd_deg = float(g('forward_deg'))
        self.stop_dist = float(g('stop_distance'))
        self.margin = float(g('window_margin'))
        self.crumb_spacing = float(g('crumb_spacing'))
        self.use_cmd_vel = bool(g('publish_cmd_vel'))
        self.max_lin = float(g('max_linear'))
        self.max_ang = float(g('max_angular'))
        self.standoff = float(g('object_standoff'))
        self.obj_ttl = float(g('object_ttl'))
        self.dyn_ttl = float(g('dynamic_ttl'))
        self.dyn_labels = {x.strip() for x in str(g('dynamic_labels')).split(',') if x.strip()}
        self.min_obs = int(g('min_obs'))
        self.obj_range = float(g('object_max_range'))
        self.merge_r = float(g('merge_radius'))

        self.grid = None          # (msg, int16 array)
        self.map_src = None
        self.home = None          # (x, y, yaw)
        self.trail = []
        self.votes = deque(maxlen=3)
        self.tick = 0
        self.objects = []
        self.next_obj_id = 1
        self.msg_counter = 0
        self.target_label = None
        self.locked_id = None
        self.bias = {}
        self.note = ''
        self.marker_logs = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_pub = self.create_publisher(Path, '/robot/planned_path', 10)
        self.trail_pub = self.create_publisher(Path, '/robot/trail', 10)
        self.dir_pub = self.create_publisher(String, '/robot/direction', 10)
        self.status_pub = self.create_publisher(String, '/robot/status', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/robot/goal', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST)
        self.home_pub = self.create_publisher(PoseStamped, '/robot/home', latched)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10) if self.use_cmd_vel else None
        self.obj_pub = self.create_publisher(MarkerArray, '/robot/objects', 10)
        self.objlist_pub = self.create_publisher(String, '/robot/object_list', 10)

        # Best-effort + volatile is compatible with any publisher QoS.
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST)
        t1, t2 = str(g('map_topic')), str(g('map_topic_alt'))
        self.create_subscription(OccupancyGrid, t1, lambda m: self.on_map(m, t1), map_qos)
        self.create_subscription(OccupancyGrid, t2, lambda m: self.on_map(m, t2), map_qos)
        self.create_subscription(MarkerArray, str(g('markers_topic')), self.on_markers, map_qos)
        self.create_subscription(String, '/robot/mode', self.on_mode, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal_pose, 10)

        self.create_timer(1.0 / float(g('replan_hz')), self.timer_cb)
        self.get_logger().info(f'A* planner up. mode={self.mode}, listening on {t1} / {t2}')

    # ----- inputs ---------------------------------------------------------
    def on_map(self, msg, src):
        if self.map_src not in (None, src):
            return
        if msg.info.width == 0 or msg.info.height == 0 or not len(msg.data):
            return
        self.map_src = src
        arr = np.asarray(msg.data, dtype=np.int16).reshape(
            (msg.info.height, msg.info.width))
        self.grid = (msg, arr)

    def on_mode(self, msg):
        parts = msg.data.strip().split(None, 1)
        if not parts:
            return
        cmd = parts[0].upper()
        if cmd in ('GO', 'FIND', 'GOTO') and len(parts) > 1:
            self.target_label = parts[1].strip().lower().replace('_', ' ')
            self.mode = 'OBJECT'
            self.locked_id = None
            self.votes.clear()
            self.get_logger().info(f'Target object -> "{self.target_label}"')
            return
        if cmd in ('EXPLORE', 'RETURN', 'GOAL', 'STOP'):
            self.mode = cmd
            self.votes.clear()
            self.get_logger().info(f'Mode -> {cmd}')
        elif cmd in ('HOME_RESET', 'SET_HOME'):
            pose = self.get_pose()
            if pose:
                self.home = pose
                self.trail = [(pose[0], pose[1])]
                self.publish_home()
                self.get_logger().info('Home reset to current pose')
        else:
            self.get_logger().warn(f'Unknown mode "{msg.data}"')

    def on_goal_pose(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.mode = 'GOAL'
        self.votes.clear()
        self.get_logger().info(f'RViz goal: {self.goal[0]:.2f}, {self.goal[1]:.2f}')

    # ----- object memory --------------------------------------------------
    def to_map(self, frame, stamp, x, y, z):
        if not frame or frame == self.map_frame:
            return x, y, z
        tf = None
        tries = []
        try:
            tries.append(rclpy.time.Time.from_msg(stamp))
        except Exception:
            pass
        tries.append(rclpy.time.Time())
        for t in tries:
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, frame, t)
                break
            except Exception:
                continue
        if tf is None:
            return None
        r = quat_rotate(tf.transform.rotation, (x, y, z))
        tr = tf.transform.translation
        return r[0] + tr.x, r[1] + tr.y, r[2] + tr.z

    def on_markers(self, msg):
        pose = self.get_pose()
        self.msg_counter += 1
        for m in msg.markers:
            if m.action in (Marker.DELETE, Marker.DELETEALL):
                continue
            if self.marker_logs < 6:
                self.marker_logs += 1
                self.get_logger().info(
                    f'YOLO marker sample: ns="{m.ns}" type={m.type} text="{m.text}" '
                    f'frame="{m.header.frame_id}" pos=({m.pose.position.x:.2f},'
                    f'{m.pose.position.y:.2f},{m.pose.position.z:.2f})')
            label = label_from_marker(m)
            if not label:
                continue
            p = m.pose.position
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                continue
            if abs(p.x) + abs(p.y) + abs(p.z) < 1e-6:
                continue
            pt = self.to_map(m.header.frame_id, m.header.stamp, p.x, p.y, p.z)
            if pt is None:
                continue
            if pose and math.hypot(pt[0] - pose[0], pt[1] - pose[1]) > self.obj_range:
                continue
            self.add_observation(label, pt[0], pt[1], pose)

    def add_observation(self, label, x, y, pose):
        now = time.monotonic()
        best, bd = None, self.merge_r
        for o in self.objects:
            if o['label'] != label:
                continue
            d = math.hypot(o['x'] - x, o['y'] - y)
            if d < bd:
                best, bd = o, d
        if best is None:
            self.objects.append({'id': self.next_obj_id, 'label': label, 'x': x, 'y': y,
                                 'n': 1, 'seen': now, 'msg': self.msg_counter})
            self.next_obj_id += 1
            return
        rng = math.hypot(x - pose[0], y - pose[1]) if pose else 3.0
        a = min(0.6, max(0.15, 1.5 / max(rng, 0.5)))   # nearer sightings are more accurate
        best['x'] += a * (x - best['x'])
        best['y'] += a * (y - best['y'])
        best['seen'] = now
        if best['msg'] != self.msg_counter:
            best['n'] += 1
            best['msg'] = self.msg_counter

    def matching_objects(self, label):
        t = label.lower().replace('_', ' ').strip()
        return [o for o in self.objects if o['n'] >= self.min_obs and
                (t == o['label'] or t in o['label'] or o['label'] in t)]

    def prune_and_publish_objects(self, pose):
        now = time.monotonic()
        self.objects = [o for o in self.objects if now - o['seen'] <=
                        (self.dyn_ttl if o['label'] in self.dyn_labels else self.obj_ttl)]
        arr = MarkerArray()
        parts = []
        for o in self.objects:
            if o['n'] < self.min_obs:
                continue
            for k, typ in ((0, Marker.SPHERE), (1, Marker.TEXT_VIEW_FACING)):
                mk = self.stamp(Marker())
                mk.ns = 'robot_objects'
                mk.id = o['id'] * 2 + k
                mk.type = typ
                mk.action = Marker.ADD
                mk.pose.position.x = float(o['x'])
                mk.pose.position.y = float(o['y'])
                mk.pose.position.z = 0.25 if k == 0 else 0.65
                mk.pose.orientation.w = 1.0
                mk.lifetime.sec = 2
                if k == 0:
                    mk.scale.x = mk.scale.y = mk.scale.z = 0.25
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.5, 0.0, 1.0
                else:
                    mk.text = o['label']
                    mk.scale.z = 0.25
                    mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
                arr.markers.append(mk)
            if pose:
                parts.append(f"{o['label']} {math.hypot(o['x'] - pose[0], o['y'] - pose[1]):.1f}m")
        self.obj_pub.publish(arr)
        self.objlist_pub.publish(String(data=', '.join(parts) if parts else '(no objects yet)'))

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
        except TransformException:
            return None
        tr, q = t.transform.translation, t.transform.rotation
        return tr.x, tr.y, yaw_from_quat(q)

    # ----- outputs --------------------------------------------------------
    def stamp(self, msg):
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        return msg

    def make_path(self, pts):
        p = self.stamp(Path())
        for x, y in pts:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        return p

    def publish_home(self):
        if self.home is None:
            return
        m = self.stamp(PoseStamped())
        m.pose.position.x, m.pose.position.y = self.home[0], self.home[1]
        m.pose.orientation.w = 1.0
        self.home_pub.publish(m)

    def emit(self, direction, status, err=0.0):
        self.votes.append(direction)
        # 3-sample majority vote removes flicker from hand shake
        voted = Counter(self.votes).most_common(1)[0][0] if len(self.votes) == 3 else direction
        if direction in ('STOP', 'ARRIVED'):
            voted = direction
        self.dir_pub.publish(String(data=voted))
        line = f'mode={self.mode} dir={voted} | {status}' + (f' | {self.note}' if self.note else '')
        self.status_pub.publish(String(data=line))
        self.tick += 1
        if self.tick % int(max(1, 3)) == 0:
            self.get_logger().info(line)
        if self.cmd_pub is not None:
            tw = Twist()
            if voted == 'FORWARD':
                tw.linear.x = self.max_lin
                tw.angular.z = max(-self.max_ang, min(self.max_ang, 1.2 * err))
            elif voted in ('LEFT', 'RIGHT', 'TURN_AROUND'):
                tw.angular.z = max(-self.max_ang, min(self.max_ang, 1.5 * err))
            self.cmd_pub.publish(tw)

    # ----- planning -------------------------------------------------------
    def classify(self, err):
        deg = math.degrees(err)
        if abs(deg) <= self.fwd_deg:
            return 'FORWARD'
        if abs(deg) > 140.0:
            return 'TURN_AROUND'
        return 'LEFT' if deg > 0 else 'RIGHT'

    def bearing_along(self, pts, rx, ry, yaw):
        acc, prev, target = 0.0, (rx, ry), pts[-1]
        for p in pts:
            acc += math.hypot(p[0] - prev[0], p[1] - prev[1])
            prev = p
            if acc >= self.lookahead:
                target = p
                break
        if math.hypot(target[0] - rx, target[1] - ry) < 1e-3:
            return 0.0
        return wrap(math.atan2(target[1] - ry, target[0] - rx) - yaw)

    def update_trail(self, rx, ry):
        if self.mode == 'RETURN':
            return
        if not self.trail or math.hypot(rx - self.trail[-1][0], ry - self.trail[-1][1]) >= self.crumb_spacing:
            self.trail.append((rx, ry))
            if len(self.trail) > 8000:
                self.trail = self.trail[::2]

    def trail_return(self, rx, ry, yaw):
        """Fallback: retrace breadcrumbs back toward home."""
        if len(self.trail) < 2:
            return None
        k = min(range(len(self.trail)),
                key=lambda i: math.hypot(self.trail[i][0] - rx, self.trail[i][1] - ry))
        tgt = max(0, k - int(0.6 / self.crumb_spacing))
        pts = self.trail[k::-1]
        err = wrap(math.atan2(self.trail[tgt][1] - ry, self.trail[tgt][0] - rx) - yaw)
        return pts, err

    def timer_cb(self):
        try:
            self.prune_and_publish_objects(self.get_pose())
            self.plan_cycle()
        except Exception as e:  # never let the node die mid-run
            self.get_logger().error(f'plan error: {e}')

    def plan_cycle(self):
        pose = self.get_pose()
        if pose is None:
            return self.emit('STOP', 'waiting for TF map->%s (move the phone slowly, look at textured surfaces)' % self.base_frame)
        rx, ry, yaw = pose
        if self.home is None:
            self.home = pose
            self.trail = [(rx, ry)]
            self.publish_home()
            self.get_logger().info(f'Home set at ({rx:.2f}, {ry:.2f})')
        self.update_trail(rx, ry)
        self.trail_pub.publish(self.make_path(self.trail))

        home_dist = math.hypot(rx - self.home[0], ry - self.home[1])
        if self.mode == 'STOP':
            return self.emit('STOP', f'holding, home {home_dist:.1f} m away')
        if self.grid is None:
            return self.emit('STOP', 'waiting for occupancy map')

        msg, arr = self.grid
        info = msg.info
        res = info.resolution
        W, H = info.width, info.height
        ox, oy = info.origin.position.x, info.origin.position.y

        # ---- candidate goals --------------------------------------------
        mode = self.mode
        self.note = ''
        self.bias = {}
        approach = {}
        cands, all_pts, fixed = None, [], True
        if mode == 'OBJECT':
            objs = self.matching_objects(self.target_label or '')
            if not objs:
                mode = 'EXPLORE'
                self.note = f'searching for "{self.target_label}" (not detected yet)'
            else:
                dmin = min(math.hypot(o['x'] - rx, o['y'] - ry) for o in objs)
                if dmin <= self.standoff + 0.25:
                    self.note = f'target "{self.target_label}"'
                    return self.emit('ARRIVED', f'reached {self.target_label}, {dmin:.2f} m away')
                grp = []
                for o in objs:
                    dx, dy = rx - o['x'], ry - o['y']
                    dd = math.hypot(dx, dy)
                    sd = min(self.standoff, dd)
                    pnt = (o['x'] + dx / dd * sd, o['y'] + dy / dd * sd)
                    grp.append(pnt)
                    approach[pnt] = o
                    self.bias[pnt] = 0.8 if o['id'] == self.locked_id else 1.0
                cands, all_pts, fixed = [grp], grp[:], True
                self.note = f'target "{self.target_label}" x{len(objs)}, nearest {dmin:.1f} m'
        if mode == 'EXPLORE':
            cands = []
            for ang in (0, 30, 60, 90, 120, 150, 180):
                group = []
                for s in ((0,) if ang == 0 else (1, -1)):
                    a = yaw + s * math.radians(ang)
                    group.append((rx + self.explore_dist * math.cos(a),
                                  ry + self.explore_dist * math.sin(a)))
                cands.append(group)
            all_pts = [p for grp in cands for p in grp]
            fixed = False
        elif mode in ('GOAL', 'RETURN'):
            tgt = self.goal if mode == 'GOAL' else (self.home[0], self.home[1])
            dist = math.hypot(tgt[0] - rx, tgt[1] - ry)
            if dist < self.tol:
                return self.emit('ARRIVED', f'reached target, home {home_dist:.1f} m')
            cands = [[tgt]]
            all_pts = [tgt]
            fixed = True

        # ---- crop window around robot + goals ---------------------------
        xs = [rx] + [p[0] for p in all_pts]
        ys = [ry] + [p[1] for p in all_pts]
        gx0 = max(0, int(math.floor((min(xs) - self.margin - ox) / res)))
        gy0 = max(0, int(math.floor((min(ys) - self.margin - oy) / res)))
        gx1 = min(W, int(math.ceil((max(xs) + self.margin - ox) / res)) + 1)
        gy1 = min(H, int(math.ceil((max(ys) + self.margin - oy) / res)) + 1)
        sub = arr[gy0:gy1, gx0:gx1]
        if sub.size == 0:
            return self.emit('STOP', 'robot outside map yet')
        wox, woy = ox + gx0 * res, oy + gy0 * res
        h, w = sub.shape

        occupied = sub >= self.threshold
        unknown = sub < 0
        blocked = occupied.copy()
        if not self.unknown_is_free:
            blocked |= unknown
        blocked = inflate(blocked, int(math.ceil(self.inflation / res)))
        weight = np.ones((h, w), dtype=np.float64)
        weight[unknown] = self.unknown_cost

        def to_cell(x, y):
            return int(math.floor((x - wox) / res)), int(math.floor((y - woy) / res))

        def to_world(cx, cy):
            return wox + (cx + 0.5) * res, woy + (cy + 0.5) * res

        sx, sy = to_cell(rx, ry)
        if not (0 <= sx < w and 0 <= sy < h):
            return self.emit('STOP', 'robot outside map yet')
        # robot's own cell/neighbourhood must be traversable
        rr = int(math.ceil(self.inflation / res)) + 1
        blocked[max(0, sy - rr):sy + rr + 1, max(0, sx - rr):sx + rr + 1] &= \
            ~self._disc(rr, sy, sx, h, w, rr)
        start = (sx, sy)

        def attempt(goal_w):
            cx, cy = to_cell(*goal_w)
            if fixed:
                cell = nearest_free(blocked, cx, cy, 20)
            else:
                if not (0 <= cx < w and 0 <= cy < h) or blocked[cy, cx]:
                    return None
                cell = (cx, cy)
            if cell is None:
                return None
            res_ = astar(blocked, weight, start, cell)
            if res_ is None:
                return None
            cells, cost = res_
            return [to_world(c[0], c[1]) for c in cells], cost, goal_w

        best = None
        for grp in cands:
            found = [r for r in (attempt(p) for p in grp) if r]
            if found:
                best = min(found, key=lambda r: r[1] * self.bias.get(r[2], 1.0))
                break

        # ---- no A* path ---------------------------------------------------
        if best is None:
            if self.mode == 'RETURN':
                tr = self.trail_return(rx, ry, yaw)
                if tr:
                    pts, err = tr
                    self.path_pub.publish(self.make_path(pts))
                    return self.emit(self.classify(err),
                                     f'A* failed, retracing trail; home {home_dist:.1f} m', err)
            self.path_pub.publish(self.make_path([]))
            return self.emit('STOP', 'no safe path - rotate the phone slowly to scan more of the scene')

        pts, cost, goal_w = best
        if goal_w in approach:
            self.locked_id = approach[goal_w]['id']
        self.path_pub.publish(self.make_path(pts))
        gp = self.stamp(PoseStamped())
        gp.pose.position.x, gp.pose.position.y = goal_w
        gp.pose.orientation.w = 1.0
        self.goal_pub.publish(gp)

        err = self.bearing_along(pts, rx, ry, yaw)
        direction = self.classify(err)

        if direction == 'FORWARD' and self.obstacle_ahead(occupied, wox, woy, res, rx, ry, yaw):
            return self.emit('STOP', f'obstacle < {self.stop_dist:.1f} m ahead', err)

        self.emit(direction,
                  f'path {len(pts)} cells, steer {math.degrees(err):+.0f} deg, home {home_dist:.1f} m', err)

    @staticmethod
    def _disc(r, cy, cx, h, w, rr):
        """Boolean disc mask matching the slice used in plan_cycle."""
        y0, x0 = max(0, cy - rr), max(0, cx - rr)
        y1, x1 = min(h, cy + rr + 1), min(w, cx + rr + 1)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        return (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r

    def obstacle_ahead(self, occupied, wox, woy, res, rx, ry, yaw):
        ys, xs = np.nonzero(occupied)
        if not len(xs):
            return False
        dx = wox + (xs + 0.5) * res - rx
        dy = woy + (ys + 0.5) * res - ry
        dist = np.hypot(dx, dy)
        ang = np.abs(np.arctan2(np.sin(np.arctan2(dy, dx) - yaw),
                                np.cos(np.arctan2(dy, dx) - yaw)))
        return bool(np.any((dist < self.stop_dist) & (ang < math.radians(35))))


def main():
    rclpy.init()
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
