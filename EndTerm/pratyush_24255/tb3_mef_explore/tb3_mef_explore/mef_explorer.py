#!/usr/bin/env python3
"""Per-robot explorer.

mode 'nearest' : stage 4 - detect frontiers, drive to the geodesically nearest frontier centroid.
mode 'mef'     : stage 5 - MEF-Explore (entropy-field scoring + duration-adaptive goal assignment).

Everything is expressed in this robot's own `map` frame (its merged_map is published in that frame).
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseArray, PoseStamped
from geometry_msgs.msg import Pose
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .entropy import ColoredNoise, h_frontiers, h_robots
from .grid_utils import Geodesic, detect_frontiers

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
ABORTED = 6


class MefExplorer(Node):
    def __init__(self):
        super().__init__('mef_explorer')
        P = self.declare_parameter
        P('robot_index', 0)
        P('n_robots', 3)
        P('spawn_xy', [0.0, 0.0])
        P('mode', 'mef')
        P('step_dist', 1.0)          # distance to the 8 candidate points p around the robot [m]
        P('sensor_range', 3.5)       # d_s  (LDS-01 range)
        P('v_max', 0.22)             # burger max linear speed
        P('k_ref', 0.1)              # eq. 16
        P('min_reassign_s', 5.0)     # safety floor for t_ref (not in the paper)
        P('nearest_replan_s', 10.0)
        P('k_r', 1.0)
        P('sigma_r', 0.6)
        P('noise_alpha', 2.0)
        P('noise_sigma', 0.035)
        P('noise_always', True)      # paper adds noise inside the H_r branch only; see README
        P('min_cluster_cells', 8)
        P('reach_tol', 0.25)
        P('plan_hz', 2.0)
        P('stuck_window_s', 25.0)
        P('stuck_dist', 0.3)
        P('done_hold_s', 10.0)
        P('clear_radius', 0.2)
        P('goal_reservation_radius', 2.0)
        P('goal_reservation_weight', 1.5)
        P('separation_radius', 1.5)
        P('separation_weight', 0.65)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.idx = int(g('robot_index'))
        self.n_robots = int(g('n_robots'))
        xy = list(g('spawn_xy'))
        self.spawn = [(xy[2 * i], xy[2 * i + 1]) for i in range(len(xy) // 2)]
        self.sx, self.sy = self.spawn[self.idx]
        self.mode = str(g('mode'))
        self.step, self.ds, self.v_max = float(g('step_dist')), float(g('sensor_range')), float(g('v_max'))
        self.k_ref, self.min_reassign = float(g('k_ref')), float(g('min_reassign_s'))
        self.nearest_replan = float(g('nearest_replan_s'))
        self.k_r, self.sigma_r = float(g('k_r')), float(g('sigma_r'))
        self.noise_always = bool(g('noise_always'))
        self.min_cells = int(g('min_cluster_cells'))
        self.reach_tol = float(g('reach_tol'))
        self.stuck_window, self.stuck_dist = float(g('stuck_window_s')), float(g('stuck_dist'))
        self.done_hold, self.clear = float(g('done_hold_s')), float(g('clear_radius'))
        self.goal_res_radius = float(g('goal_reservation_radius'))
        self.goal_res_weight = float(g('goal_reservation_weight'))
        self.sep_radius = float(g('separation_radius'))
        self.sep_weight = float(g('separation_weight'))
        self.noise = [ColoredNoise(float(g('noise_alpha')), float(g('noise_sigma')), seed=100 * self.idx + k)
                      for k in range(8)]

        self.grid = None
        self.geo_cache = None
        self.frontier_cache = None
        self.nav_grid = None
        self.nav_res = 0.05
        self.nav_ox = self.nav_oy = 0.0
        self.res = 0.05
        self.ox = self.oy = 0.0
        self.positions = []
        self.g_cur = None            # current goal (map frame)
        self.pos_pre = (0.0, 0.0)    # robot position when g_cur was assigned
        self.t_assign = 0.0
        self.nav_active = False
        self.goal_seq = 0
        self.force_reassign = False
        self.fallback_until = 0.0
        self.blacklist = []          # (x, y, expire_time)
        self.hist = deque()
        self.no_front_since = None
        self.done = False

        self.create_subscription(OccupancyGrid, 'merged_map', self.on_map, LATCHED)
        self.create_subscription(OccupancyGrid, 'global_costmap/costmap', self.on_nav_map, LATCHED)
        self.create_subscription(PoseArray, '/comm/positions', self.on_positions, 10)
        self.active_goals = {}
        self.goal_pub = self.create_publisher(PoseArray, f'/comm/goal_{self.idx}', LATCHED)
        self.goal_subs = []
        for j in range(self.n_robots):
            if j != self.idx:
                self.goal_subs.append(self.create_subscription(
                    PoseArray, f'/comm/goal_{j}',
                    lambda m, j=j: self.on_peer_goal(m, j), LATCHED))
        self.create_timer(0.5, self.publish_active_goal)
        self.pose_pub = self.create_publisher(PoseStamped, 'robot_pose', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'frontier_markers', 1)
        self.done_pub = self.create_publisher(Bool, 'exploration_done', LATCHED)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self.publish_pose)
        self.create_timer(1.0 / float(g('plan_hz')), self.tick)
        self.get_logger().info(f'explorer idx={self.idx} mode={self.mode} n_robots={self.n_robots}')

    # ---------------- utilities ----------------
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_map(self, msg):
        h, w = msg.info.height, msg.info.width
        new_grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        new_res = msg.info.resolution
        new_ox = msg.info.origin.position.x
        new_oy = msg.info.origin.position.y

        unchanged = (
            self.grid is not None
            and self.grid.shape == new_grid.shape
            and self.res == new_res
            and self.ox == new_ox
            and self.oy == new_oy
            and np.array_equal(self.grid, new_grid)
        )
        if unchanged:
            return

        self.grid = new_grid
        self.res, self.ox, self.oy = new_res, new_ox, new_oy
        self.geo_cache = None
        self.frontier_cache = None

    def on_nav_map(self, msg):
        h, w = msg.info.height, msg.info.width
        self.nav_grid = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        self.nav_res = msg.info.resolution
        self.nav_ox = msg.info.origin.position.x
        self.nav_oy = msg.info.origin.position.y

    def on_positions(self, msg):
        self.positions = [(p.position.x, p.position.y) for p in msg.poses]

    def on_peer_goal(self, msg, robot_idx):
        if not msg.poses:
            self.active_goals.pop(robot_idx, None)
            return
        p = msg.poses[0].position
        self.active_goals[robot_idx] = (p.x, p.y, self.now())

    def publish_active_goal(self):
        msg = PoseArray()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        if self.nav_active and self.g_cur is not None:
            p = Pose()
            p.position.x = float(self.g_cur[0] + self.sx)
            p.position.y = float(self.g_cur[1] + self.sy)
            p.orientation.w = 1.0
            msg.poses.append(p)
        self.goal_pub.publish(msg)

    def get_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def publish_pose(self):
        p = self.get_pose()
        if p is None:
            return
        m = PoseStamped()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = p[0] + self.sx, p[1] + self.sy
        m.pose.orientation.w = 1.0
        self.pose_pub.publish(m)

    def xy_to_rc(self, x, y):
        return (int(math.floor((y - self.oy) / self.res)), int(math.floor((x - self.ox) / self.res)))

    def rc_to_xy(self, r, c):
        return (self.ox + (c + 0.5) * self.res, self.oy + (r + 0.5) * self.res)

    def val(self, x, y):
        r, c = self.xy_to_rc(x, y)
        H, W = self.grid.shape
        return int(self.grid[r, c]) if 0 <= r < H and 0 <= c < W else -1

    def cell_reject_reason(self, x, y):
        r, c = self.xy_to_rc(x, y)
        k = int(math.ceil(self.clear / self.res))
        H, W = self.grid.shape
        if r-k < 0 or c-k < 0 or r+k >= H or c+k >= W:
            return "map_boundary"
        if not (0 <= self.grid[r, c] < 50):
            return "map_unknown_or_occupied"
        if (self.grid[r-k:r+k+1, c-k:c+k+1] >= 50).any():
            return "clearance_occupied"
        if self.nav_grid is None:
            return "nav_grid_none"
        nr = int(math.floor((y-self.nav_oy)/self.nav_res))
        nc = int(math.floor((x-self.nav_ox)/self.nav_res))
        nh, nw = self.nav_grid.shape
        if not (0 <= nr < nh and 0 <= nc < nw):
            return "nav_grid_boundary"
        if int(self.nav_grid[nr, nc]) >= 99:
            return "nav_lethal"
        return "accepted"

    def cell_ok(self, x, y):
        r, c = self.xy_to_rc(x, y)
        k = int(math.ceil(self.clear / self.res))
        H, W = self.grid.shape
        if r - k < 0 or c - k < 0 or r + k >= H or c + k >= W:
            return False
        if not (0 <= self.grid[r, c] < 50):
            return False
        if (self.grid[r - k:r + k + 1, c - k:c + k + 1] >= 50).any():
            return False

        # Reject goals that Nav2 marks as lethal or inscribed.
        if self.nav_grid is None:
            return False
        nr = int(math.floor((y - self.nav_oy) / self.nav_res))
        nc = int(math.floor((x - self.nav_ox) / self.nav_res))
        nh, nw = self.nav_grid.shape
        if not (0 <= nr < nh and 0 <= nc < nw):
            return False
        return int(self.nav_grid[nr, nc]) < 99

    def line_free(self, a, b):
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (2 * self.res)))
        H, W = self.grid.shape
        for t in np.linspace(0.0, 1.0, n):
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            r, c = self.xy_to_rc(x, y)
            if not (0 <= r < H and 0 <= c < W):
                return False
            if self.grid[r, c] >= 50:
                return False
        return True

    def blacklisted(self, x, y, now=None):
        now = self.now() if now is None else now
        self.blacklist = [b for b in self.blacklist if b[2] > now]
        return any(math.hypot(x - bx, y - by) < 0.4 for bx, by, _ in self.blacklist)

    def peers_map_frame(self):
        return [(px - self.sx, py - self.sy) for j, (px, py) in enumerate(self.positions) if j != self.idx]

    # ---------------- goal selection ----------------
    def candidates(self, x, y):
        out = []
        cell_fail = line_fail = blacklist_fail = 0
        cell_reasons = {}
        for k in range(8):
            ang = k * math.pi / 4.0
            for step in (self.step, 0.5 * self.step):
                px, py = x + step * math.cos(ang), y + step * math.sin(ang)
                if not self.cell_ok(px, py):
                    cell_fail += 1
                    reason = self.cell_reject_reason(px, py)
                    cell_reasons[reason] = cell_reasons.get(reason, 0) + 1
                    continue
                if not self.line_free((x, y), (px, py)):
                    line_fail += 1
                    continue
                if self.blacklisted(px, py):
                    blacklist_fail += 1
                    continue
                out.append((k, px, py))
                break

        if not out:
            self.get_logger().warn(
                f'CANDIDATE FILTER ns={self.get_namespace()} '
                f'cell_fail={cell_fail} line_fail={line_fail} '
                f'blacklist_fail={blacklist_fail} accepted={len(out)} '
                f'cell_reasons={cell_reasons}',
                throttle_duration_sec=5.0
            )
        return out

    def select_nearest(self, geo, sizes, reps, pose):
        if len(reps) == 0 or not geo.ok:
            return None
        src = geo.snap(self.xy_to_rc(pose[0], pose[1]))
        if src < 0:
            return None
        D = geo.dist_from([src])[0]
        best, bd = None, math.inf
        for rc in reps:
            node = geo.snap(rc)
            if node < 0 or not math.isfinite(D[node]):
                continue
            x, y = self.rc_to_xy(*rc)
            if self.blacklisted(x, y):
                continue
            if D[node] < bd:
                best, bd = (x, y), D[node]
        return best

    def select_mef(self, geo, sizes, reps, pose, now):
        x, y, _ = pose
        n_c = len(sizes)
        peers = self.peers_map_frame()
        if now < self.fallback_until:                       # stuck recovery: plain nearest frontier
            return self.select_nearest(geo, sizes, reps, pose)
        cands = self.candidates(x, y)
        valid = []
        if geo.ok:
            for k, px, py in cands:
                node = geo.snap(self.xy_to_rc(px, py))
                if node >= 0:
                    valid.append((k, px, py, node))
        if not valid:
            fallback_goal = self.select_nearest(geo, sizes, reps, pose)

            if fallback_goal is not None:
                distance = math.hypot(
                    fallback_goal[0] - x,
                    fallback_goal[1] - y
                )
                self.get_logger().warn(
                    f'MEF FALLBACK ns={self.get_namespace()} '
                    f'robot=({x:.3f},{y:.3f}) '
                    f'goal=({fallback_goal[0]:.3f},{fallback_goal[1]:.3f}) '
                    f'distance={distance:.3f}m '
                    f'geo_ok={geo.ok} candidates={len(cands)} '
                    f'valid={len(valid)} frontiers={n_c}'
                )

            return fallback_goal
        dq = None
        if n_c > 0:
            qn = np.array([geo.snap(rc) for rc in reps])
            D = geo.dist_from([v[3] for v in valid])
            dq = np.where(qn[None, :] >= 0, D[:, np.clip(qn, 0, None)], np.inf)
        best, bh, any_peer = None, math.inf, False
        for s, (k, px, py, _) in enumerate(valid):
            hf = h_frontiers(dq[s], sizes, self.n_robots) if n_c > 0 else 0.0
            _, inside = h_robots((px, py), peers, self.ds, self.k_r, self.sigma_r, self.n_robots)
            any_peer = any_peer or inside

            # Repel nearby robots during exploration; keep h_robots' range
            # detection for the existing rendezvous condition below.
            separation = sum(
                math.exp(-0.5 * (math.hypot(px - qx, py - qy) / self.sep_radius) ** 2)
                for qx, qy in peers
            ) if self.sep_radius > 0 else 0.0

            # Active goals are published in world coordinates. Convert them
            # into this robot's map frame and ignore stale reservations.
            reservation = 0.0
            for j, (gx, gy, received_at) in list(self.active_goals.items()):
                if now - received_at > 2.0:
                    self.active_goals.pop(j, None)
                    continue
                gx, gy = gx - self.sx, gy - self.sy
                dg = math.hypot(px - gx, py - gy)
                if self.goal_res_radius > 0:
                    reservation += math.exp(-0.5 * (dg / self.goal_res_radius) ** 2)

            scale = max(abs(hf), 1.0)
            coordination_cost = scale * (
                self.sep_weight * separation + self.goal_res_weight * reservation
            )
            chi = self.noise[k].sample()
            total = hf + coordination_cost + (chi if (self.noise_always or inside) else 0.0)
            if total < bh:
                best, bh = (px, py), total
        if n_c == 0 and not any_peer:
            # nothing left to explore and no peer in sensor range: use low-speed positions to rendezvous
            if peers:
                near = min(peers, key=lambda q: math.hypot(q[0] - x, q[1] - y))
                return near
            return None
        self.get_logger().info(f'N_C={n_c} goal=({best[0]:.2f},{best[1]:.2f}) H_total={bh:.2f}',
                               throttle_duration_sec=5.0)
        return best                                                                   # eq. 12

    # ---------------- goal assignment (duration-adaptive) ----------------
    def assign(self, g_new, pose, now):
        if g_new is None:
            return
        x, y, _ = pose
        if self.g_cur is None:
            go = True
        else:
            reached = math.hypot(x - self.g_cur[0], y - self.g_cur[1]) < self.reach_tol      # eq. 13
            if self.mode == 'mef':
                d = math.hypot(self.g_cur[0] - self.pos_pre[0], self.g_cur[1] - self.pos_pre[1])
                t_ref = max(self.k_ref * d / self.v_max, self.min_reassign)                  # eq. 16
            else:
                t_ref = self.nearest_replan
            expired = (now - self.t_assign) >= t_ref                                         # eq. 14
            go = reached or expired or (not self.nav_active) or self.force_reassign
            if go and self.nav_active and not (reached or self.force_reassign) and \
                    math.hypot(g_new[0] - self.g_cur[0], g_new[1] - self.g_cur[1]) < 0.05:
                go = False                                                                    # same goal, keep going
        if go:
            self.send_goal(g_new, pose, now)

    def send_goal(self, g, pose, now):
        self.goal_seq += 1
        seq = self.goal_seq
        yaw = math.atan2(g[1] - pose[1], g[0] - pose[0])
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(g[0]), float(g[1])
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.nav.send_goal_async(goal).add_done_callback(lambda f, s=seq, gg=g: self.on_goal_resp(f, s, gg))
        self.g_cur, self.pos_pre, self.t_assign = g, (pose[0], pose[1]), now
        self.nav_active, self.force_reassign = True, False

    def on_goal_resp(self, fut, seq, g):
        gh = fut.result()
        if not gh.accepted:
            self.blacklist.append((g[0], g[1], self.now() + 30.0))
            if seq == self.goal_seq:
                self.nav_active = False
            return
        gh.get_result_async().add_done_callback(lambda f, s=seq, gg=g: self.on_result(f, s, gg))

    def on_result(self, fut, seq, g):
        if seq != self.goal_seq:
            return

        result = fut.result()
        status = result.status
        nav_result = result.result

        self.get_logger().info(
                      f'NAV DIAGNOSTIC error_code={nav_result.error_code} '
                      f'error_msg="{nav_result.error_msg}"'
                     )

        pose = self.get_pose()

        if pose is not None:
            error = math.hypot(
                pose[0] - g[0],
                pose[1] - g[1]
            )
            self.get_logger().info(
                f'NAV RESULT status={status} '
                f'goal=({g[0]:.3f},{g[1]:.3f}) '
                f'pose=({pose[0]:.3f},{pose[1]:.3f}) '
                f'error={error:.3f}m'
            )
        else:
            self.get_logger().error(
                f'NAV RESULT status={status}, pose unavailable'
            )

        self.nav_active = False

        # A successful Nav2 goal must not be selected again immediately.
        # STATUS_SUCCEEDED = 4; keep the existing longer abort blacklist.
        if status == 4:
            self.blacklist.append(
                (g[0], g[1], self.now() + 10.0)
            )
        elif status == ABORTED:
            self.blacklist.append(
                (g[0], g[1], self.now() + 30.0)
            )

    # ---------------- main loop ----------------
    def tick(self):
        pose = self.get_pose()
        if pose is None or self.grid is None or not self.nav.server_is_ready():
            return
        now = self.now()
        if self.frontier_cache is None:
            self.frontier_cache = detect_frontiers(self.grid, self.min_cells)
        sizes, reps = self.frontier_cache
        self.publish_markers(reps)
        n_c = len(sizes)
        if n_c == 0:
            self.no_front_since = self.no_front_since if self.no_front_since is not None else now
            if not self.done and now - self.no_front_since >= self.done_hold:
                self.done = True
                self.done_pub.publish(Bool(data=True))
                self.get_logger().info(f'no frontiers left in my map -> exploration complete (sim t={now:.1f}s)')
        else:
            self.no_front_since = None
            if self.done:
                self.done = False
                self.done_pub.publish(Bool(data=False))
        if self.done and (self.mode == 'nearest' or self.n_robots == 1):
            return
        # stuck detection -> temporary nearest-frontier fallback (extension, not in the paper)
        self.hist.append((now, pose[0], pose[1]))
        while self.hist and now - self.hist[0][0] > self.stuck_window:
            self.hist.popleft()
        if n_c > 0 and self.nav_active and self.g_cur is not None and \
                math.hypot(pose[0] - self.g_cur[0], pose[1] - self.g_cur[1]) > self.reach_tol and \
                now - self.hist[0][0] > 0.9 * self.stuck_window and \
                math.hypot(pose[0] - self.hist[0][1], pose[1] - self.hist[0][2]) < self.stuck_dist:
            self.get_logger().warn('robot looks stuck -> nearest-frontier fallback for 15 s')
            if self.g_cur:
                self.blacklist.append((self.g_cur[0], self.g_cur[1], now + 30.0))
            self.fallback_until, self.force_reassign = now + 15.0, True
            self.hist.clear()
        if self.geo_cache is None:
            self.geo_cache = Geodesic(self.grid, self.res)
        geo = self.geo_cache
        if self.mode == 'nearest':
            g_new = self.select_nearest(geo, sizes, reps, pose)
        else:
            g_new = self.select_mef(geo, sizes, reps, pose, now)
        self.assign(g_new, pose, now)

    def publish_markers(self, reps):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id, m.ns, m.id = 'map', 'frontiers', 0
        m.type, m.action = Marker.SPHERE_LIST, Marker.ADD
        m.scale.x = m.scale.y = m.scale.z = 0.2
        m.color.r, m.color.a = 1.0, 1.0
        m.pose.orientation.w = 1.0
        for rc in reps:
            x, y = self.rc_to_xy(*rc)
            m.points.append(Point(x=x, y=y, z=0.1))
        ma.markers.append(m)
        if self.g_cur is not None:
            gm = Marker()
            gm.header.frame_id, gm.ns, gm.id = 'map', 'goal', 1
            gm.type, gm.action = Marker.SPHERE, Marker.ADD
            gm.pose.position.x, gm.pose.position.y, gm.pose.position.z = self.g_cur[0], self.g_cur[1], 0.15
            gm.pose.orientation.w = 1.0
            gm.scale.x = gm.scale.y = gm.scale.z = 0.3
            gm.color.g, gm.color.a = 1.0, 1.0
            ma.markers.append(gm)
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    node = MefExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
