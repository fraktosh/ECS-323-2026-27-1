#!/usr/bin/env python3
"""Odometry-only leader-follower for two TurtleBot3 (ROS 2).
 
The follower tracks a target POSE: a point at a fixed offset from the leader,
with the leader's heading, and copies the leader's measured velocity
(feed-forward). That keeps both robots pointing the same way.
 
The follower waits until the leader has actually moved, then follows.
Start poses must be given as parameters (see follower_start below): odometry
alone cannot tell the robots where they stand relative to each other.
"""
import math
 
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist
except ImportError:            # lets the control law be tested without ROS
    rclpy = None
    Node = object
 
 
def yaw_from_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))
 
 
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
 
 
def clamp(v, lo, hi):
    return max(lo, min(hi, v))
 
 
def to_world(msg, sx, sy, syaw):
    """Convert a robot's odom pose into the shared world frame."""
    p = msg.pose.pose.position
    oyaw = yaw_from_q(msg.pose.pose.orientation)
    c, s = math.cos(syaw), math.sin(syaw)
    return (sx + c * p.x - s * p.y,
            sy + s * p.x + c * p.y,
            wrap(syaw + oyaw))
 
 
DEFAULTS = dict(
    kv=0.8,                # forward gain on distance error
    kw=1.6,                # turn gain on heading error
    vmax=0.18,             # m/s
    wmax=1.2,              # rad/s
    start_dist=0.10,       # start moving above this position error (m)
    stop_dist=0.05,        # stop below this position error (m)
    head_start=0.17,       # start rotating above this heading error (rad, ~10 deg)
    head_stop=0.05,        # stop rotating below this heading error (rad, ~3 deg)
    blend_dist=0.5,        # below this distance, heading blends to the leader's heading
    pos_deadband=0.02,     # ignore position error below this (m)
    yaw_deadband=0.05,     # ignore heading error below this (rad, ~3 deg)
    leader_v_thresh=0.015,  # leader counts as "moving" above this speed (m/s)
    leader_w_thresh=0.05,   # ... or above this turn rate (rad/s)
    leader_move_dist=0.03,  # follower waits until leader has moved this far (m)
    leader_move_yaw=0.05,   # ... or turned this much (rad)
    cmd_alpha=0.30,        # low-pass factor on output commands (1.0 = no filter)
)
 
 
def control(f, l, lv, lw, off, moving, P):
    """f, l: (x, y, yaw) world poses of follower and leader.
    lv, lw: leader linear/angular speed. off: (x, y) offset in leader frame.
    Returns (v, w, moving)."""
    fx, fy, fyaw = f
    lx, ly, lyaw = l
    cl, sl = math.cos(lyaw), math.sin(lyaw)
    cf, sf = math.cos(fyaw), math.sin(fyaw)
 
    # target pose = leader pose shifted by the formation offset
    tx = lx + cl * off[0] - sl * off[1]
    ty = ly + sl * off[0] + cl * off[1]
    dx, dy = tx - fx, ty - fy
    rho = math.hypot(dx, dy)
    eth = wrap(lyaw - fyaw)                 # heading error to the leader
    ex = cf * dx + sf * dy                  # target distance along follower heading
 
    # deadbands: ignore tiny errors
    if rho < P['pos_deadband']:
        rho = 0.0
    if abs(eth) < P['yaw_deadband']:
        eth = 0.0
 
    # start/stop logic with hysteresis
    leader_active = (abs(lv) > P['leader_v_thresh'] or
                     abs(lw) > P['leader_w_thresh'])
    if moving:
        if (not leader_active and rho < P['stop_dist']
                and abs(eth) < P['head_stop']):
            moving = False
    elif leader_active or rho > P['start_dist'] or abs(eth) > P['head_start']:
        moving = True
    if not moving:
        return 0.0, 0.0, False
 
    # Desired heading: face the target when far, face the leader's heading
    # when close. If the target is behind us, don't turn around: just align
    # with the leader and wait for it to come back into formation.
    wb = clamp((rho - P['stop_dist']) / (P['blend_dist'] - P['stop_dist']),
               0.0, 1.0)
    bearing = math.atan2(dy, dx)
    db = wrap(bearing - lyaw)
    if rho > P['stop_dist']:
        # target lies opposite the leader's heading (e.g. leader spun in
        # place): drive to it first, align afterwards. Avoids the 180-degree
        # ambiguity of blending two opposite headings.
        wb = max(wb, clamp((abs(db) - 1.2) / 0.7, 0.0, 1.0))
    if ex < -0.03:
        wb = 0.0
    psi = wrap(lyaw + wb * db)
    eh = wrap(psi - fyaw)
 
    # velocity of the target point itself (leader motion incl. its turning)
    vtx = lv * cl - lw * (sl * off[0] + cl * off[1])
    vty = lv * sl + lw * (cl * off[0] - sl * off[1])
    vff = cf * vtx + sf * vty
 
    v = clamp(vff + P['kv'] * ex, 0.0, P['vmax']) * max(0.0, math.cos(eh))
    w = clamp(P['kw'] * eh + (1.0 - wb) * lw, -P['wmax'], P['wmax'])
 
    # output deadband
    if abs(v) < 0.01:
        v = 0.0
    if abs(w) < 0.05:
        w = 0.0
 
    # Already in formation AND the leader is standing still -> stop.
    # (While the leader is driving, being inside the stop radius is the
    # normal tracking state, so the follower must keep moving.)
    if not leader_active and rho < P['stop_dist'] and abs(eth) < P['head_stop']:
        return 0.0, 0.0, False
    return v, w, True
 
 
class OdomFollower(Node):
    def __init__(self):
        super().__init__('odom_follower')
        d = self.declare_parameter
        d('leader_start', [0.0, 0.0, 0.0])      # x, y, yaw(rad) in world frame
        d('follower_start', [-0.5, 0.0, 0.0])
        d('leader_odom', '/tb3_0/odom')
        d('follower_odom', '/tb3_1/odom')
        d('follower_cmd', '/tb3_1/cmd_vel')
        d('gap', -1.0)       # <=0: keep the start offset; >0: fixed gap behind leader
        d('lateral', 0.0)    # sideways offset, used only when gap > 0 (left = +)
        for k, val in DEFAULTS.items():
            d(k, val)
 
        g = lambda n: self.get_parameter(n).value
        self.ls = list(g('leader_start'))
        self.fs = list(g('follower_start'))
        self.P = {k: float(g(k)) for k in DEFAULTS}
 
        # formation offset expressed in the leader's frame (x forward, y left)
        if g('gap') > 0.0:
            self.off = (-g('gap'), g('lateral'))
        else:
            dx, dy = self.fs[0] - self.ls[0], self.fs[1] - self.ls[1]
            c, s = math.cos(self.ls[2]), math.sin(self.ls[2])
            self.off = (c * dx + s * dy, -s * dx + c * dy)
        self.get_logger().info(
            f'Formation offset in leader frame: x={self.off[0]:.2f} m, '
            f'y={self.off[1]:.2f} m')
 
        self.leader = None
        self.follower = None
        self.leader_origin = None        # first leader odom pose seen
        self.leader_has_moved = False    # follower waits for this
 
        # filtered leader velocity
        self.lv = 0.0
        self.lw = 0.0
 
        # filtered output command
        self.last_v = 0.0
        self.last_w = 0.0
 
        self.last_leader_t = self.get_clock().now()
        self.moving = False
 
        self.create_subscription(Odometry, g('leader_odom'), self.on_leader,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, g('follower_odom'), self.on_follower,
                                 qos_profile_sensor_data)
        self.pub = self.create_publisher(Twist, g('follower_cmd'), 10)
        self.create_timer(0.05, self.step)
 
    def on_leader(self, msg):
        self.leader = msg
        self.last_leader_t = self.get_clock().now()
 
        tw = msg.twist.twist
        self.lv += 0.4 * (tw.linear.x - self.lv)
        self.lw += 0.4 * (tw.angular.z - self.lw)
 
        # latch once the leader has really moved (distance or rotation)
        p = msg.pose.pose.position
        yaw = yaw_from_q(msg.pose.pose.orientation)
        if self.leader_origin is None:
            self.leader_origin = (p.x, p.y, yaw)
        elif not self.leader_has_moved:
            moved = math.hypot(p.x - self.leader_origin[0],
                               p.y - self.leader_origin[1])
            turned = abs(wrap(yaw - self.leader_origin[2]))
            if (moved > self.P['leader_move_dist'] or
                    turned > self.P['leader_move_yaw']):
                self.leader_has_moved = True
                self.get_logger().info('Leader moved: following started.')
 
    def on_follower(self, msg):
        self.follower = msg
 
    def halt(self):
        self.last_v = 0.0
        self.last_w = 0.0
        self.moving = False
        self.pub.publish(Twist())
 
    def step(self):
        if self.leader is None or self.follower is None:
            return
 
        age = (self.get_clock().now() - self.last_leader_t).nanoseconds / 1e9
        if age > 1.0:                       # lost leader data -> stop
            self.halt()
            return
 
        if not self.leader_has_moved:       # wait for the leader to start
            self.halt()
            return
 
        f = to_world(self.follower, *self.fs)
        l = to_world(self.leader, *self.ls)
 
        v, w, self.moving = control(f, l, self.lv, self.lw, self.off,
                                    self.moving, self.P)
 
        # smooth the commands (low-pass filter)
        a = self.P['cmd_alpha']
        self.last_v += a * (v - self.last_v)
        self.last_w += a * (w - self.last_w)
        v, w = self.last_v, self.last_w
 
        # kill the filter's long tail
        if abs(v) < 0.005:
            v = 0.0
        if abs(w) < 0.02:
            w = 0.0
 
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.pub.publish(cmd)
 
    def stop(self):
        cmd = Twist()
        for _ in range(10):
            self.pub.publish(cmd)
 
 
def main():
    rclpy.init()
    node = OdomFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
 