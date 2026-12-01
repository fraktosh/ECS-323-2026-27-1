import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def yaw_from_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def to_world(msg, sx, sy, syaw):
    p = msg.pose.pose.position
    oyaw = yaw_from_q(msg.pose.pose.orientation)
    c, s = math.cos(syaw), math.sin(syaw)
    return (sx + c * p.x - s * p.y, sy + s * p.x + c * p.y, wrap(syaw + oyaw))


def direction(v, w):
    parts = []
    if v > 0.01:
        parts.append('FORWARD')
    elif v < -0.01:
        parts.append('BACKWARD')
    if w > 0.05:
        parts.append('TURNING LEFT')
    elif w < -0.05:
        parts.append('TURNING RIGHT')
    return ' + '.join(parts) if parts else 'STOPPED'


class Monitor(Node):
    def __init__(self):
        super().__init__('swarm_monitor')
        d = self.declare_parameter
        d('leader_start', [0.0, 0.0, 0.0])
        d('follower_start', [-0.5, 0.0, 0.0])
        d('leader_odom', '/tb3_0/odom')
        d('follower_odom', '/tb3_1/odom')
        d('leader_cmd', '/tb3_0/cmd_vel')
        d('follower_cmd', '/tb3_1/cmd_vel')
        d('gap', -1.0)
        d('lateral', 0.0)
        d('rate', 2.0)
        g = lambda n: self.get_parameter(n).value
        self.ls, self.fs = list(g('leader_start')), list(g('follower_start'))

        if g('gap') > 0.0:
            self.off = (-g('gap'), g('lateral'))
        else:
            dx, dy = self.fs[0] - self.ls[0], self.fs[1] - self.ls[1]
            c, s = math.cos(self.ls[2]), math.sin(self.ls[2])
            self.off = (c * dx + s * dy, -s * dx + c * dy)

        self.lo = self.fo = None
        self.lcmd = self.fcmd = None
        self.t_lo = self.t_fo = 0.0
        self.create_subscription(Odometry, g('leader_odom'), self.cb_lo, qos_profile_sensor_data)
        self.create_subscription(Odometry, g('follower_odom'), self.cb_fo, qos_profile_sensor_data)
        self.create_subscription(Twist, g('leader_cmd'), lambda m: setattr(self, 'lcmd', m), 10)
        self.create_subscription(Twist, g('follower_cmd'), lambda m: setattr(self, 'fcmd', m), 10)
        self.create_timer(1.0 / g('rate'), self.show)

    def cb_lo(self, m):
        self.lo, self.t_lo = m, time.time()

    def cb_fo(self, m):
        self.fo, self.t_fo = m, time.time()

    def robot_block(self, name, odom, start, cmd, t_rx):
        if odom is None:
            return [f'{name}: waiting for odometry...']
        x, y, yaw = to_world(odom, *start)
        v = odom.twist.twist.linear.x
        w = odom.twist.twist.angular.z
        age = time.time() - t_rx
        lines = [
            f'{name}   (odom age {age:.2f}s{"  STALE!" if age > 1.0 else ""})',
            f'  position   x={x:+.3f} m   y={y:+.3f} m',
            f'  heading    {math.degrees(yaw):+7.1f} deg',
            f'  speed      linear={v:+.3f} m/s   angular={w:+.3f} rad/s ({math.degrees(w):+.1f} deg/s)',
            f'  motion     {direction(v, w)}',
        ]
        if cmd is not None:
            lines.append(f'  cmd_vel    linear={cmd.linear.x:+.3f}   angular={cmd.angular.z:+.3f}')
        return lines

    def show(self):
        out = ['=' * 66, ' SWARM MONITOR  (leader -> follower)', '=' * 66]
        out += self.robot_block('LEADER  tb3_0', self.lo, self.ls, self.lcmd, self.t_lo)
        out.append('-' * 66)
        out += self.robot_block('FOLLOWER tb3_1', self.fo, self.fs, self.fcmd, self.t_fo)
        out.append('-' * 66)

        if self.lo is not None and self.fo is not None:
            lx, ly, lyaw = to_world(self.lo, *self.ls)
            fx, fy, fyaw = to_world(self.fo, *self.fs)
            dx, dy = fx - lx, fy - ly
            dist = math.hypot(dx, dy)
            c, s = math.cos(lyaw), math.sin(lyaw)
            long_ = c * dx + s * dy          # + means follower is ahead of leader
            lat = -s * dx + c * dy
            err_x, err_y = long_ - self.off[0], lat - self.off[1]
            lv = self.lo.twist.twist.linear.x
            fv = self.fo.twist.twist.linear.x
            out += [
                f' distance between robots : {dist:.3f} m',
                f' follower in leader frame: along={long_:+.3f} m   side={lat:+.3f} m',
                f' desired offset           : along={self.off[0]:+.3f} m   side={self.off[1]:+.3f} m',
                f' formation error          : along={err_x:+.3f} m   side={err_y:+.3f} m',
                f' heading difference       : {math.degrees(wrap(fyaw - lyaw)):+.1f} deg',
                f' speed difference (F - L) : {fv - lv:+.3f} m/s',
            ]
            if long_ > 0.0:
                out.append(' WARNING: follower is AHEAD of the leader')
        print('\033[2J\033[H' + '\n'.join(out), flush=True)


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()