#!/usr/bin/env python3
"""Two-layer communication network (paper Sec. II-B).

Low-speed layer (always available): robot positions  ->  /comm/positions
High-speed layer (only within r_comm): dynamic graph G=(V,E) ->  /comm/graph (JSON string)
    edge e_ij exists  <=>  ||pos_i - pos_j|| < r_comm            (eqs. 1-2)
The map merger only exchanges maps along these edges.
"""
import json
import math

import rclpy
from geometry_msgs.msg import Pose, PoseArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class CommManager(Node):
    def __init__(self):
        super().__init__('comm_manager')
        self.declare_parameter('robot_names', ['tb3_1', 'tb3_2', 'tb3_3'])
        self.declare_parameter('spawn_xy', [0.0] * 6)
        self.declare_parameter('r_comm', 4.0)       # metres; <= 0 means infinite (perfect comms)
        self.declare_parameter('publish_hz', 2.0)
        self.names = list(self.get_parameter('robot_names').value)
        xy = list(self.get_parameter('spawn_xy').value)
        self.spawn = [(xy[2*i], xy[2*i+1]) for i in range(len(self.names))]
        r = float(self.get_parameter('r_comm').value)
        self.r_comm = math.inf if r <= 0.0 else r
        self.n = len(self.names)
        self.pos = [None] * self.n
        self.prev_edges = None
        for i, nm in enumerate(self.names):
            self.create_subscription(
                Odometry,
                f'/{nm}/odom',
                lambda m, i=i: self._on_odom(m, i),
                10
            )
        self.pos_pub = self.create_publisher(PoseArray, '/comm/positions', 10)
        self.graph_pub = self.create_publisher(String, '/comm/graph', LATCHED)
        self.create_timer(1.0 / float(self.get_parameter('publish_hz').value), self.tick)
        self.get_logger().info(f'comm_manager: {self.n} robots, r_comm={self.r_comm}')

    def _on_odom(self, msg, i):
        p = msg.pose.pose.position
        self.pos[i] = (p.x + self.spawn[i][0], p.y + self.spawn[i][1])

    def tick(self):
        if any(p is None for p in self.pos):
            return
        arr = PoseArray()
        arr.header.frame_id = 'world'
        arr.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.pos:
            p = Pose()
            p.position.x, p.position.y, p.orientation.w = x, y, 1.0
            arr.poses.append(p)
        self.pos_pub.publish(arr)

        edges = [(i, j) for i in range(self.n) for j in range(i + 1, self.n)
                 if math.dist(self.pos[i], self.pos[j]) < self.r_comm]
        parent = list(range(self.n))

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a
        for i, j in edges:
            parent[find(i)] = find(j)
        comps = {}
        for i in range(self.n):
            comps.setdefault(find(i), []).append(i)
        msg = String()
        msg.data = json.dumps({'edges': edges, 'components': list(comps.values())})
        self.graph_pub.publish(msg)
        if edges != self.prev_edges:
            self.get_logger().info(f'high-speed links: {edges if edges else "none (low-speed only)"}')
            self.prev_edges = edges


def main():
    rclpy.init()
    node = CommManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
