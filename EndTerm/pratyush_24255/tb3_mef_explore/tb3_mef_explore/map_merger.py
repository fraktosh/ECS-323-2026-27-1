#!/usr/bin/env python3
"""Inter-robot map merging (paper Sec. II-C, Algorithm 1).

Each robot i keeps its OWN knowledge map  K_i = F_i (+) own_slam_i,  where F_i is what it learned from
others. Whenever robots are in the same connected component of the high-speed graph, they exchange
knowledge:  F_i <- F_i (+) K_j.  Knowledge persists after the robots separate.
Every robot's map is published as /<ns>/merged_map in that robot's own `map` frame.

Simulation shortcut: spawn poses are known, so maps are aligned by a translation (all robots are spawned
with yaw = 0) instead of feature-based alignment. One process simulates all robots' maps, but robot i
only ever receives data from robot j while an edge i-j exists, so information flow matches the paper.
"""
import json

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .grid_utils import merge_grids

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class MapMerger(Node):
    def __init__(self):
        super().__init__('map_merger')
        self.declare_parameter('robot_names', ['tb3_1', 'tb3_2', 'tb3_3'])
        self.declare_parameter('spawn_xy', [0.0] * 6)       # world x,y of each robot's spawn (= its map origin)
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('grid_size_m', 30.0)         # shared grid covers [-size/2, size/2]^2 in world
        self.declare_parameter('update_hz', 1.0)
        self.names = list(self.get_parameter('robot_names').value)
        self.n = len(self.names)
        xy = list(self.get_parameter('spawn_xy').value)
        self.spawn = [(xy[2 * i], xy[2 * i + 1]) for i in range(self.n)]
        self.res = float(self.get_parameter('resolution').value)
        size = float(self.get_parameter('grid_size_m').value)
        self.N = int(round(size / self.res))
        self.g0 = -size / 2.0
        self.own = [None] * self.n
        self.foreign = [np.full((self.N, self.N), -1, dtype=np.int8) for _ in range(self.n)]
        self.last = [None] * self.n
        self.components = [[i] for i in range(self.n)]
        self.pubs = []
        for i, nm in enumerate(self.names):
            self.create_subscription(OccupancyGrid, f'/{nm}/map', lambda m, i=i: self.on_map(m, i), LATCHED)
            self.pubs.append(self.create_publisher(OccupancyGrid, f'/{nm}/merged_map', LATCHED))
        self.create_subscription(String, '/comm/graph', self.on_graph, LATCHED)
        self.create_timer(1.0 / float(self.get_parameter('update_hz').value), self.tick)
        self._warned = False

    def on_graph(self, msg):
        self.components = json.loads(msg.data)['components']

    def on_map(self, msg, i):
        if abs(msg.info.resolution - self.res) > 1e-6:
            if not self._warned:
                self.get_logger().error(f'SLAM resolution {msg.info.resolution} != merger resolution {self.res}')
                self._warned = True
            return
        h, w = msg.info.height, msg.info.width
        a = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        dx = int(round((msg.info.origin.position.x + self.spawn[i][0] - self.g0) / self.res))
        dy = int(round((msg.info.origin.position.y + self.spawn[i][1] - self.g0) / self.res))
        g = np.full((self.N, self.N), -1, dtype=np.int8)
        r0, c0 = max(dy, 0), max(dx, 0)
        r1, c1 = min(dy + h, self.N), min(dx + w, self.N)
        if r1 > r0 and c1 > c0:
            g[r0:r1, c0:c1] = a[r0 - dy:r1 - dy, c0 - dx:c1 - dx]
        self.own[i] = g

    def tick(self):
        if all(o is None for o in self.own):
            return
        K = [merge_grids(self.foreign[i], self.own[i]) if self.own[i] is not None
             else self.foreign[i].copy() for i in range(self.n)]
        for comp in self.components:                # robots linked by high-speed comm share maps
            if len(comp) < 2:
                continue
            U = K[comp[0]]
            for j in comp[1:]:
                U = merge_grids(U, K[j])
            for i in comp:
                self.foreign[i] = merge_grids(self.foreign[i], U)
                K[i] = U.copy()
        stamp = self.get_clock().now().to_msg()
        for i in range(self.n):
            if self.last[i] is not None and np.array_equal(self.last[i], K[i]):
                continue
            self.last[i] = K[i]
            m = OccupancyGrid()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.info.resolution = self.res
            m.info.width = m.info.height = self.N
            m.info.origin.position.x = self.g0 - self.spawn[i][0]
            m.info.origin.position.y = self.g0 - self.spawn[i][1]
            m.info.origin.orientation.w = 1.0
            m.data = K[i].ravel().tolist()
            self.pubs[i].publish(m)


def main():
    rclpy.init()
    node = MapMerger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
