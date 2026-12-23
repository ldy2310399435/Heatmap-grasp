#!/usr/bin/env python3
"""监控 /joint_states:显示所有关节初始值,之后只打印有变化的关节(Δ 显示)"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class Monitor(Node):
    def __init__(self):
        super().__init__('joint_monitor')
        self.prev = None
        self.sub = self.create_subscription(JointState, '/joint_states', self.cb, 10)
        print('开始监控 /joint_states ... (Ctrl+C 退出)')

    def cb(self, msg):
        names = msg.name
        pos = msg.position
        if self.prev is None:
            print('初始位置:')
            for n, p in zip(names, pos):
                print(f'  {n:10s} {p:+.4f} rad ({p*57.2958:+.1f} deg)')
            print('-' * 50)
            self.prev = {n: p for n, p in zip(names, pos)}
            return
        for n, p in zip(names, pos):
            d = p - self.prev[n]
            if abs(d) > 0.0005:  # 阈值 ~0.03 度,过滤噪声
                print(f'{n:10s} {p:+.4f} rad  (Δ {d:+.4f} rad / {d*57.2958:+.2f} deg)')
        self.prev = {n: p for n, p in zip(names, pos)}

def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
