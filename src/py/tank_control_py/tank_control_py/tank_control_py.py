#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tank_interface.msg import TankCommand
import socket

class TankControl(Node):
    def __init__(self):
        super().__init__('tank_control')
        self.get_logger().info("TankControl创建！")

        # 参数化设置 IP 与端口
        self.declare_parameter('ip', '192.168.4.1')
        self.declare_parameter('port', 9000)

        self.ip_address = self.get_parameter('ip').value
        self.port = self.get_parameter('port').value

        # 初始化UDP通信
        self.init_udp()

        # 订阅速度消息
        self.command_sub = self.create_subscription(
            TankCommand,
            'tank_command',
            self.do_command,
            10
        )

    def __del__(self):
        self.send_command(0, 0)

    def init_udp(self):
        """初始化UDP socket"""
        self.socket_cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket_server = (self.ip_address, self.port)

    def do_command(self, msg):
        """处理接收到的命令"""
        left = msg.left_speed
        right = msg.right_speed
        self.send_command(left, right)

    def send_command(self, left, right):
        """发送命令到UDP服务器"""
        # 组织数据 (对应C++的std::vector<int8_t>)
        # Python的bytes类型更适合处理二进制数据
        buf = bytearray([
            0x24, 0xc1, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00
        ])
        buf[6] = left & 0xFF  # 确保是单字节
        buf[8] = right & 0xFF
        
        # 发送数据
        self.socket_cli.sendto(buf, self.socket_server)

def main(args=None):
    rclpy.init(args=args)
    tank_control = TankControl()
    rclpy.spin(tank_control)
    tank_control.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()