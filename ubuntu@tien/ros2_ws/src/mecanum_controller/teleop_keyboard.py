#!/usr/bin/env python3
import sys
import select
import termios
import tty
import rclpy
from geometry_msgs.msg import Twist

msg = """
------------------------------------------
Dieu khien robot Mecanum bang ban phim:
   i : Tien
   , : Lui
   j : Truot trai
   l : Truot phai
   u : xoau nguoc
   o : xoay xuoi
   k : Dung lai
CTRL-C de thoat
------------------------------------------
"""

moveBindings = {
    'i': (0.15, 0.0, 0.0),   # Tien
    ',': (-0.15, 0.0, 0.0),  # Lui
    'j': (0.0, 0.2, 0.0),   # Truot trai
    'l': (0.0, -0.2, 0.0),  # Truot phai
    'u': (0.0, 0.0, 0.4),   # Quay nguoc
    'o': (0.0, 0.0, -0.4),  # Quay xuoi
    'k': (0.0, 0.0, 0.0),   # Dung
}

def getKey(settings):
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
    if rlist:
        key = sys.stdin.read(1)
    else:
        key = ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    rclpy.init()
    node = rclpy.create_node('simple_teleop_keyboard')
    pub = node.create_publisher(Twist, '/cmd_vel', 10)
    settings = termios.tcgetattr(sys.stdin)

    x = 0.0
    y = 0.0
    th = 0.0

    try:
        print(msg)
        while True:
            key = getKey(settings)
            if key in moveBindings.keys():
                x = moveBindings[key][0]
                y = moveBindings[key][1]
                th = moveBindings[key][2]
                print(f"Lenh -> Tien/Lui: {x}, Truot Trai/Phai: {y}")
            elif key == '\x03':  # Ctrl+C
                break

            twist = Twist()
            twist.linear.x = x
            twist.linear.y = y
            twist.angular.z = th
            pub.publish(twist)

    except Exception as e:
        print(e)

    finally:
        twist = Twist()
        pub.publish(twist)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
