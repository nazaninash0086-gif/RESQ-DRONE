#!/usr/bin/env python3
"""Simple keyboard teleop for RESQ-DRONE (publishes String commands).

Controls:
  t = takeoff, l = land, h = return home, space = stop/hover
  w/s = forward/backward, a/d = left/right
  q/e = rotate left/right, r/f = up/down
  x = emergency stop
"""
import sys
import termios
import tty
import select

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


KEYMAP = {
    't': 'TAKEOFF',
    'l': 'LAND',
    'h': 'RETURN_HOME',
    ' ': 'STOP',
    'w': 'FORWARD',
    's': 'BACKWARD',
    'a': 'LEFT',
    'd': 'RIGHT',
    'q': 'ROTATE_LEFT',
    'e': 'ROTATE_RIGHT',
    'r': 'UP',
    'f': 'DOWN',
    'x': 'EMERGENCY_STOP',
}


def get_key(timeout=0.1):
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            return sys.stdin.read(1)
        return ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = Node('resq_keyboard_teleop')
    pub = node.create_publisher(String, '/resq/drone/command', 10)
    print('RESQ-DRONE keyboard teleop (simulation)')
    print('t takeoff | l land | h home | space stop | w/s fwd/back | a/d left/right | q/e yaw | r/f up/down | x EMERGENCY | ctrl-c quit')
    try:
        while rclpy.ok():
            key = get_key(0.1)
            if not key:
                continue
            if key == '\x03':
                break
            cmd = KEYMAP.get(key.lower())
            if cmd:
                msg = String()
                msg.data = cmd
                pub.publish(msg)
                print(f'\rCommand: {cmd}           ', end='', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('\nTeleop exited.')


if __name__ == '__main__':
    main()
