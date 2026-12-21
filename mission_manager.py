#!/usr/bin/env python3
"""RESQ-DRONE mission manager.

Tracks mission state, search zones, and a simple mission summary.
This is intentionally conservative: no autonomous flight is commanded based on
unverified obstacle detection.
"""
import json
import time
from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry


class MissionManager(Node):
    def __init__(self):
        super().__init__('resq_mission_manager')
        self.declare_parameter('default_search_zones', ['Alpha', 'Bravo'])
        default_zones = list(self.get_parameter('default_search_zones').value)

        self.state = 'IDLE'  # IDLE, ACTIVE, PAUSED, COMPLETED, ABORTED
        self.current_zone = default_zones[0] if default_zones else 'Alpha'
        self.zones = {z: {'name': z, 'status': 'PENDING'} for z in default_zones}
        self.start_time = None
        self.elapsed_accum = 0.0
        self.last_tick = None
        self.events_count = 0
        self.last_pose = None
        self.path_points = []  # list of [x,y,z]
        self.notes = []

        self.cmd_sub = self.create_subscription(String, '/resq/mission/cmd', self.on_cmd, 10)
        self.event_sub = self.create_subscription(String, '/resq/events', self.on_event, 10)
        self.odom_sub = self.create_subscription(Odometry, '/resq_drone/odometry', self.on_odom, 10)

        self.status_pub = self.create_publisher(String, '/resq/mission/status', 10)
        self.drone_cmd_pub = self.create_publisher(String, '/resq/drone/command', 10)

        self.timer = self.create_timer(1.0, self.tick)
        self.get_logger().info('Mission manager ready.')

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.last_pose = {'x': float(p.x), 'y': float(p.y), 'z': float(p.z)}
        if self.state == 'ACTIVE':
            if not self.path_points:
                self.path_points.append([p.x, p.y, p.z])
            else:
                lx, ly, lz = self.path_points[-1]
                if ((p.x-lx)**2 + (p.y-ly)**2 + (p.z-lz)**2) ** 0.5 > 0.5:
                    self.path_points.append([round(p.x,2), round(p.y,2), round(p.z,2)])
                    if len(self.path_points) > 2000:
                        self.path_points = self.path_points[-2000:]

    def on_event(self, msg: String):
        try:
            evt = json.loads(msg.data)
        except Exception:
            return
        self.events_count += 1
        self.notes.append({
            'time': datetime.now().isoformat(timespec='seconds'),
            'type': evt.get('event_label', evt.get('event_category', 'event')),
            'id': evt.get('event_id', ''),
        })
        self.notes = self.notes[-100:]

    def on_cmd(self, msg: String):
        cmd = msg.data.strip().upper()
        self.get_logger().info(f'Mission command: {cmd}')
        if cmd == 'START_MISSION':
            self.state = 'ACTIVE'
            if self.start_time is None:
                self.start_time = time.time()
            self.last_tick = time.time()
            if self.current_zone in self.zones:
                self.zones[self.current_zone]['status'] = 'IN_PROGRESS'
        elif cmd == 'PAUSE_MISSION':
            if self.state == 'ACTIVE':
                self._accumulate()
                self.state = 'PAUSED'
        elif cmd == 'RESUME_MISSION':
            if self.state == 'PAUSED':
                self.state = 'ACTIVE'
                self.last_tick = time.time()
        elif cmd == 'STOP_MISSION':
            self._accumulate()
            self.state = 'ABORTED'
        elif cmd == 'COMPLETE_MISSION' or cmd == 'MARK_SEARCH_ZONE_COMPLETE':
            self._mark_zone_complete(self.current_zone)
        elif cmd.startswith('MARK_ZONE:'):
            zone = cmd.split(':', 1)[1].strip().title()
            if zone:
                if zone not in self.zones:
                    self.zones[zone] = {'name': zone, 'status': 'PENDING'}
                self.current_zone = zone
                if self.state == 'ACTIVE':
                    self.zones[zone]['status'] = 'IN_PROGRESS'
        elif cmd == 'RETURN_TO_HOME':
            # delegate to control node
            self.drone_cmd_pub.publish(String(data='RETURN_HOME'))
            self.notes.append({'time': datetime.now().isoformat(timespec='seconds'), 'type': 'Return to Home requested', 'id': ''})
        elif cmd == 'RESET_MISSION':
            self.__init__()  # simple reset
        else:
            self.get_logger().warn(f'Unknown mission command: {cmd}')
        self.publish_status()

    def _mark_zone_complete(self, zone):
        if zone in self.zones:
            self.zones[zone]['status'] = 'COMPLETED'
        # pick next pending
        next_zone = None
        for name, z in self.zones.items():
            if z['status'] == 'PENDING':
                next_zone = name
                break
        if next_zone:
            self.current_zone = next_zone
            if self.state == 'ACTIVE':
                self.zones[next_zone]['status'] = 'IN_PROGRESS'
        else:
            self._accumulate()
            self.state = 'COMPLETED'

    def _accumulate(self):
        if self.state == 'ACTIVE' and self.last_tick is not None:
            self.elapsed_accum += time.time() - self.last_tick
            self.last_tick = None

    def elapsed_seconds(self):
        if self.state == 'ACTIVE' and self.last_tick is not None:
            return self.elapsed_accum + (time.time() - self.last_tick)
        return self.elapsed_accum

    def progress_percent(self):
        if not self.zones:
            return 0.0
        done = sum(1 for z in self.zones.values() if z['status'] == 'COMPLETED')
        return round(100.0 * done / len(self.zones), 1)

    def tick(self):
        self.publish_status()

    def publish_status(self):
        status = {
            'state': self.state,
            'current_zone': self.current_zone,
            'zones': list(self.zones.values()),
            'progress_percent': self.progress_percent(),
            'elapsed_seconds': round(self.elapsed_seconds(), 1),
            'events_count': self.events_count,
            'last_pose': self.last_pose,
            'path_points': self.path_points[-300:],
            'notes': self.notes[-20:],
            'autonomous_obstacle_avoidance': False,
            'limitations': 'Conservative simulation mode. No autonomous flight from unverified detections. Manual control available.',
        }
        self.status_pub.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
