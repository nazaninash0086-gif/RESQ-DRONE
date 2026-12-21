#!/usr/bin/env python3
"""RESQ-DRONE event manager.

- Receives detection/test events on /resq/events_in (std_msgs/String JSON)
- Attaches latest drone pose and camera frame
- Persists event log (JSON/CSV) and images
- Publishes confirmed/stored events on /resq/events (std_msgs/String JSON)
- Publishes RViz markers on /resq/alert_markers
"""
import json
import os
import csv
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from visualization_msgs.msg import Marker, MarkerArray
from cv_bridge import CvBridge


EVENT_CATEGORIES = {
    'person_detected': 'Person Detected',
    'possible_person_under_rubble': 'Possible Person Under Rubble',
    'damaged_wall': 'Damaged Wall',
    'collapsed_building': 'Collapsed Building',
    'rubble_detected': 'Rubble Detected',
    'possible_injured_person': 'Possible Injured Person',
    'possible_unresponsive_person': 'Possible Unresponsive Person',
    'unknown_object': 'Unknown Object',
    'search_zone_completed': 'Search Zone Completed',
}

# Safety: categories that must never be presented as confirmed by vision alone
REQUIRES_HUMAN_VERIFICATION = {
    'possible_person_under_rubble',
    'possible_injured_person',
    'possible_unresponsive_person',
}


class EventManager(Node):
    def __init__(self):
        super().__init__('resq_event_manager')
        self.declare_parameter('reports_dir', '')
        self.declare_parameter('detection_cooldown_sec', 8.0)

        reports_param = self.get_parameter('reports_dir').get_parameter_value().string_value
        if reports_param:
            self.reports_dir = Path(reports_param)
        else:
            # default to workspace-local reports dir when running from source
            self.reports_dir = Path.home() / 'RESQ-DRONE' / 'reports'
        self.images_dir = self.reports_dir / 'images'
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self.json_path = self.reports_dir / 'events.json'
        self.csv_path = self.reports_dir / 'events.csv'
        self.cooldown = float(self.get_parameter('detection_cooldown_sec').value)

        self.bridge = CvBridge()
        self.latest_odom = None
        self.latest_image = None
        self.last_event_time_by_cat = {}
        self.events = self._load_events()
        self.marker_id = 0

        self.sub_in = self.create_subscription(String, '/resq/events_in', self.on_event_in, 20)
        self.sub_odom = self.create_subscription(Odometry, '/resq_drone/odometry', self.on_odom, 10)
        self.sub_img = self.create_subscription(Image, '/resq_drone/camera/image_raw', self.on_image, 10)
        self.sub_cmd = self.create_subscription(String, '/resq/events_cmd', self.on_events_cmd, 10)

        self.pub_event = self.create_publisher(String, '/resq/events', 20)
        self.pub_markers = self.create_publisher(MarkerArray, '/resq/alert_markers', 10)

        self.get_logger().info(f'Event manager ready. Reports dir: {self.reports_dir}')
        # publish existing markers after startup
        self.publish_all_markers()

    def _load_events(self):
        if self.json_path.exists():
            try:
                return json.loads(self.json_path.read_text())
            except Exception as e:
                self.get_logger().warn(f'Could not read events.json: {e}')
        return []

    def _save_events(self):
        self.reports_dir.mkdir(parents=True, exist_ok=True)
        self.json_path.write_text(json.dumps(self.events, indent=2))
        # CSV
        fieldnames = ['event_id','event_category','timestamp','x','y','z','confidence','verification_status','source','image_path','description']
        with self.csv_path.open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=fieldnames)
            w.writeheader()
            for e in self.events:
                row = {k: e.get(k, '') for k in fieldnames}
                pos = e.get('drone_position', {})
                row['x'] = pos.get('x', '')
                row['y'] = pos.get('y', '')
                row['z'] = pos.get('z', '')
                w.writerow(row)

    def on_odom(self, msg):
        self.latest_odom = msg

    def on_image(self, msg):
        self.latest_image = msg

    def on_events_cmd(self, msg: String):
        # simple commands: clear_test, republish
        cmd = msg.data.strip().lower()
        if cmd == 'republish':
            for e in self.events[-50:]:
                self.pub_event.publish(String(data=json.dumps(e)))
            self.publish_all_markers()
        elif cmd == 'reload':
            self.events = self._load_events()
            self.publish_all_markers()

    def on_event_in(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'Invalid event payload JSON: {e}')
            return

        category = str(payload.get('event_category', 'unknown_object')).strip().lower()
        if category not in EVENT_CATEGORIES:
            # allow display name mapping
            inv = {v.lower(): k for k, v in EVENT_CATEGORIES.items()}
            category = inv.get(category, 'unknown_object')

        source = str(payload.get('source', 'manual_test')).strip().lower()
        is_sim = source in ('simulation', 'test', 'manual_test', 'simulated_test')
        now = time.time()
        last = self.last_event_time_by_cat.get(category, 0)
        if (now - last) < self.cooldown and not payload.get('force', False):
            self.get_logger().info(f'Cooldown active for {category}, skipping duplicate alert.')
            return
        self.last_event_time_by_cat[category] = now

        pos = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        if self.latest_odom:
            p = self.latest_odom.pose.pose.position
            pos = {'x': round(float(p.x), 3), 'y': round(float(p.y), 3), 'z': round(float(p.z), 3)}
        # allow explicit override
        if isinstance(payload.get('drone_position'), dict):
            pos.update({k: float(v) for k, v in payload['drone_position'].items() if k in ('x','y','z')})

        event_id = f"EVT-{datetime.now(timezone.utc).strftime('%Y%m%d-%H%M%S')}-{len(self.events)+1:04d}"
        timestamp = datetime.now().astimezone().isoformat(timespec='seconds')
        confidence = float(payload.get('confidence', 0.0))
        confidence = max(0.0, min(1.0, confidence))

        # Verification / safety labeling
        if category in REQUIRES_HUMAN_VERIFICATION:
            verification = 'Requires Human Verification'
        else:
            verification = str(payload.get('verification_status', 'Unverified'))

        description = str(payload.get('description', '')).strip()
        if not description:
            description = self._default_description(category, is_sim)

        # Enforce honest labeling
        if category == 'possible_unresponsive_person':
            # Never label as dead/confirmed
            description = description.replace('dead', 'possible unresponsive').replace('Dead', 'Possible unresponsive')
            if 'Requires Human Verification' not in description:
                description = description + ' (Requires Human Verification; not confirmed by vision.)'
        if category == 'possible_person_under_rubble':
            if 'sensor fusion' not in description.lower():
                description = description + ' (Experimental indication only; requires validated sensor fusion such as thermal/acoustic/radar.)'
        if is_sim:
            verification = f"SIMULATION / TEST EVENT - {verification}"

        image_path = ''
        if self.latest_image is not None:
            try:
                cv_img = self.bridge.imgmsg_to_cv2(self.latest_image, desired_encoding='bgr8')
                fname = f"{event_id}_{category}.jpg"
                fpath = self.images_dir / fname
                # draw overlay
                import cv2
                overlay = cv_img.copy()
                label = EVENT_CATEGORIES[category]
                color = (0, 0, 255) if 'unresponsive' in category or 'injured' in category else (0, 165, 255)
                cv2.rectangle(overlay, (0,0), (cv_img.shape[1], 40), (0,0,0), -1)
                cv2.addWeighted(overlay, 0.5, cv_img, 0.5, 0, cv_img)
                cv2.putText(cv_img, f"RESQ-DRONE | {label}", (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
                cv2.putText(cv_img, f"{timestamp}  z={pos['z']:.1f}m", (10, cv_img.shape[0]-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,255,255), 1)
                cv2.imwrite(str(fpath), cv_img)
                image_path = str(fpath)
            except Exception as e:
                self.get_logger().warn(f'Could not save event image: {e}')

        event = {
            'event_id': event_id,
            'event_category': category,
            'event_label': EVENT_CATEGORIES[category],
            'timestamp': timestamp,
            'drone_position': pos,
            'confidence': round(confidence, 3),
            'camera_image': image_path,
            'image_path': image_path,
            'verification_status': verification,
            'description': description,
            'source': 'simulated_test' if is_sim else 'sensor_detection',
        }

        self.events.append(event)
        self._save_events()
        self.pub_event.publish(String(data=json.dumps(event)))
        self.publish_marker_for_event(event)
        self.get_logger().info(f"Stored event {event_id} [{category}] sim={is_sim} conf={confidence}")

    def _default_description(self, category, is_sim):
        prefix = 'Simulated test event: ' if is_sim else 'Detected event: '
        defaults = {
            'person_detected': 'A human-shaped target/person was detected in the camera frame.',
            'possible_person_under_rubble': 'Possible trapped person indication near rubble. Experimental only; requires validated thermal/acoustic/radar sensor fusion.',
            'damaged_wall': 'Structural wall damage detected/marked in the search area.',
            'collapsed_building': 'Collapsed building structure detected/marked. Area may be unstable.',
            'rubble_detected': 'Rubble/debris field detected in the search zone.',
            'possible_injured_person': 'Possible injured person detected. Requires human verification and medical assessment.',
            'possible_unresponsive_person': 'Possible unresponsive person detected. Requires human verification; not confirmed by vision.',
            'unknown_object': 'Unknown object detected; operator review required.',
            'search_zone_completed': 'Search zone sweep marked as completed.',
        }
        return prefix + defaults.get(category, 'Event recorded.')

    def publish_marker_for_event(self, event):
        arr = MarkerArray()
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'resq_events'
        self.marker_id += 1
        m.id = self.marker_id
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        pos = event.get('drone_position', {})
        m.pose.position.x = float(pos.get('x', 0.0))
        m.pose.position.y = float(pos.get('y', 0.0))
        m.pose.position.z = max(0.3, float(pos.get('z', 0.0)))
        m.pose.orientation.w = 1.0
        m.scale.x = 0.35
        m.scale.y = 0.35
        m.scale.z = 0.35
        color = self._color_for_category(event.get('event_category', 'unknown_object'))
        m.color.r, m.color.g, m.color.b, m.color.a = color
        m.text = event.get('event_label', 'Event')
        arr.markers.append(m)

        # text marker
        t = Marker()
        t.header = m.header
        t.ns = 'resq_event_labels'
        t.id = self.marker_id + 10000
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x = m.pose.position.x
        t.pose.position.y = m.pose.position.y
        t.pose.position.z = m.pose.position.z + 0.5
        t.scale.z = 0.35
        t.color.r = 1.0; t.color.g = 1.0; t.color.b = 1.0; t.color.a = 0.95
        t.text = f"{event.get('event_label','Event')} ({event.get('confidence',0):.2f})"
        arr.markers.append(t)
        self.pub_markers.publish(arr)

    def publish_all_markers(self):
        # republish a compact marker set
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        self.pub_markers.publish(arr)
        self.marker_id = 0
        for e in self.events[-100:]:
            self.publish_marker_for_event(e)

    def _color_for_category(self, cat):
        colors = {
            'person_detected': (0.1, 0.9, 0.2, 0.9),
            'possible_person_under_rubble': (1.0, 0.5, 0.0, 0.9),
            'damaged_wall': (0.7, 0.7, 0.1, 0.9),
            'collapsed_building': (0.8, 0.1, 0.1, 0.9),
            'rubble_detected': (0.6, 0.4, 0.2, 0.9),
            'possible_injured_person': (1.0, 0.2, 0.2, 0.9),
            'possible_unresponsive_person': (0.8, 0.0, 0.4, 0.9),
            'unknown_object': (0.5, 0.5, 0.5, 0.9),
            'search_zone_completed': (0.1, 0.6, 1.0, 0.9),
        }
        return colors.get(cat, (0.5,0.5,0.5,0.9))


def main(args=None):
    rclpy.init(args=args)
    node = EventManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
