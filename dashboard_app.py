#!/usr/bin/env python3
"""RESQ-DRONE Emergency Dashboard (English UI).

Tkinter dashboard that connects to ROS 2 topics for:
- live camera feed
- drone odometry/state
- mission status
- emergency events
- manual control commands
- simulation test-event injection
"""
import json
import os
import threading
import time
import queue
import subprocess
import csv
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import tkinter as tk
from tkinter import ttk, messagebox, filedialog

try:
    from PIL import Image as PILImage, ImageTk
except Exception:
    PILImage = None
    ImageTk = None

import cv2
import numpy as np


EVENT_TYPES = [
    ("person_detected", "PERSON DETECTED"),
    ("possible_person_under_rubble", "POSSIBLE PERSON UNDER RUBBLE"),
    ("damaged_wall", "DAMAGED WALL"),
    ("collapsed_building", "COLLAPSED BUILDING"),
    ("rubble_detected", "RUBBLE DETECTED"),
    ("possible_injured_person", "POSSIBLE INJURED PERSON"),
    ("possible_unresponsive_person", "POSSIBLE UNRESPONSIVE PERSON"),
    ("unknown_object", "UNKNOWN OBJECT"),
    ("search_zone_completed", "SEARCH ZONE COMPLETED"),
]
EVENT_LABEL_TO_KEY = {v: k for k, v in EVENT_TYPES}
EVENT_KEY_TO_LABEL = {k: v for k, v in EVENT_TYPES}

SOUND_FILES = {
    "person_detected": "person_detected.wav",
    "possible_person_under_rubble": "possible_person_under_rubble.wav",
    "damaged_wall": "damaged_wall.wav",
    "collapsed_building": "collapsed_building.wav",
    "rubble_detected": "rubble_detected.wav",
    "possible_injured_person": "possible_injured_person.wav",
    "possible_unresponsive_person": "possible_unresponsive_person.wav",
    "unknown_object": "unknown_object.wav",
    "search_zone_completed": "search_zone_completed.wav",
    "mission_completed": "mission_completed.wav",
}


class SoundManager:
    """Play distinct alert WAV files through ALSA/PipeWire (`aplay`).

    The default ALSA device on the target laptop is the PipeWire plugin, which
    routes to the laptop speakers. Every playback attempt is logged to
    `logs/dashboard_sound.log` so audio problems can be diagnosed from the UI.
    """

    def __init__(self, sounds_dir: Path):
        self.sounds_dir = sounds_dir
        self.enabled = True
        self.volume = 0.8
        self._last_play = {}
        self._cooldown = 3.0
        self._lock = threading.Lock()
        self._current_proc = None
        # Allow overriding the output device without code changes:
        #   RESQ_AUDIO_DEVICE=plughw:1,0 ./scripts/run_resq.sh
        self.device = os.environ.get('RESQ_AUDIO_DEVICE', 'default')
        self.log_path = sounds_dir.parent.parent / 'logs' / 'dashboard_sound.log'
        try:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
        except Exception:
            pass
        self._log(f'Audio manager ready. Device={self.device}, sounds={sounds_dir}')

    def _log(self, message: str):
        try:
            with self.log_path.open('a', encoding='utf-8') as fh:
                fh.write(f'{datetime.now().isoformat(timespec="seconds")} {message}\n')
        except Exception:
            pass

    def play(self, event_key: str, force=False):
        if not self.enabled:
            self._log(f'SKIP {event_key}: alerts muted')
            return
        if self.volume <= 0.01:
            self._log(f'SKIP {event_key}: volume is zero')
            return
        now = time.time()
        with self._lock:
            last = self._last_play.get(event_key, 0)
            if not force and (now - last) < self._cooldown:
                self._log(f'SKIP {event_key}: cooldown active')
                return
            self._last_play[event_key] = now
        wav = self.sounds_dir / SOUND_FILES.get(event_key, "")
        if not wav.exists():
            self._log(f'MISSING sound file for {event_key}: {wav}')
            return
        cmd = ['aplay', '-q', '-D', self.device, str(wav)]
        self._log(f'PLAY {event_key}: {" ".join(cmd)}')
        try:
            with self._lock:
                if self._current_proc and self._current_proc.poll() is None:
                    self._current_proc.terminate()
                self._current_proc = subprocess.Popen(
                    cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True
                )
                proc = self._current_proc
            threading.Thread(target=self._report_result, args=(proc, event_key), daemon=True).start()
        except Exception as exc:
            self._log(f'FAILED to start aplay for {event_key}: {exc}')

    def _report_result(self, proc, event_key: str):
        try:
            _, err = proc.communicate(timeout=10)
            msg = (err or '').strip().replace('\n', ' ')[:300]
            self._log(f'DONE {event_key}: exit={proc.returncode} {msg}')
        except subprocess.TimeoutExpired:
            self._log(f'TIMEOUT {event_key}')

    def stop(self):
        with self._lock:
            if self._current_proc and self._current_proc.poll() is None:
                self._current_proc.terminate()


class DashboardRosNode(Node):
    def __init__(self, ui_queue: queue.Queue):
        super().__init__('resq_emergency_dashboard')
        self.ui_queue = ui_queue
        self.bridge = CvBridge()
        self.latest_image = None
        self.latest_odom = None
        self.flight_state = "UNKNOWN"

        self.cmd_pub = self.create_publisher(String, '/resq/drone/command', 10)
        self.speed_pub = self.create_publisher(Float32, '/resq/drone/speed_scale_cmd', 10)
        self.mission_cmd_pub = self.create_publisher(String, '/resq/mission/cmd', 10)
        self.event_in_pub = self.create_publisher(String, '/resq/events_in', 10)
        self.events_cmd_pub = self.create_publisher(String, '/resq/events_cmd', 10)

        self.create_subscription(Image, '/resq_drone/camera/image_raw', self.on_image, 10)
        self.create_subscription(Odometry, '/resq_drone/odometry', self.on_odom, 10)
        self.create_subscription(String, '/resq/drone/flight_state', self.on_flight_state, 10)
        self.create_subscription(String, '/resq/events', self.on_event, 20)
        self.create_subscription(String, '/resq/mission/status', self.on_mission_status, 10)

        self.get_logger().info('Dashboard ROS node started.')

    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.ui_queue.put(('image', frame))
        except Exception:
            pass

    def on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        speed = float((v.x**2 + v.y**2 + v.z**2) ** 0.5)
        data = {
            'x': float(p.x), 'y': float(p.y), 'z': float(p.z),
            'speed': speed,
        }
        self.ui_queue.put(('odom', data))

    def on_flight_state(self, msg: String):
        self.ui_queue.put(('flight_state', msg.data))

    def on_event(self, msg: String):
        try:
            evt = json.loads(msg.data)
            self.ui_queue.put(('event', evt))
        except Exception:
            pass

    def on_mission_status(self, msg: String):
        try:
            st = json.loads(msg.data)
            self.ui_queue.put(('mission', st))
        except Exception:
            pass

    def send_command(self, cmd: str):
        self.cmd_pub.publish(String(data=cmd))

    def send_speed(self, value: float):
        self.speed_pub.publish(Float32(data=float(value)))

    def send_mission_cmd(self, cmd: str):
        self.mission_cmd_pub.publish(String(data=cmd))

    def send_test_event(self, event_key: str):
        payload = {
            'event_category': event_key,
            'confidence': 0.75,
            'source': 'simulated_test',
            'verification_status': 'Requires Human Verification' if event_key in {
                'possible_person_under_rubble','possible_injured_person','possible_unresponsive_person'
            } else 'Unverified',
            'description': f'Simulated test event triggered from dashboard for {EVENT_KEY_TO_LABEL.get(event_key, event_key)}.',
            'force': True,
        }
        self.event_in_pub.publish(String(data=json.dumps(payload)))


class ResqDashboardApp:
    def __init__(self, root: tk.Tk, ros_node: DashboardRosNode, project_root: Path):
        self.root = root
        self.node = ros_node
        self.project_root = project_root
        self.reports_dir = project_root / 'reports'
        self.images_dir = self.reports_dir / 'images'
        self.images_dir.mkdir(parents=True, exist_ok=True)
        self.sounds = SoundManager(project_root / 'assets' / 'sounds')
        self.ui_queue = self.node.ui_queue

        self.latest_frame = None
        self.latest_photo = None
        self.latest_odom = {'x':0.0,'y':0.0,'z':0.0,'speed':0.0}
        self.flight_state = 'UNKNOWN'
        self.mission_status = {'state': 'IDLE', 'current_zone': '-', 'progress_percent': 0.0, 'events_count': 0, 'elapsed_seconds': 0.0, 'path_points': [], 'limitations': ''}
        self.events = []  # list of dict
        self.path_points = []
        self.event_markers = []
        self.sim_mode = tk.BooleanVar(value=True)
        self.sound_enabled = tk.BooleanVar(value=True)
        self.volume = tk.DoubleVar(value=80)
        self.speed_var = tk.DoubleVar(value=60)
        self.filter_type = tk.StringVar(value='All Event Types')
        self.filter_status = tk.StringVar(value='All Statuses')
        self.search_text = tk.StringVar(value='')

        self._build_ui()
        self._load_existing_events()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.bind('<Key>', self.on_key)
        self._poll_queue()
        self._refresh_clock()

    def _build_ui(self):
        self.root.title("RESQ-DRONE — Emergency Response Dashboard")
        self.root.geometry("1500x920")
        self.root.configure(bg='#0f1720')

        style = ttk.Style()
        try:
            style.theme_use('clam')
        except Exception:
            pass
        style.configure('TLabel', background='#0f1720', foreground='#e6eef6')
        style.configure('TFrame', background='#0f1720')
        style.configure('Card.TLabelframe', background='#162231', foreground='#e6eef6')
        style.configure('Card.TLabelframe.Label', background='#162231', foreground='#7dd3fc', font=('Sans', 10, 'bold'))
        style.configure('TButton', font=('Sans', 9, 'bold'), padding=5)
        style.configure('Accent.TButton', font=('Sans', 9, 'bold'))

        header = tk.Frame(self.root, bg='#0b3d5c', height=70)
        header.pack(fill='x', side='top')
        header.pack_propagate(False)
        tk.Label(header, text="RESQ-DRONE", font=('Sans', 24, 'bold'), fg='#ffffff', bg='#0b3d5c').pack(side='left', padx=18, pady=10)
        tk.Label(header, text="Intelligent Search, Rescue and Disaster Response System (Simulation)", font=('Sans', 11), fg='#cfe8f7', bg='#0b3d5c').pack(side='left', padx=10, pady=20)
        self.conn_label = tk.Label(header, text="ROS 2: CONNECTING", font=('Sans', 10, 'bold'), fg='#ffe082', bg='#0b3d5c')
        self.conn_label.pack(side='right', padx=16)
        self.clock_label = tk.Label(header, text="", font=('Sans', 10), fg='#e0f2fe', bg='#0b3d5c')
        self.clock_label.pack(side='right', padx=16)

        main = tk.Frame(self.root, bg='#0f1720')
        main.pack(fill='both', expand=True, padx=8, pady=8)

        left = tk.Frame(main, bg='#0f1720')
        left.pack(side='left', fill='both', expand=True)
        right = tk.Frame(main, bg='#0f1720', width=520)
        right.pack(side='right', fill='y')
        right.pack_propagate(False)

        # Camera + status row
        top_row = tk.Frame(left, bg='#0f1720')
        top_row.pack(fill='both', expand=True)

        cam_frame = ttk.LabelFrame(top_row, text="Live Drone Camera", style='Card.TLabelframe')
        cam_frame.pack(side='left', fill='both', expand=True, padx=4, pady=4)
        self.camera_label = tk.Label(cam_frame, text="Waiting for camera feed...\nTopic: /resq_drone/camera/image_raw", bg='#081018', fg='#9fb3c8', font=('Sans', 12))
        self.camera_label.pack(fill='both', expand=True, padx=6, pady=6)
        cam_info = tk.Frame(cam_frame, bg='#162231')
        cam_info.pack(fill='x')
        self.cam_status = tk.Label(cam_info, text="Camera: waiting", bg='#162231', fg='#9fb3c8', font=('Sans', 9))
        self.cam_status.pack(side='left', padx=8, pady=4)
        tk.Label(cam_info, text="Simulation only - no real-world detection claims", bg='#162231', fg='#fbbf24', font=('Sans', 9, 'italic')).pack(side='right', padx=8)

        status_frame = ttk.LabelFrame(top_row, text="System Status", style='Card.TLabelframe')
        status_frame.pack(side='left', fill='y', padx=4, pady=4)
        self.status_vars = {}
        fields = [
            ("Drone Connection Status", "DISCONNECTED"),
            ("3D Simulation Status", "Gazebo/ROS (see launch)"),
            ("Current Flight Mode", "UNKNOWN"),
            ("Battery Simulation", "100%"),
            ("Altitude", "0.00 m"),
            ("Speed", "0.00 m/s"),
            ("Coordinates", "x=0.00 y=0.00 z=0.00"),
            ("Current Mission", "IDLE"),
            ("Mission Progress", "0%"),
        ]
        for i, (k, v) in enumerate(fields):
            tk.Label(status_frame, text=k+":", bg='#162231', fg='#9fb3c8', font=('Sans', 9), anchor='w', width=22).grid(row=i, column=0, sticky='w', padx=8, pady=4)
            var = tk.StringVar(value=v)
            lbl = tk.Label(status_frame, textvariable=var, bg='#162231', fg='#e6eef6', font=('Sans', 10, 'bold'), anchor='w', width=24)
            lbl.grid(row=i, column=1, sticky='w', padx=8, pady=4)
            self.status_vars[k] = var

        # Controls + map
        mid_row = tk.Frame(left, bg='#0f1720')
        mid_row.pack(fill='both', expand=False)

        ctrl = ttk.LabelFrame(mid_row, text="Drone Control Panel", style='Card.TLabelframe')
        ctrl.pack(side='left', fill='both', expand=True, padx=4, pady=4)
        self._build_controls(ctrl)

        map_frame = ttk.LabelFrame(mid_row, text="Mission Map (2D) / RViz2 Integration", style='Card.TLabelframe')
        map_frame.pack(side='left', fill='both', expand=True, padx=4, pady=4)
        self.map_canvas = tk.Canvas(map_frame, width=420, height=320, bg='#0a1520', highlightthickness=0)
        self.map_canvas.pack(fill='both', expand=True, padx=6, pady=6)
        self.map_legend = tk.Label(map_frame, text="Legend: blue=drone  green=path  yellow=search zone  red=restricted  orange=events  cyan=safe landing", bg='#162231', fg='#9fb3c8', font=('Sans', 8), wraplength=420, justify='left')
        self.map_legend.pack(fill='x', padx=6, pady=2)

        # Mission panel
        mission = ttk.LabelFrame(left, text="Mission Management", style='Card.TLabelframe')
        mission.pack(fill='x', padx=4, pady=4)
        self._build_mission_panel(mission)

        # Right side: events + reports
        events_frame = ttk.LabelFrame(right, text="Emergency Events Panel", style='Card.TLabelframe')
        events_frame.pack(fill='both', expand=True, padx=4, pady=4)
        self._build_events_panel(events_frame)

        report_frame = ttk.LabelFrame(right, text="Report Management", style='Card.TLabelframe')
        report_frame.pack(fill='x', padx=4, pady=4)
        self._build_report_panel(report_frame)

        self._draw_map()

    def _build_controls(self, parent):
        btns = tk.Frame(parent, bg='#162231')
        btns.pack(fill='both', expand=True, padx=6, pady=6)
        def b(text, cmd, r, c, color='#334155', fg='#ffffff', colspan=1):
            btn = tk.Button(btns, text=text, command=cmd, bg=color, fg=fg, activebackground='#475569', font=('Sans', 9, 'bold'), width=12, height=1)
            btn.grid(row=r, column=c, columnspan=colspan, padx=3, pady=3, sticky='ew')
            return btn

        b('TAKE OFF', lambda: self.send_drone_cmd('TAKEOFF'), 0, 0, '#15803d')
        b('LAND', lambda: self.send_drone_cmd('LAND'), 0, 1, '#1d4ed8')
        b('EMERGENCY STOP', self.emergency_stop, 0, 2, '#b91c1c')
        b('FORWARD', lambda: self.send_drone_cmd('FORWARD'), 1, 1, '#334155')
        b('ROTATE LEFT', lambda: self.send_drone_cmd('ROTATE_LEFT'), 1, 0, '#475569')
        b('ROTATE RIGHT', lambda: self.send_drone_cmd('ROTATE_RIGHT'), 1, 2, '#475569')
        b('LEFT', lambda: self.send_drone_cmd('LEFT'), 2, 0, '#334155')
        b('STOP / HOVER', lambda: self.send_drone_cmd('STOP'), 2, 1, '#6b7280')
        b('RIGHT', lambda: self.send_drone_cmd('RIGHT'), 2, 2, '#334155')
        b('UP', lambda: self.send_drone_cmd('UP'), 3, 0, '#0f766e')
        b('BACKWARD', lambda: self.send_drone_cmd('BACKWARD'), 3, 1, '#334155')
        b('DOWN', lambda: self.send_drone_cmd('DOWN'), 3, 2, '#0f766e')
        b('RETURN HOME', lambda: self.send_drone_cmd('RETURN_HOME'), 4, 0, '#7c3aed', colspan=2)
        b('RESET EMERGENCY', self.reset_emergency, 4, 2, '#92400e')

        for i in range(3):
            btns.grid_columnconfigure(i, weight=1)

        speed_frame = tk.Frame(parent, bg='#162231')
        speed_frame.pack(fill='x', padx=8, pady=6)
        tk.Label(speed_frame, text='Speed Control', bg='#162231', fg='#9fb3c8', font=('Sans', 9, 'bold')).pack(anchor='w')
        self.speed_label = tk.Label(speed_frame, text='Speed: 60%', bg='#162231', fg='#e6eef6', font=('Sans', 9))
        self.speed_label.pack(anchor='w')
        tk.Scale(speed_frame, from_=10, to=100, orient='horizontal', variable=self.speed_var, command=self.on_speed_change,
                 bg='#162231', fg='#e6eef6', highlightthickness=0, troughcolor='#334155', length=280).pack(fill='x')

        toggles = tk.Frame(parent, bg='#162231')
        toggles.pack(fill='x', padx=8, pady=4)
        tk.Checkbutton(toggles, text='Simulation/Test Mode (for manual event injection)', variable=self.sim_mode, bg='#162231', fg='#fbbf24', selectcolor='#0f1720', activebackground='#162231', font=('Sans', 9)).pack(anchor='w')
        tk.Label(parent, text='Keyboard: arrows/WASD move, Q/E rotate, R/F up/down, T takeoff, L land, H home, Space stop, X emergency', bg='#162231', fg='#93a7bd', font=('Sans', 8), wraplength=420, justify='left').pack(fill='x', padx=8, pady=4)

    def _build_mission_panel(self, parent):
        row = tk.Frame(parent, bg='#162231')
        row.pack(fill='x', padx=6, pady=6)
        tk.Button(row, text='START MISSION', command=lambda: self.send_mission_cmd('START_MISSION'), bg='#15803d', fg='white', font=('Sans', 9, 'bold'), width=14).pack(side='left', padx=3)
        tk.Button(row, text='PAUSE MISSION', command=lambda: self.send_mission_cmd('PAUSE_MISSION'), bg='#a16207', fg='white', font=('Sans', 9, 'bold'), width=14).pack(side='left', padx=3)
        tk.Button(row, text='RESUME MISSION', command=lambda: self.send_mission_cmd('RESUME_MISSION'), bg='#1d4ed8', fg='white', font=('Sans', 9, 'bold'), width=14).pack(side='left', padx=3)
        tk.Button(row, text='STOP MISSION', command=lambda: self.send_mission_cmd('STOP_MISSION'), bg='#991b1b', fg='white', font=('Sans', 9, 'bold'), width=14).pack(side='left', padx=3)
        tk.Button(row, text='MARK ZONE COMPLETE', command=self.mark_zone_complete, bg='#0f766e', fg='white', font=('Sans', 9, 'bold'), width=18).pack(side='left', padx=3)

        row2 = tk.Frame(parent, bg='#162231')
        row2.pack(fill='x', padx=6, pady=4)
        tk.Label(row2, text='Active Search Zone:', bg='#162231', fg='#9fb3c8', font=('Sans', 9)).pack(side='left')
        self.zone_var = tk.StringVar(value='Alpha')
        self.zone_box = ttk.Combobox(row2, textvariable=self.zone_var, values=['Alpha', 'Bravo', 'Charlie', 'Delta'], width=12, state='normal')
        self.zone_box.pack(side='left', padx=6)
        tk.Button(row2, text='SET ZONE', command=self.set_zone, bg='#475569', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=4)
        tk.Button(row2, text='MARK EVENT LOCATION', command=self.mark_event_location, bg='#7c3aed', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=4)
        tk.Button(row2, text='RETURN TO HOME', command=lambda: self.send_drone_cmd('RETURN_HOME'), bg='#6d28d9', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=4)

        self.mission_summary = tk.Label(parent, text='Mission: IDLE | Zone: Alpha | Progress: 0% | Events: 0 | Elapsed: 0s', bg='#162231', fg='#e6eef6', font=('Sans', 9), anchor='w', justify='left')
        self.mission_summary.pack(fill='x', padx=8, pady=4)
        self.mission_limits = tk.Label(parent, text='Safety: conservative simulation mode; no autonomous obstacle avoidance from unverified detections.', bg='#162231', fg='#fbbf24', font=('Sans', 8), anchor='w')
        self.mission_limits.pack(fill='x', padx=8, pady=(0,6))

    def _build_events_panel(self, parent):
        # simulation event injection
        sim = tk.Frame(parent, bg='#162231')
        sim.pack(fill='x', padx=6, pady=4)
        tk.Label(sim, text='Simulate/Test Event:', bg='#162231', fg='#fbbf24', font=('Sans', 9, 'bold')).pack(anchor='w')
        row = tk.Frame(sim, bg='#162231')
        row.pack(fill='x', pady=2)
        self.sim_event_var = tk.StringVar(value='PERSON DETECTED')
        ttk.Combobox(row, textvariable=self.sim_event_var, values=[label for _, label in EVENT_TYPES], width=30, state='readonly').pack(side='left', padx=2)
        tk.Button(row, text='TRIGGER TEST EVENT', command=self.trigger_test_event, bg='#b45309', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=4)
        tk.Button(row, text='REPLAY ALERT', command=self.replay_selected_alert, bg='#475569', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=4)

        # sound controls
        snd = tk.Frame(parent, bg='#162231')
        snd.pack(fill='x', padx=6, pady=4)
        tk.Checkbutton(snd, text='Sound Alerts Enabled', variable=self.sound_enabled, command=self.on_sound_toggle, bg='#162231', fg='#e6eef6', selectcolor='#0f1720', activebackground='#162231').pack(side='left')
        tk.Label(snd, text='Volume', bg='#162231', fg='#9fb3c8').pack(side='left', padx=(10,2))
        tk.Scale(snd, from_=0, to=100, orient='horizontal', variable=self.volume, command=self.on_volume_change, bg='#162231', fg='#e6eef6', highlightthickness=0, troughcolor='#334155', length=120).pack(side='left')
        tk.Button(snd, text='TEST SOUND', command=self.test_sound, bg='#0e7490', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=(10, 2))
        tk.Label(snd, text='(speakers via ALSA/PipeWire)', bg='#162231', fg='#64748b', font=('Sans', 8)).pack(side='left')

        # filters
        filt = tk.Frame(parent, bg='#162231')
        filt.pack(fill='x', padx=6, pady=4)
        tk.Label(filt, text='Filter:', bg='#162231', fg='#9fb3c8').pack(side='left')
        ttk.Combobox(filt, textvariable=self.filter_type, values=['All Event Types'] + [l for _, l in EVENT_TYPES], width=24, state='readonly').pack(side='left', padx=3)
        ttk.Combobox(filt, textvariable=self.filter_status, values=['All Statuses','SIMULATION / TEST EVENT','Requires Human Verification','Unverified'], width=22, state='readonly').pack(side='left', padx=3)
        tk.Button(filt, text='APPLY', command=self.refresh_event_list, bg='#334155', fg='white').pack(side='left', padx=3)

        # event list and details
        body = tk.Frame(parent, bg='#162231')
        body.pack(fill='both', expand=True, padx=6, pady=4)
        self.event_list = tk.Listbox(body, height=10, bg='#0b1220', fg='#e6eef6', selectbackground='#1d4ed8', font=('Consolas', 9))
        self.event_list.pack(side='left', fill='both', expand=True)
        self.event_list.bind('<<ListboxSelect>>', lambda e: self.show_selected_event())
        scroll = tk.Scrollbar(body, command=self.event_list.yview)
        scroll.pack(side='left', fill='y')
        self.event_list.config(yscrollcommand=scroll.set)

        detail = tk.Frame(parent, bg='#162231')
        detail.pack(fill='both', expand=False, padx=6, pady=4)
        self.detail_text = tk.Text(detail, height=10, bg='#0b1220', fg='#dbeafe', font=('Sans', 9), wrap='word')
        self.detail_text.pack(fill='both', expand=True)
        self.detail_text.insert('1.0', 'Select an event to see details. Simulated/test events are clearly labeled and are not real detections.')
        self.detail_text.config(state='disabled')

        self.event_image_label = tk.Label(parent, text='Event image preview', bg='#081018', fg='#9fb3c8')
        self.event_image_label.pack(fill='x', padx=6, pady=4)

    def _build_report_panel(self, parent):
        row = tk.Frame(parent, bg='#162231')
        row.pack(fill='x', padx=6, pady=6)
        tk.Button(row, text='SAVE REPORT (JSON)', command=self.save_report_json, bg='#2563eb', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=3)
        tk.Button(row, text='EXPORT CSV', command=self.export_csv, bg='#0f766e', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=3)
        tk.Button(row, text='SAVE EVENT IMAGES', command=self.save_event_images_info, bg='#475569', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=3)
        row2 = tk.Frame(parent, bg='#162231')
        row2.pack(fill='x', padx=6, pady=4)
        tk.Button(row2, text='VIEW PREVIOUS EVENTS', command=self.load_previous_events, bg='#334155', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=3)
        tk.Button(row2, text='FILTER REPORTS', command=self.refresh_event_list, bg='#334155', fg='white', font=('Sans', 9, 'bold')).pack(side='left', padx=3)
        self.report_status = tk.Label(parent, text=f'Reports dir: {self.reports_dir}', bg='#162231', fg='#9fb3c8', font=('Sans', 8), anchor='w', wraplength=480, justify='left')
        self.report_status.pack(fill='x', padx=8, pady=(0,6))

    # ---------------- ROS queue ----------------
    def _poll_queue(self):
        try:
            while True:
                item = self.ui_queue.get_nowait()
                kind = item[0]
                if kind == 'image':
                    self.latest_frame = item[1]
                elif kind == 'odom':
                    self.latest_odom = item[1]
                    self._update_status_labels()
                    self._draw_map()
                elif kind == 'flight_state':
                    self.flight_state = item[1]
                    self._update_status_labels()
                elif kind == 'event':
                    self._on_event_received(item[1])
                elif kind == 'mission':
                    self.mission_status = item[1]
                    self._update_mission_panel()
                    self.path_points = self.mission_status.get('path_points', [])
                    self._draw_map()
        except queue.Empty:
            pass
        self._render_camera()
        self.root.after(60, self._poll_queue)

    def _render_camera(self):
        if self.latest_frame is None:
            return
        try:
            img = cv2.cvtColor(self.latest_frame, cv2.COLOR_BGR2RGB)
            h, w = img.shape[:2]
            max_w = 720
            max_h = 420
            scale = min(max_w / w, max_h / h)
            nw, nh = int(w*scale), int(h*scale)
            img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_AREA)
            pil = PILImage.fromarray(img)
            photo = ImageTk.PhotoImage(image=pil)
            self.latest_photo = photo
            self.camera_label.configure(image=photo, text='')
            self.cam_status.configure(text=f'Camera: LIVE  {w}x{h}  {time.strftime("%H:%M:%S")}')
        except Exception:
            pass

    def _update_status_labels(self):
        o = self.latest_odom
        fs = self.flight_state
        state = 'UNKNOWN'
        armed = '?'
        if 'state=' in fs:
            parts = dict(p.split('=',1) for p in fs.split(';') if '=' in p)
            state = parts.get('state', 'UNKNOWN')
            armed = parts.get('armed', '?')
        self.status_vars["Drone Connection Status"].set("CONNECTED (ROS 2 active)")
        self.conn_label.configure(text='ROS 2: CONNECTED', fg='#86efac')
        self.status_vars["Current Flight Mode"].set(state)
        self.status_vars["Altitude"].set(f"{o['z']:.2f} m")
        self.status_vars["Speed"].set(f"{o['speed']:.2f} m/s")
        self.status_vars["Coordinates"].set(f"x={o['x']:.2f} y={o['y']:.2f} z={o['z']:.2f}")
        # battery simulation from altitude/time
        batt = max(0, 100 - int(o['z']*1.5) - int((time.time() % 600)/30))
        self.status_vars["Battery Simulation"].set(f"{batt}% (simulated)")
        self.status_vars["3D Simulation Status"].set('Gazebo Sim + ros_gz_bridge (see launch)')

    def _update_mission_panel(self):
        ms = self.mission_status
        self.status_vars["Current Mission"].set(ms.get('state', 'IDLE'))
        self.status_vars["Mission Progress"].set(f"{ms.get('progress_percent', 0)}%")
        self.mission_summary.configure(text=(
            f"Mission: {ms.get('state','IDLE')} | Zone: {ms.get('current_zone','-')} | "
            f"Progress: {ms.get('progress_percent',0)}% | Events: {ms.get('events_count',0)} | "
            f"Elapsed: {ms.get('elapsed_seconds',0)}s"
        ))
        self.mission_limits.configure(text=ms.get('limitations', '') or 'Conservative simulation mode; no unverified autonomous navigation.')

    def _refresh_clock(self):
        self.clock_label.configure(text=datetime.now().strftime('%Y-%m-%d %H:%M:%S'))
        self.root.after(1000, self._refresh_clock)

    # ---------------- Drawing ----------------
    def _draw_map(self):
        c = self.map_canvas
        c.delete('all')
        w = int(c.winfo_width() or 420)
        h = int(c.winfo_height() or 320)
        # grid
        for i in range(0, w, 30):
            c.create_line(i, 0, i, h, fill='#12263a')
        for j in range(0, h, 30):
            c.create_line(0, j, w, j, fill='#12263a')
        # world mapping: x,y in [-20,20] to canvas
        def to_canvas(x, y):
            cx = w/2 + (x/20.0)*(w/2 - 15)
            cy = h/2 - (y/20.0)*(h/2 - 15)
            return cx, cy

        # search zones
        for (zx, zy, zw, zh, color, tag) in [
            (6,6,10,8,'#a16207','Zone Alpha'),
            (-6,8,8,6,'#b45309','Zone Bravo'),
            (-10,-2,4.4,4.4,'#0f766e','Safe Landing'),
            (14,-4,6,6,'#991b1b','Restricted Zone'),
        ]:
            x1,y1 = to_canvas(zx-zw/2, zy+zh/2)
            x2,y2 = to_canvas(zx+zw/2, zy-zh/2)
            c.create_rectangle(x1,y1,x2,y2, outline=color, width=2, dash=(4,3), tag=tag)
            c.create_text((x1+x2)/2, y1+10, text=tag, fill=color, font=('Sans', 8))

        # path
        pts = self.path_points + [[self.latest_odom['x'], self.latest_odom['y'], self.latest_odom['z']]]
        coords = []
        for p in pts:
            cc = to_canvas(float(p[0]), float(p[1]))
            coords.extend(cc)
        if len(coords) >= 4:
            c.create_line(coords, fill='#22c55e', width=2, smooth=True)
        # events
        for e in self.events:
            pos = e.get('drone_position', {})
            ex, ey = to_canvas(float(pos.get('x',0)), float(pos.get('y',0)))
            cat = e.get('event_category','')
            color = '#f97316'
            if cat == 'person_detected':
                color = '#ef4444'
            elif 'unresponsive' in cat:
                color = '#e11d48'
            elif cat == 'search_zone_completed':
                color = '#38bdf8'
            c.create_oval(ex-5,ey-5,ex+5,ey+5, fill=color, outline='white', width=1)
        # drone
        dx, dy = to_canvas(self.latest_odom['x'], self.latest_odom['y'])
        c.create_polygon(dx,dy-8, dx-6,dy+6, dx+6,dy+6, fill='#3b82f6', outline='white')
        c.create_text(dx+10, dy-10, text=f"z={self.latest_odom['z']:.1f}m", fill='#bfdbfe', font=('Sans', 8))

    # ---------------- Commands ----------------
    def send_drone_cmd(self, cmd):
        self.node.send_command(cmd)
        self.status_vars["Current Flight Mode"].set(f'CMD: {cmd}')
        if cmd == 'EMERGENCY_STOP':
            messagebox.showwarning('EMERGENCY STOP', 'Emergency stop sent to drone controller. Vehicle velocity is commanded to zero.')

    def emergency_stop(self):
        self.node.send_command('EMERGENCY_STOP')
        messagebox.showwarning('EMERGENCY STOP', 'Emergency Stop activated. Drone is held at zero velocity. Use RESET EMERGENCY to clear.')

    def reset_emergency(self):
        self.node.send_command('DISARM_EMERGENCY')
        messagebox.showinfo('Emergency Reset', 'Emergency state cleared. Drone is disarmed; use TAKE OFF to fly again.')

    def on_speed_change(self, val):
        value = float(val) / 100.0
        self.speed_label.configure(text=f'Speed: {int(val)}%')
        self.node.send_speed(value)

    def send_mission_cmd(self, cmd):
        self.node.send_mission_cmd(cmd)

    def set_zone(self):
        zone = self.zone_var.get().strip()
        if zone:
            self.node.send_mission_cmd(f'MARK_ZONE:{zone}')

    def mark_zone_complete(self):
        self.node.send_mission_cmd('MARK_SEARCH_ZONE_COMPLETE')
        self.sounds.play('search_zone_completed')

    def mark_event_location(self):
        # publishes a simulated event at current drone position
        self.trigger_test_event()

    def on_key(self, event):
        if isinstance(event.widget, (tk.Entry, ttk.Entry, ttk.Combobox, tk.Text)):
            return
        key = event.keysym.lower()
        mapping = {
            'up':'FORWARD','down':'BACKWARD','left':'LEFT','right':'RIGHT',
            'w':'FORWARD','s':'BACKWARD','a':'LEFT','d':'RIGHT',
            'q':'ROTATE_LEFT','e':'ROTATE_RIGHT','r':'UP','f':'DOWN',
            't':'TAKEOFF','l':'LAND','h':'RETURN_HOME','space':'STOP','x':'EMERGENCY_STOP',
        }
        cmd = mapping.get(key)
        if cmd:
            self.send_drone_cmd(cmd)

    # ---------------- Events ----------------
    def _on_event_received(self, evt):
        self.events.append(evt)
        if len(self.events) > 2000:
            self.events = self.events[-2000:]
        self.refresh_event_list()
        key = evt.get('event_category', 'unknown_object')
        self.sounds.play(key)
        self._save_events_cache()
        # auto-open latest detail
        self.event_list.selection_clear(0, 'end')
        self.event_list.selection_set('end')
        self.show_selected_event()

    def trigger_test_event(self):
        label = self.sim_event_var.get()
        key = EVENT_LABEL_TO_KEY.get(label, 'unknown_object')
        if not self.sim_mode.get():
            messagebox.showinfo('Test Mode Disabled', 'Enable Simulation/Test Mode before injecting manual test events.')
            return
        self.node.send_test_event(key)
        self.report_status.configure(text=f'Test event requested: {label} (SIMULATION / TEST EVENT)')

    def replay_selected_alert(self):
        sel = self.event_list.curselection()
        if not sel:
            self.sounds.play('person_detected', force=True)
            return
        evt = self.events[sel[-1]]
        self.sounds.play(evt.get('event_category','person_detected'), force=True)

    def on_sound_toggle(self):
        self.sounds.enabled = self.sound_enabled.get()
        if not self.sounds.enabled:
            self.sounds.stop()

    def on_volume_change(self, val):
        self.sounds.volume = float(val)/100.0

    def test_sound(self):
        """Manually verify the audio path (useful when no event has fired yet)."""
        was_enabled = self.sounds.enabled
        self.sounds.enabled = True
        self.sounds.play('person_detected', force=True)
        self.sounds.enabled = was_enabled
        self.report_status.configure(text='Sound test sent to ALSA/PipeWire (see logs/dashboard_sound.log)')

    def refresh_event_list(self):
        self.event_list.delete(0, 'end')
        ft = self.filter_type.get()
        fs = self.filter_status.get()
        for e in reversed(self.events):
            label = e.get('event_label', EVENT_KEY_TO_LABEL.get(e.get('event_category'), e.get('event_category','Event')))
            if ft != 'All Event Types' and label != ft:
                continue
            status = str(e.get('verification_status',''))
            if fs == 'SIMULATION / TEST EVENT' and 'SIMULATION' not in status.upper():
                continue
            if fs in ('Requires Human Verification','Unverified') and fs not in status:
                continue
            conf = float(e.get('confidence', 0))
            ts = e.get('timestamp','')
            self.event_list.insert('end', f"{e.get('event_id','-')} | {label} | {conf:.2f} | {ts[11:19]} | {status[:30]}")

    def show_selected_event(self):
        sel = self.event_list.curselection()
        if not sel:
            return
        # list is reversed
        idx = len(self.events) - 1 - sel[-1]
        if idx < 0 or idx >= len(self.events):
            return
        e = self.events[idx]
        pos = e.get('drone_position', {})
        txt = (
            f"Event ID: {e.get('event_id','-')}\n"
            f"Category: {e.get('event_label', e.get('event_category','-'))}\n"
            f"Time: {e.get('timestamp','-')}\n"
            f"Position: x={pos.get('x',0):.2f} y={pos.get('y',0):.2f} z={pos.get('z',0):.2f}\n"
            f"Confidence: {float(e.get('confidence',0)):.3f}\n"
            f"Source: {e.get('source','-')}\n"
            f"Verification: {e.get('verification_status','-')}\n"
            f"Image: {e.get('image_path') or e.get('camera_image') or '-'}\n\n"
            f"Description:\n{e.get('description','-')}\n"
        )
        self.detail_text.configure(state='normal')
        self.detail_text.delete('1.0','end')
        self.detail_text.insert('1.0', txt)
        self.detail_text.configure(state='disabled')
        img_path = e.get('image_path') or e.get('camera_image')
        if img_path and Path(img_path).exists() and PILImage is not None:
            try:
                img = PILImage.open(img_path).convert('RGB')
                img.thumbnail((360,180))
                photo = ImageTk.PhotoImage(img)
                self._event_photo = photo
                self.event_image_label.configure(image=photo, text='')
            except Exception:
                self.event_image_label.configure(text='Could not load event image.', image='')
        else:
            self.event_image_label.configure(text='No event image available', image='')

    # ---------------- Reports ----------------
    def _load_existing_events(self):
        path = self.reports_dir / 'events.json'
        if path.exists():
            try:
                self.events = json.loads(path.read_text())
            except Exception:
                self.events = []
        self.refresh_event_list()

    def _save_events_cache(self):
        try:
            (self.reports_dir / 'events_dashboard_cache.json').write_text(json.dumps(self.events, indent=2))
        except Exception:
            pass

    def save_report_json(self):
        self._load_existing_events()
        fname = f"resq_report_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
        path = self.reports_dir / fname
        report = {
            'project': 'RESQ-DRONE',
            'generated_at': datetime.now().isoformat(timespec='seconds'),
            'mode': 'simulation',
            'mission_status': self.mission_status,
            'event_count': len(self.events),
            'events': self.events,
            'disclaimer': 'Simulation project. Detection events may be simulated/test events and require human verification.',
        }
        try:
            path.write_text(json.dumps(report, indent=2))
            messagebox.showinfo('Report Saved', f'JSON report saved to:\n{path}')
            self.report_status.configure(text=f'Last saved: {path}')
        except Exception as e:
            messagebox.showerror('Save Error', str(e))

    def export_csv(self):
        path = self.reports_dir / f"resq_events_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        try:
            with path.open('w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['event_id','event_category','timestamp','x','y','z','confidence','verification_status','source','image_path','description'])
                for e in self.events:
                    p = e.get('drone_position', {})
                    w.writerow([e.get('event_id',''), e.get('event_label', e.get('event_category','')), e.get('timestamp',''),
                                p.get('x',''), p.get('y',''), p.get('z',''), e.get('confidence',''), e.get('verification_status',''),
                                e.get('source',''), e.get('image_path',''), e.get('description','')])
            messagebox.showinfo('CSV Exported', f'CSV saved to:\n{path}')
        except Exception as e:
            messagebox.showerror('CSV Error', str(e))

    def save_event_images_info(self):
        count = 0
        for e in self.events:
            p = e.get('image_path') or e.get('camera_image')
            if p and Path(p).exists():
                count += 1
        messagebox.showinfo('Event Images', f'{count} event images are already stored inside:\n{self.images_dir}\n\nThey are saved automatically for each event.')

    def load_previous_events(self):
        self._load_existing_events()
        messagebox.showinfo('Previous Events', f'Loaded {len(self.events)} events from reports directory.')

    def on_close(self):
        self.sounds.stop()
        try:
            self.node.send_drone_cmd('STOP')
        except Exception:
            pass
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    ui_queue = queue.Queue()
    node = DashboardRosNode(ui_queue)
    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    project_root = Path(__file__).resolve().parents[6]  # RESQ-DRONE root from installed/src package
    if not (project_root / 'assets').exists():
        project_root = Path.home() / 'RESQ-DRONE'
    app = ResqDashboardApp(root, node, project_root)
    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
