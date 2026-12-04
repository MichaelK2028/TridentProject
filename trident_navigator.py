#!/usr/bin/env python3
import math
import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_msgs.msg import String
from irobot_create_msgs.action import DriveDistance, RotateAngle

import delivery_protocol as P


class TridentNavigator(Node):
    def __init__(self):
        super().__init__('trident_navigator')

        # --- COURSE DIMENSIONS (in meters) ---
        self.stem_dist = 1.0          # Start to 4-way intersection
        self.straight_branch = 1.0    # Intersection straight to RED
        self.side_out_dist = 1.0      # Intersection left/right out to side lane
        self.side_up_dist = 1.0       # Side lane forward up to YELLOW / GREEN

        # --- ROS 2 TURN ANGLES (Right-Hand Rule: + is LEFT, - is RIGHT) ---
        self.LEFT_90 = math.pi / 2.0    # +1.5708 rad (Counter-Clockwise / Left)
        self.RIGHT_90 = -math.pi / 2.0  # -1.5708 rad (Clockwise / Right)
        self.TURN_180 = math.pi         # +3.1416 rad (180 turnaround)

        # Speeds & Test Wait Times
        self.drive_speed = 0.20
        self.turn_speed = 0.45
        self.test_unload_wait_sec = 3.0
        self.test_read_wait_sec = 2.0

        # Protocol & State Tracking
        self.STATIONS = ('yellow', 'red', 'green')  # Left, Center, Right
        self.gate = P.RequestGate(heartbeat_timeout_s=3.0)
        self.lock = threading.Lock()

        self.nav_state = P.NAV_IDLE
        self.current_req = None
        self.current_station = None
        self.location = 'start'       # 'start', 'intersection', 'yellow', 'red', 'green'
        self.stationary = True
        self.busy = False
        self.failed = False
        self.detail = ''

        self.unload_status = None
        self.unload_status_time = None

        # Action Clients
        self.drive_client = ActionClient(self, DriveDistance, '/drive_distance')
        self.rotate_client = ActionClient(self, RotateAngle, '/rotate_angle')

        # Publishers & Subscribers matching delivery_protocol.py
        self.status_pub = self.create_publisher(String, P.TOPIC_NAV_STATUS, 10)
        self.req_sub = self.create_subscription(String, P.TOPIC_REQUEST, self.on_request, 10)
        self.unl_sub = self.create_subscription(String, P.TOPIC_UNLOAD_STATUS, self.on_unload_status, 10)

        self.get_logger().info('Waiting for Create 3 action servers...')
        self.drive_client.wait_for_server()
        self.rotate_client.wait_for_server()

        # Publish /nav_status heartbeat every 0.5s as required by delivery_controller.py
        self.create_timer(P.HEARTBEAT_PERIOD_S, self.publish_heartbeat)
        self.get_logger().info(
            'READY! Yellow=LEFT, Red=CENTER, Green=RIGHT. '
            'Listening for delivery_controller JSON or test words ("all", "yellow", "red", "green").'
        )

    # --- PROTOCOL HEARTBEATS & INTERLOCKS ---

    def publish_heartbeat(self):
        with self.lock:
            msg_str = P.nav_status_msg(
                state=self.nav_state,
                req=self.current_req,
                station=self.current_station,
                location=self.location,
                stationary=self.stationary,
                detail=self.detail,
                stations=self.STATIONS,
            )
        msg = String()
        msg.data = msg_str
        self.status_pub.publish(msg)

    def send_event(self, state, req=None, station=None, stationary=True, detail=''):
        msg = String()
        msg.data = P.nav_status_msg(
            state=state,
            req=req,
            station=station,
            location=self.location,
            stationary=stationary,
            detail=detail,
            stations=self.STATIONS,
        )
        self.status_pub.publish(msg)

    def on_unload_status(self, msg: String):
        data = P.decode(msg.data)
        if data is not None:
            with self.lock:
                self.unload_status = data
                self.unload_status_time = time.time()

    def check_piston_stopped(self, enforce_interlock: bool):
        if not enforce_interlock:
            return True, ''
        with self.lock:
            st, st_t = self.unload_status, self.unload_status_time
        return P.RequestGate.controller_allows_motion(st, st_t, timeout_s=3.0)

    # --- REQUEST HANDLING (JSON DELIVERY MODE + PLAIN-TEXT TEST MODE) ---

    def on_request(self, msg: String):
        raw = msg.data.strip()
        payload = P.decode(raw)

        # 1. Plain-text test commands ("all", "yellow", "red", "green")
        if payload is None:
            cmd = raw.lower()
            with self.lock:
                if self.busy:
                    self.get_logger().warn(f'Busy; ignoring test command "{cmd}".')
                    return
                if cmd in ('all', 'run all', 'test'):
                    self.busy = True
                    self.nav_state = P.NAV_TEST_MODE
                    self.stationary = False
                    threading.Thread(target=self.run_test_all_thread, daemon=True).start()
                    return
                if cmd in self.STATIONS:
                    self.busy = True
                    self.nav_state = P.NAV_TEST_MODE
                    self.stationary = False
                    threading.Thread(target=self.run_test_single_thread, args=(cmd,), daemon=True).start()
                    return
            self.get_logger().warn(f'Unknown plain command "{raw}".')
            return

        # 2. JSON protocol commands from delivery_controller.py
        req_id = payload.get('req')
        cmd = payload.get('cmd')

        if cmd == P.CMD_CANCEL:
            with self.lock:
                self.nav_state = P.NAV_CANCELLED
                self.stationary = True
                self.busy = False
                self.detail = 'Cancelled by controller'
            self.send_event(P.NAV_CANCELLED, req=req_id, detail='Cancelled')
            return

        with self.lock:
            decision, reason = self.gate.evaluate(
                request=payload,
                controller_status=self.unload_status,
                controller_status_time=self.unload_status_time,
                nav_busy=self.busy,
                nav_failed=self.failed,
                available_stations=self.STATIONS,
            )

            if decision == 'reack':
                self.send_event(P.NAV_ACK, req=req_id, station=payload.get('color'), stationary=self.stationary)
                return
            if decision == 'stale':
                return
            if decision == 'reject':
                self.get_logger().warn(f'Rejected req {req_id}: {reason}')
                self.send_event(P.NAV_REJECTED, req=req_id, detail=reason)
                return

            # Accepted!
            self.busy = True
            self.current_req = req_id
            self.current_station = payload.get('color') if cmd == P.CMD_GOTO else None
            self.nav_state = P.NAV_TRAVELING
            self.stationary = False
            self.detail = ''

        self.send_event(P.NAV_ACK, req=req_id, station=self.current_station, stationary=False)
        threading.Thread(
            target=self.run_delivery_move_thread,
            args=(cmd, req_id, payload.get('color')),
            daemon=True,
        ).start()

    # --- LOW-LEVEL DRIVE & ROTATE WITH INTERLOCK ---

    def drive(self, distance_m: float, enforce_interlock: bool = False):
        ok, why = self.check_piston_stopped(enforce_interlock)
        if not ok:
            raise RuntimeError(f'Interlock blocked drive: {why}')

        goal = DriveDistance.Goal()
        goal.distance = float(distance_m)
        goal.max_translation_speed = self.drive_speed

        done = threading.Event()
        accepted = [False]
        fut = self.drive_client.send_goal_async(goal)

        def on_resp(f):
            gh = f.result()
            if not gh.accepted:
                done.set()
                return
            accepted[0] = True
            gh.get_result_async().add_done_callback(lambda _: done.set())

        fut.add_done_callback(on_resp)
        done.wait()
        if not accepted[0]:
            raise RuntimeError('Create 3 rejected /drive_distance goal')
        time.sleep(0.25)

    def rotate(self, angle_rad: float, enforce_interlock: bool = False):
        ok, why = self.check_piston_stopped(enforce_interlock)
        if not ok:
            raise RuntimeError(f'Interlock blocked rotate: {why}')

        goal = RotateAngle.Goal()
        goal.angle = float(angle_rad)
        goal.max_rotation_speed = self.turn_speed

        done = threading.Event()
        accepted = [False]
        fut = self.rotate_client.send_goal_async(goal)

        def on_resp(f):
            gh = f.result()
            if not gh.accepted:
                done.set()
                return
            accepted[0] = True
            gh.get_result_async().add_done_callback(lambda _: done.set())

        fut.add_done_callback(on_resp)
        done.wait()
        if not accepted[0]:
            raise RuntimeError('Create 3 rejected /rotate_angle goal')
        time.sleep(0.25)

    # --- PATH GEOMETRY (YELLOW = LEFT, RED = CENTER, GREEN = RIGHT) ---

    def move_to_intersection(self, interlock: bool):
        if self.location == 'start':
            self.get_logger().info('Driving 1.0m from START to center intersection...')
            self.drive(self.stem_dist, interlock)
            self.location = 'intersection'
        elif self.location == 'red':
            self.get_logger().info('Returning 1.0m from RED to center intersection...')
            self.drive(self.straight_branch, interlock)
            self.rotate(self.TURN_180, interlock)
            self.location = 'intersection'
        elif self.location == 'yellow':
            # Facing South at Yellow -> drive 1.0m South, LEFT_90 (+90) to face East, 1.0m East, LEFT_90 (+90) to face North
