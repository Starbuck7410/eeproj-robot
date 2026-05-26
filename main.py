"""
control_v6.py — XGO-Mini relative coordinate task with Local Odometry Interpolation.
"""

import time
import math
import requests
import numpy as np
from xgolib import XGO
from grasp import GraspController

# --- CONFIGURATION ---
GARBAGE_API = "http://10.182.211.26:4999//api/garbage"
BASKET_API  = "http://10.182.211.26:4999//api/basket"

POLL_INTERVAL = 0.2       # API polling interval (seconds)
LOOP_DT = 0.01            # Main loop sleep time (seconds)

FORWARD_SPEED = 15        # XGO forward speed command
FORWARD_SPEED_MS = 0.16   # Estimated physical speed of the dog (meters per second)
MAX_TURN_CMD = 30         # Maximum turn command
KP_TURN = 0.7             # Proportional control tuning for steering
STOP_AND_SPIN_DEG = 20.0  # Stop walking and spin if error exceeds this

TARGET_THRESHOLD = 0.25   # Stop 0.15 meters away from the garbage
DISPOSAL_THRESHOLD = 0.35 # Stop 0.20 meters away from the basket

# --- POSITION TRACKER ---
class PositionTracker:
    """Fetches relative coordinates from APIs and updates them locally between syncs."""
    def __init__(self):
        self.target_x, self.target_y = None, None
        self.dispose_x, self.dispose_y = None, None
        self.last_poll_time = 0.0

    def _fetch_endpoint(self, url: str):
        try:
            resp = requests.get(url, timeout=0.2).json()
            if resp.get('valid', False):
                return float(resp['x']), float(resp['y'])
        except requests.exceptions.RequestException:
            pass
        return None, None

    def update(self):
        """Checks the server every POLL_INTERVAL seconds to ground-truth coordinates."""
        current_time = time.time()
        if current_time - self.last_poll_time >= POLL_INTERVAL:
            self.target_x, self.target_y = self._fetch_endpoint(GARBAGE_API)
            self.dispose_x, self.dispose_y = self._fetch_endpoint(BASKET_API)
            self.last_poll_time = current_time

    def apply_local_odometry(self, move_x_cmd: int, turn_cmd: int):
        """
        Runs every LOOP_DT seconds. Updates relative positions based on the dog's actions
        so it doesn't overshoot while waiting for the POLL_INTERVAL seconds server lag.
        """
        # 1. Update X-axis if walking forward
        if move_x_cmd > 0:
            step_m = FORWARD_SPEED_MS * LOOP_DT
            if self.target_x is not None:  self.target_x -= step_m
            if self.dispose_x is not None: self.dispose_x -= step_m

        # 2. Update Rotation if spinning in place (approx. 35 degrees/sec at max turn)
        if turn_cmd != 0:
            # Turning left means relative objects rotate clockwise around the dog (-angle)
            turn_ratio = turn_cmd / MAX_TURN_CMD
            angle_rad = math.radians(turn_ratio * 35.0 * LOOP_DT)
            cos_a = math.cos(-angle_rad)
            sin_a = math.sin(-angle_rad)

            if self.target_x is not None and self.target_y is not None:
                x, y = self.target_x, self.target_y
                self.target_x = x * cos_a - y * sin_a
                self.target_y = x * sin_a + y * cos_a

            if self.dispose_x is not None and self.dispose_y is not None:
                x, y = self.dispose_x, self.dispose_y
                self.dispose_x = x * cos_a - y * sin_a
                self.dispose_y = x * sin_a + y * cos_a


# --- MAIN CONTROLLER ---
class Controller:
    def __init__(self):
        self.dog = XGO(port='/dev/ttyAMA0', version='mini')
        self.grasp = GraspController(self.dog)
        self.tracker = PositionTracker()
        self.state = 'IDLE'
        
        # Track active commands to pass to the local odometry engine
        self.current_move_x = 0
        self.current_turn = 0

    def _stop(self):
        self.current_move_x = 0
        self.current_turn = 0
        self.dog.move_x(0)
        self.dog.turn(0)

    def _steer_to(self, rel_x: float, rel_y: float, threshold: float) -> bool:
        """Calculates distance reduced by threshold; drives using real-time local tracking."""
        true_distance = math.hypot(rel_x, rel_y)

        # REDUCE TRAVEL DISTANCE: Target distance is the true distance minus our safety threshold
        remaining_travel = true_distance - threshold

        # If local odometry or server data shows we've eaten up the travel distance, STOP.
        if remaining_travel <= 0:
            self._stop()
            return True

        # Keep pointing at the object
        heading_error = math.degrees(math.atan2(rel_y, rel_x))
        turn_cmd = int(np.clip(heading_error * KP_TURN, -MAX_TURN_CMD, MAX_TURN_CMD))

        if abs(heading_error) > STOP_AND_SPIN_DEG:
            self.current_move_x = 0
            self.current_turn = turn_cmd
            self.dog.move_x(0)
            self.dog.turn(turn_cmd)
        else:
            self.current_move_x = FORWARD_SPEED
            self.current_turn = turn_cmd
            self.dog.move_x(FORWARD_SPEED)
            self.dog.turn(turn_cmd)

        return False

    def run(self):
        print("[System] Initializing hardware...")
        self.dog.action(2)
        time.sleep(1.0)
        self.dog.imu(1) 
        time.sleep(1.0)
        print("[System] Ready. Waiting for tasks...")

        try:
            while True:
                # 1. Fetch from server if 0.5s has elapsed (snaps local data back to ground-truth reality)
                self.tracker.update()

                # 2. Update relative positions locally every 0.05s based on active commands
                if self.state in ['NAVIGATE_TARGET', 'NAVIGATE_DISPOSAL']:
                    self.tracker.apply_local_odometry(self.current_move_x, self.current_turn)

                # 3. State Machine
                if self.state == 'IDLE':
                    if self.tracker.target_x is not None:
                        print(f"[FSM] Garbage detected. Distance: {math.hypot(self.tracker.target_x, self.tracker.target_y):.2f}m")
                        self.state = 'NAVIGATE_TARGET'
                    else:
                        self._stop()

                elif self.state == 'NAVIGATE_TARGET':
                    if self.tracker.target_x is None:
                        print("[FSM] Target lost. Back to IDLE...")
                        self.state = 'IDLE'
                        continue
                        
                    arrived = self._steer_to(self.tracker.target_x, self.tracker.target_y, TARGET_THRESHOLD)
                    if arrived:
                        print("[FSM] Threshold reached. Stopping for grasp.")
                        self.state = 'GRASP'

                elif self.state == 'GRASP':
                    success = self.grasp.execute(tz=0.0) 
                    if success:
                        print("[FSM] Grasp succeeded! Moving to basket...")
                        self.state = 'NAVIGATE_DISPOSAL'
                    else:
                        print("[FSM] Grasp failed. Returning to IDLE...")
                        self.state = 'IDLE'

                elif self.state == 'NAVIGATE_DISPOSAL':
                    if self.tracker.dispose_x is None:
                        print("[Warning] Basket target lost. Waiting...")
                        self._stop()
                        continue
                        
                    arrived = self._steer_to(self.tracker.dispose_x, self.tracker.dispose_y, DISPOSAL_THRESHOLD)
                    if arrived:
                        print("[FSM] Basket threshold reached. Dropping...")
                        self.state = 'DISPOSE'

                elif self.state == 'DISPOSE':
                    time.sleep(0.5)
                    self.dog.claw(255)
                    time.sleep(1.0)
                    self.dog.arm(128, 128)
                    time.sleep(1.0)
                    print("[FSM] Done. Waiting for next piece of garbage...")
                    self.state = 'IDLE'

                time.sleep(LOOP_DT)

        except KeyboardInterrupt:
            print("\n[System] Shutting down...")
        finally:
            self._stop()
            self.dog.imu(0)

if __name__ == '__main__':
    ctrl = Controller()
    ctrl.run()
