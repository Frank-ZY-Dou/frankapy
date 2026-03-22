"""
franka_arm_sensing.py
===================================
Franka Panda sensor data recording script:
  - Connects to robot
  - Records all available sensor signals at ~62.5 Hz
  - Saves to CSV

CSV columns (78 columns):
  timestamp,
  pos1-7, gripper_width, vel1-7, vel_d1-7,
  tau_d1-7 (commanded torque = neural actuator input),
  tau1-7 (measured torque = ground truth),
  tau_ext1-7 (external torque),
  cmd_pos1-7 (desired joint positions),
  motor_pos1-7, motor_vel1-7 (motor-side signals),
  force_x/y/z, torque_ext_x/y/z (EE force/torque)

Usage:
  python franka_arm_sensing.py
  python franka_arm_sensing.py --record_hz 100 --duration 10
  python franka_arm_sensing.py --output my_data.csv
"""

import argparse
import csv
import os
import signal
import sys
import threading
from time import sleep, time

import numpy as np

from frankapy import FrankaArm


class DataRecorder:
    """Background thread that polls robot state and stores it."""

    def __init__(self, fa, record_hz=62.5):
        self.fa = fa
        self.dt = 1.0 / record_hz
        self.data = []
        self._running = False
        self._thread = None
        self._t0 = None

    def start(self):
        self._running = True
        self._t0 = time()
        self._thread = threading.Thread(target=self._record_loop, daemon=True)
        self._thread.start()
        print(f"  Data recording started at {1.0/self.dt:.0f} Hz")

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        print(f"  Data recording stopped. {len(self.data)} samples collected.")

    def _record_loop(self):
        while self._running:
            t_start = time()
            try:
                state = self.fa._state_client.get_data()
                timestamp = time() - self._t0

                row = {"timestamp": timestamp}

                # Joint positions (measured)
                joints = state["joints"]
                for i in range(7):
                    row[f"pos{i+1}"] = joints[i]

                # Gripper width
                row["gripper_width"] = state["gripper_width"]

                # Joint velocities (measured)
                vels = state["joint_velocities"]
                for i in range(7):
                    row[f"vel{i+1}"] = vels[i]

                # Joint velocities (desired)
                vels_d = state["joint_velocities_desired"]
                for i in range(7):
                    row[f"vel_d{i+1}"] = vels_d[i]

                # Commanded torques (tau_J_d) — neural actuator INPUT (≈ current)
                tau_d = state["joint_torques_desired"]
                for i in range(7):
                    row[f"tau_d{i+1}"] = tau_d[i]

                # Measured torques (tau_J) — ground truth from torque sensor
                tau = state["joint_torques"]
                for i in range(7):
                    row[f"tau{i+1}"] = tau[i]

                # External torques (tau_ext_hat_filtered)
                tau_ext = state["joint_torques_external"]
                for i in range(7):
                    row[f"tau_ext{i+1}"] = tau_ext[i]

                # Desired joint positions (cmd_pos)
                joints_d = state["joints_desired"]
                for i in range(7):
                    row[f"cmd_pos{i+1}"] = joints_d[i]

                # Motor-side positions (before gear reduction)
                motor_pos = state["motor_positions"]
                for i in range(7):
                    row[f"motor_pos{i+1}"] = motor_pos[i]

                # Motor-side velocities (before gear reduction)
                motor_vel = state["motor_velocities"]
                for i in range(7):
                    row[f"motor_vel{i+1}"] = motor_vel[i]

                # End-effector external force/torque (6D) in base frame
                ft = state["ee_force_torque"]
                row["force_x"] = ft[0]
                row["force_y"] = ft[1]
                row["force_z"] = ft[2]
                row["torque_ext_x"] = ft[3]
                row["torque_ext_y"] = ft[4]
                row["torque_ext_z"] = ft[5]

                self.data.append(row)

            except Exception as e:
                print(f"  [Recorder] Error: {e}")

            elapsed = time() - t_start
            sleep_time = self.dt - elapsed
            if sleep_time > 0:
                sleep(sleep_time)

    def save_csv(self, path):
        if not self.data:
            print("  No data to save!")
            return

        fieldnames = list(self.data[0].keys())
        with open(path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(self.data)
        print(f"  Saved {len(self.data)} rows to {path}")


def main():
    parser = argparse.ArgumentParser(description="Franka Panda sensor data recording")
    parser.add_argument("--record_hz", type=float, default=62.5,
                        help="Recording frequency in Hz (~0.016s per sample)")
    parser.add_argument("--duration", type=float, default=None,
                        help="Recording duration in seconds (default: until Ctrl+C)")
    parser.add_argument("--output", type=str, default=None,
                        help="Output CSV path (default: franka_sensor_data.csv)")
    args = parser.parse_args()

    output_path = args.output or os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "franka_sensor_data.csv"
    )

    # ---- Initialize ----
    print("=" * 60)
    print("Franka Panda Sensor Data Recording")
    print("=" * 60)
    print(f"  Record rate:   {args.record_hz} Hz")
    print(f"  Duration:      {args.duration if args.duration else 'until Ctrl+C'}")
    print(f"  Output CSV:    {output_path}")
    print()

    fa = FrankaArm()

    # ---- Quick sensor check ----
    print("\n[1] Testing sensor data access...")
    try:
        state = fa._state_client.get_data()
        print(f"  joints:                  {np.round(state['joints'], 3)}")
        print(f"  joint_torques:           {np.round(state['joint_torques'], 2)}")
        print(f"  joint_torques_desired:   {np.round(state['joint_torques_desired'], 2)}")
        print(f"  joint_velocities:        {np.round(state['joint_velocities'], 3)}")
        print(f"  joint_velocities_desired:{np.round(state['joint_velocities_desired'], 3)}")
        print(f"  joint_torques_external:  {np.round(state['joint_torques_external'], 2)}")
        print(f"  motor_positions:         {np.round(state['motor_positions'], 3)}")
        print(f"  motor_velocities:        {np.round(state['motor_velocities'], 3)}")
        print(f"  ee_force_torque:         {np.round(state['ee_force_torque'], 3)}")
        print(f"  gripper_width:           {state['gripper_width']:.4f}")
        print("  All sensor fields accessible!")
    except Exception as e:
        print(f"  ERROR accessing sensor data: {e}")
        print("  Some fields may not be available in franka-interface.")
        print("  Check README_SENSOR.md for debugging instructions.")
        sys.exit(1)

    # ---- Start recording ----
    print(f"\n[2] Starting data recording...")
    if args.duration:
        print(f"  Will record for {args.duration} seconds.")
    else:
        print("  Press Ctrl+C to stop recording.")

    recorder = DataRecorder(fa, record_hz=args.record_hz)
    recorder.start()

    try:
        if args.duration:
            sleep(args.duration)
        else:
            # Block until Ctrl+C
            while True:
                sleep(1.0)
                n = len(recorder.data)
                if n > 0:
                    elapsed = recorder.data[-1]["timestamp"]
                    print(f"  Recording... {n} samples, {elapsed:.1f}s", end="\r")
    except KeyboardInterrupt:
        print("\n  Interrupted by user.")
    finally:
        recorder.stop()

    # ---- Save data ----
    print(f"\n[3] Saving data to CSV...")
    recorder.save_csv(output_path)

    # Print summary
    print("\n" + "=" * 60)
    print("Summary")
    print("=" * 60)
    print(f"  Samples:    {len(recorder.data)}")
    if recorder.data:
        duration = recorder.data[-1]["timestamp"]
        print(f"  Duration:   {duration:.2f} s")
        print(f"  Avg rate:   {len(recorder.data) / duration:.1f} Hz")
    print(f"  Output:     {output_path}")

    # Print column reference
    print("\nCSV Columns:")
    print("  timestamp          - seconds since recording start")
    print("  pos1-7             - measured joint positions (rad)")
    print("  gripper_width      - gripper opening (m)")
    print("  vel1-7             - measured joint velocities (rad/s)")
    print("  vel_d1-7           - desired joint velocities (rad/s)")
    print("  tau_d1-7           - commanded torques (Nm) [neural actuator INPUT]")
    print("  tau1-7             - measured torques (Nm) [ground truth]")
    print("  tau_ext1-7         - estimated external torques (Nm)")
    print("  cmd_pos1-7         - desired joint positions (rad)")
    print("  motor_pos1-7       - motor-side positions (rad, before gear)")
    print("  motor_vel1-7       - motor-side velocities (rad/s, before gear)")
    print("  force_x/y/z        - end-effector external force (N)")
    print("  torque_ext_x/y/z   - end-effector external torque (Nm)")


if __name__ == "__main__":
    main()
