# Franka Panda Sensor Data Reference

## Modified Files

### 1. `frankapy/franka_arm_state_client.py`
Added new fields to `get_data()` from libfranka's `franka::RobotState`:

| Key | libfranka Field | Type | Description |
|-----|----------------|------|-------------|
| `joint_torques_desired` | `tau_J_d` | ndarray(7) | Commanded joint torques (Nm) |
| `joint_torques_external` | `tau_ext_hat_filtered` | ndarray(7) | Estimated external torques (Nm) |
| `joint_velocities_desired` | `dq_d` | ndarray(7) | Desired joint velocities (rad/s) |
| `motor_positions` | `theta` | ndarray(7) | Motor-side positions before gear reduction (rad) |
| `motor_velocities` | `dtheta` | ndarray(7) | Motor-side velocities before gear reduction (rad/s) |

### 2. `franka_arm_sensing.py`
Sensor-data-only recording script (no control tasks). Records all available signals to CSV (78 columns) at ~62.5 Hz.

---

## All Available Signals via `get_data()`

### Joint-Level Signals (7 joints each)

| Key | libfranka | Description |
|-----|-----------|-------------|
| `joints` | `q` | Measured joint positions (rad) |
| `joints_desired` | `q_d` | Desired joint positions (rad) |
| `joint_velocities` | `dq` | Measured joint velocities (rad/s) |
| `joint_velocities_desired` | `dq_d` | Desired joint velocities (rad/s) |
| `joint_torques` | `tau_J` | Measured joint torques from torque sensors (Nm) |
| `joint_torques_desired` | `tau_J_d` | Commanded joint torques from controller (Nm) |
| `joint_torques_external` | `tau_ext_hat_filtered` | Estimated external torques (Nm) |
| `joint_torques_derivative` | `dtau_J` | Torque derivative (Nm/s) |

### Motor-Side Signals (7 motors each)

| Key | libfranka | Description |
|-----|-----------|-------------|
| `motor_positions` | `theta` | Motor-side positions before gear reduction (rad) |
| `motor_velocities` | `dtheta` | Motor-side velocities before gear reduction (rad/s) |

### End-Effector

| Key | libfranka | Description |
|-----|-----------|-------------|
| `pose` | `O_T_EE` | EE pose as RigidTransform (4x4 → translation + rotation) |
| `ee_force_torque` | `O_F_ext_hat_K` | Estimated external force (3) + torque (3) at EE in base frame |

### Gripper

| Key | Description |
|-----|-------------|
| `gripper_width` | Gripper opening width (m) |
| `gripper_is_grasped` | Whether gripper is grasping (bool) |

---

## CSV Column Reference (franka_arm_sensing.py)

78 columns total:

```
timestamp              - seconds since recording start
pos1-7                 - measured joint positions (rad)
gripper_width          - gripper opening (m)
vel1-7                 - measured joint velocities (rad/s)
vel_d1-7               - desired joint velocities (rad/s)
tau_d1-7               - commanded torques (Nm) [neural actuator INPUT]
tau1-7                 - measured torques (Nm) [ground truth for evaluation]
tau_ext1-7             - estimated external torques (Nm)
cmd_pos1-7             - desired joint positions (rad)
motor_pos1-7           - motor-side positions (rad, before gear reduction)
motor_vel1-7           - motor-side velocities (rad/s, before gear reduction)
force_x, force_y, force_z          - EE external force (N)
torque_ext_x, torque_ext_y, torque_ext_z  - EE external torque (Nm)
```

---

## Torque Signals Explained

```
tau_J = tau_J_d + tau_ext + friction/error
```

- **`tau_J_d`** (commanded): What the controller tells the motors to produce. Includes gravity compensation, Coriolis compensation, and tracking control. Equivalent to "motor current command" on Dynamixel.
- **`tau_J`** (measured): What the joint torque sensors actually measure. Ground truth for neural actuator evaluation.
- **`tau_ext_hat_filtered`** (external): Estimated torques from external contact (collision, human push, object interaction). Computed internally as `tau_J - tau_J_d - friction_model`.

---

## Neural Actuator Mapping (Franka vs OpenManipulator)

| Role | OpenManipulator | Franka |
|------|----------------|--------|
| **"Motor command"** (input) | `current1-5` (mA) | `tau_d1-7` (Nm) |
| **Position** (input) | `pos1-5` | `pos1-7` |
| **Velocity** (input) | `vel1-5` | `vel1-7` |
| **Auxiliary input** | `temp`, `pwm`, `volts` | `motor_pos`, `motor_vel`, `vel_d` |
| **Ground truth** (eval) | position tracking only | `tau1-7` (measured torque) + position |
| **External force** | `force_x/y/z` | `force_x/y/z` + `tau_ext1-7` |

### Diffsim Training Flow

```
Input: (tau_d, pos, vel, history)
         |
   Neural Actuator
         |
   Predicted torque
         |
   MJX simulation (mj_step)
         |
   Predicted position
         |
   Loss = |predicted_pos - real_pos|
```

### Evaluation (Franka advantage)

```
Neural actuator predicted torque  vs  tau_J (measured torque)
```

This direct torque comparison is only possible on Franka (has torque sensors), not on OpenManipulator (no torque sensors).

---

## Important Notes

- **`tau_J_d`, `dq_d`, `theta`, `dtheta`** require verification on real robot. If `franka-interface` C++ doesn't publish these fields in the ROS message, `AttributeError` will occur. Test with:
  ```python
  from frankapy import FrankaArm
  fa = FrankaArm()
  ros_data = fa._state_client._get_current_robot_state().robot_state
  print(dir(ros_data))       # list all available fields
  print(ros_data.tau_J_d)    # test specific field
  ```
- **No current/PWM/voltage** available from Franka's libfranka API. Use `tau_J_d` as the equivalent of motor current command (`tau = Kt * I`, but `Kt` and gear ratios are proprietary).
- **Motor-side vs joint-side**: `theta`/`dtheta` are before gear reduction, `q`/`dq` are after. The difference reveals gear elasticity and backlash.
