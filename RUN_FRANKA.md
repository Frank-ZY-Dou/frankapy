# Running Franka Arms — Configuration Guide

Covers single-arm, dual-arm, and common utility scripts for the lab setup.

---

## Hardware Reference

| Arm   | Hostname          | Robot IP    | Desk URL                  |
|-------|-------------------|-------------|---------------------------|
| Left  | gelsight-panda    | 172.16.0.2  | https://172.16.0.2/desk/  |
| Right | gelsight-panda-1  | 172.16.0.3  | https://172.16.0.3/desk/  |

Robot numbers: Left = 1 (default), Right = 2.

Gripper flag (`-g`): `0` = custom/no gripper (e.g. GelSight, XHand), `1` = standard Franka gripper.

---

## Step 1 — Unlock and enable FCI

Go to the Desk web interface for each arm you intend to use, unlock the robot, and confirm FCI is active.

---

## Step 2 — Start the control PC bridge

### Single arm

**Left arm:**

```bash
cd ~/frankapy

# Left arm, custom gripper (e.g. XHand / GelSight)
./bash_scripts/start_control_pc.sh -u gelsight -i gelsight-panda -d src/franka-interface -g 0

# Left arm, standard Franka gripper
./bash_scripts/start_control_pc.sh -u gelsight -i gelsight-panda -d src/franka-interface -g 1
```

**Right arm:**

```bash
cd ~/frankapy

# Right arm, custom gripper
./bash_scripts/start_control_pc.sh -u gelsight -i gelsight-panda-1 -r 2 -d src/franka-interface -g 0

# Right arm, standard Franka gripper
./bash_scripts/start_control_pc.sh -u gelsight -i gelsight-panda-1 -r 2 -d src/franka-interface -g 1
```

### Dual arm

```bash
cd ~/frankapy

# Both arms, custom grippers (default)
./bash_scripts/start_bimanual_control_pc.sh

# Left arm with standard gripper, right arm with custom gripper
./bash_scripts/start_bimanual_control_pc.sh --left-gripper 0 --right-gripper 1
```

`start_bimanual_control_pc.sh` flags:

| Flag | Values | Default | Description |
|------|--------|---------|-------------|
| `-l`, `--left-gripper`  | `0` / `1` | `0` | Gripper type for left arm  |
| `-r`, `--right-gripper` | `0` / `1` | `0` | Gripper type for right arm |

Keep this terminal open — it maintains the real-time communication link.

<details>
<summary>If you hit connection errors — re-source ROS and frankapy</summary>

```bash
source /opt/ros/noetic/setup.bash
source ~/frankapy/catkin_ws/devel/setup.bash --extend
```

</details>

`start_control_pc.sh` full flag reference:

| Flag | Default | Description |
|------|---------|-------------|
| `-i` | — | Hostname / IP of the control PC |
| `-u` | `iam-lab` | Username on the control PC |
| `-p` | — | Password (omit if using SSH keys) |
| `-d` | `Documents/franka-interface` | Path to franka-interface on the control PC |
| `-r` | `1` | Robot number |
| `-g` | `1` | Gripper: `0` = custom/none, `1` = standard Franka gripper |
| `-s` | `1` | Start franka-interface: `0` = skip, `1` = start |
| `-l` | `0` | Log at 1 kHz on franka-interface |
| `-e` | `0` | Stop franka-interface on error |

---

## Step 3 — Reset / home the arm

```bash
conda activate panda
cd ~/frankapy

# Reset left arm joints (no gripper)
python scripts/reset_arm.py

# Reset right arm joints
python scripts/reset_arm.py -n 2

# Reset with Franka gripper, open gripper after reset
python scripts/reset_arm.py -g -n 2

# Reset with Franka gripper, close gripper after reset
python scripts/reset_arm.py -g -c

# Reset using pose controller instead of joint controller
python scripts/reset_arm.py -u
```

`reset_arm.py` flags:

| Flag | Description |
|------|-------------|
| `-n`, `--robot_num` | Robot number (default: `1`) |
| `-g`, `--with_gripper` | Enable gripper commands |
| `-c`, `--close_gripper` | Close gripper after reset (requires `-g`); default is open |
| `-u`, `--use_pose` | Reset via Cartesian pose instead of joint angles |

---

## Step 4 — Guide mode (gravity compensation)

Use guide mode to manually move the arm while it holds its position under gravity compensation. Useful for kinesthetic teaching or positioning.

```bash
# Basic guide mode, left arm, 100 s
python scripts/run_guide_mode.py

# Right arm, 60 s, open gripper first
python scripts/run_guide_mode.py -n 2 -t 60 -o -g

# Guide mode in end-effector frame (selective impedance — stiff in X only)
python scripts/run_guide_mode_ee_frame.py -n 2 -t 60
```

`run_guide_mode.py` / `run_guide_mode_ee_frame.py` flags:

| Flag | Default | Description |
|------|---------|-------------|
| `-n`, `--robot_num` | `1` | Robot number |
| `-t`, `--time` | `100` | Duration in seconds |
| `-o`, `--open_gripper` | off | Open gripper before entering guide mode |
| `-g`, `--with_gripper` | off | Enable gripper on connect |

---

## Troubleshooting

**`FrankaArmCommException: FrankaInterface status not ready`**
→ The control PC bridge (Step 2) is not running, or ROS is not sourced.

**`FCI error after idle`**
→ Re-enable FCI in the Desk web interface and restart Step 2.

**`Arm does not move / times out`**
→ Verify the correct robot number (`-n`) matches the arm you unlocked.

**`Gripper commands have no effect`**
→ Pass `-g` / `--with_gripper` when connecting, and ensure the control PC was started with `-g 1`.
