# Wirehawk GUI (Phase 1 — read-only monitor)

A NiceGUI dashboard that subscribes to the live ROS2 topics and shows free-span,
torque, FK pose, the FK convergence flag, and cable tensions. It is strictly
read-only — it publishes nothing and cannot move the robot.

## Setup (once)

```bash
/usr/bin/python3 -m venv --system-site-packages ~/wirehawk/.venv-gui
~/wirehawk/.venv-gui/bin/pip install nicegui
```

## Run

```bash
source /opt/ros/jazzy/setup.bash
source ~/wirehawk/install/setup.bash
~/wirehawk/.venv-gui/bin/python3 src/gui/app.py
```

Open http://localhost:8080 (or `http://<laptop-ip>:8080` from a phone on the
same network).

## Test without the robot

In a second terminal (same env), run the mock publisher, then the app:

```bash
~/wirehawk/.venv-gui/bin/python3 src/gui/mock_publisher.py
```

## Topics consumed

| Topic | Type | Source |
|---|---|---|
| `state/motors` | `wirehawk_msgs/MotorState` | bridge (Pi) |
| `/cdpr/current_pose` | `geometry_msgs/PoseStamped` | cdpr_node (laptop) |
| `/cdpr/diagnostic` | `std_msgs/Float64MultiArray` | cdpr_node (laptop) |
