# Wirehawk — Field Operation (calibrated system)

Use this for the day-to-day run once the system is calibrated. No pulling, no building, no re-measuring. If the physical setup changed, go back to **`FIELD_COMMISSIONING.md`**.

## 1. Power on

- [ ] Drives + 24 V PSU on (releases the holding brakes).

## 2. Bridge (Pi)

```bash
sudo -E bash -c 'source /opt/ros/jazzy/setup.bash && source ~/wirehawk/install/setup.bash && ros2 run wirehawk_ethercat_bridge ethercat_bridge_node --ros-args -r state/motors:=real/state/motors --params-file ~/wirehawk/src/wirehawk_ethercat_bridge/config/ethercat_bridge.yaml'
```

## 3. Controller (laptop)

```bash
cd ~/wirehawk && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch wirehawk_control cdpr.launch.py world:=field backend:=real
```

## 4. Enable control (STOPPED → TENSIONED → ACTIVE)

The controller starts in **STOPPED** — it publishes nothing and the motors hold. To move, set the state (the same call the GUI buttons make):

```bash
ros2 service call /cdpr_node/set_state wirehawk_msgs/srv/SetControllerState "{state: 1}"   # TENSIONED — tensions the cables
ros2 service call /cdpr_node/set_state wirehawk_msgs/srv/SetControllerState "{state: 2}"   # ACTIVE — position control live
```

- `state: 0` = STOPPED (hold), `1` = TENSIONED (tension-only), `2` = ACTIVE (position + tension).
- **The FK must be converged first** (`/cdpr/diagnostic` index 13 = 1.0) — otherwise ACTIVE holds and nothing moves. If it won't converge, the gears/zeros are stale → `FIELD_COMMISSIONING.md` step 8.
- Back to STOPPED anytime: `"{state: 0}"`.

## 5. Drive (laptop, second terminal)

```bash
cd ~/wirehawk && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run wirehawk_control keyboard_teleop --ros-args --params-file ~/wirehawk/install/wirehawk_control/share/wirehawk_control/config/cdpr_params_field.yaml
```

- WASD, slow and gentle. Stay well inside the hull.
- Watch `/cdpr/diagnostic`: FK-convergence flag + four tensions (tension near zero = slack cable = near the edge).
- **One `/cmd_vel` source at a time** — `keyboard_teleop` and `trajectory_planner` must not run together.

## Rules

1. **`backend:=real` for the physical setup. Never `backend:=sim` with the drives powered** — the sim echo starts at home, so the controller commands the real motors to home as a full-speed slew.
2. **Ropes disconnected from the TCP** for any first-enable / direction test.
3. **No abrupt motions** — gentle ramped commands only.
4. **E-stop** = hard stop (cuts power, brakes engage). Note the known brake gap: a *drive* fault does not engage the brake until the relay is re-wired (see `FIELD_COMMISSIONING.md`).

## Deploying a code change

This guide assumes a calibrated, already-built system. To change **code** (fix or feature), deploy it the same way as a calibration change — commit + push on the laptop, then pull + rebuild on the Pi. Exact commands in `FIELD_COMMISSIONING.md` step 6. The key points: the Pi pull is `git reset --hard origin/gui-integration` (**not** `git pull`), it also does `git clean -fdx src/ethercat && make -C src/ethercat`, and it builds only `wirehawk_msgs` + `wirehawk_ethercat_bridge` (never a full `colcon build` — Gazebo isn't on the Pi).
