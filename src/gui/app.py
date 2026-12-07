#!/usr/bin/env python3
"""Wirehawk GUI — Phase 1: read-only monitoring dashboard.

Subscribes to the topics the bridge + controller already publish and shows live
free-span, torque, FK pose, convergence flag and cable tensions. Purely
read-only: it never publishes or commands anything, so it cannot move the robot.

Run (ROS2 Jazzy + workspace sourced, GUI venv):
    source /opt/ros/jazzy/setup.bash
    source ~/wirehawk/install/setup.bash
    ~/wirehawk/.venv-gui/bin/python3 src/gui/app.py

Then open http://localhost:8080 — or http://<laptop-ip>:8080 from a phone on
the same network while you're at the mast.
"""
import threading
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
from wirehawk_msgs.msg import MotorState

from nicegui import ui

NUM = 4  # cables / masts


@dataclass
class S:
    free_span: list = field(default_factory=lambda: [0.0] * NUM)
    target: list = field(default_factory=lambda: [0.0] * NUM)
    torque: list = field(default_factory=lambda: [0.0] * NUM)
    pose: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    fk_ok: bool = False
    tensions: list = field(default_factory=lambda: [0.0] * NUM)
    err: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    n_motor: int = 0
    n_diag: int = 0


state = S()


class Monitor(Node):
    """Read-only subscriber to the topics the bridge and controller already emit."""

    def __init__(self):
        super().__init__('wirehawk_gui')
        self.create_subscription(MotorState, 'state/motors', self.on_motor, 10)
        self.create_subscription(PoseStamped, '/cdpr/current_pose', self.on_pose, 10)
        self.create_subscription(Float64MultiArray, '/cdpr/diagnostic', self.on_diag, 10)

    def on_motor(self, m: MotorState):
        state.free_span = list(m.position)
        state.target = list(m.target)
        state.torque = [float(t) for t in m.torque]
        state.n_motor += 1

    def on_pose(self, p: PoseStamped):
        state.pose = [p.pose.position.x, p.pose.position.y, p.pose.position.z]

    def on_diag(self, d: Float64MultiArray):
        v = list(d.data)
        # cdpr_node.py layout: P_est(3) target(3) L_integral(4) err(3) fk(1) tensions(4) L_m(4)
        if len(v) >= 22:
            state.err = v[10:13]
            state.fk_ok = v[13] > 0.5
            state.tensions = v[14:18]
            state.n_diag += 1


def ros_spin():
    rclpy.init()
    node = Monitor()
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


@ui.page('/')
def index():
    ui.label('Wirehawk').classes('text-2xl font-bold')

    with ui.card().classes('w-full'):
        with ui.row().classes('items-center gap-4'):
            fk_badge = ui.badge('FK: waiting', color='grey')
            cnt = ui.label('')

    with ui.card().classes('w-full'):
        ui.label('Free-span (m)').classes('text-lg font-semibold')
        fs_plot = ui.line_plot(n=NUM, limit=300, figsize=(10, 3))
        with ui.row().classes('gap-6'):
            fs_lbl = [ui.label('') for _ in range(NUM)]

    with ui.card().classes('w-full'):
        ui.label('Torque (0.1% rated)').classes('text-lg font-semibold')
        with ui.row().classes('gap-6'):
            tq_lbl = [ui.label('') for _ in range(NUM)]

    with ui.card().classes('w-full'):
        ui.label('FK pose (m)').classes('text-lg font-semibold')
        with ui.row().classes('gap-6'):
            pose_lbl = [ui.label('') for _ in range(3)]

    with ui.card().classes('w-full'):
        ui.label('Cable tension / slack (m)').classes('text-lg font-semibold')
        with ui.row().classes('gap-6'):
            ten_lbl = [ui.label('') for _ in range(NUM)]

    t0 = time.monotonic()

    def tick():
        t = time.monotonic() - t0
        fk_badge.text = 'FK: converged' if state.fk_ok else 'FK: UNCONVERGED'
        fk_badge.color = 'green' if state.fk_ok else 'red'
        cnt.text = f'motor msgs {state.n_motor} · diag msgs {state.n_diag}'
        for i in range(NUM):
            fs_lbl[i].text = f'c{i + 1} {state.free_span[i]:.3f}'
            tq_lbl[i].text = f'c{i + 1} {state.torque[i]:.0f}'
            ten_lbl[i].text = f'c{i + 1} {state.tensions[i]:.3f}'
        for i in range(3):
            pose_lbl[i].text = f"{'xyz'[i]} {state.pose[i]:.3f}"
        fs_plot.push([t], [[state.free_span[i]] for i in range(NUM)])

    ui.timer(0.5, tick)


def main():
    threading.Thread(target=ros_spin, daemon=True).start()
    ui.run(host='0.0.0.0', port=8080, title='Wirehawk', reload=False)


if __name__ == '__main__':
    main()
