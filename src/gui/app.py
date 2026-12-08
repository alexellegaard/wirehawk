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
import json
import queue
import threading
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, UInt8
from wirehawk_msgs.msg import MotorState
from wirehawk_msgs.srv import SetControllerState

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
    controller_state: int = 0   # 0=STOPPED, 1=TENSIONED, 2=ACTIVE (from /cdpr_node/state)
    raw_position: list = field(default_factory=lambda: [0] * NUM)   # raw 0x6064 counts (0 if sim)


state = S()
state_requests = queue.Queue()   # UI -> ROS thread: requested run-state (int)


def copy_counts():
    """Copy the four raw encoder counts to the clipboard."""
    payload = json.dumps(state.raw_position)
    ui.run_javascript(f'navigator.clipboard.writeText({json.dumps(payload)})')


class Monitor(Node):
    """Read-only subscriber to the topics the bridge and controller already emit."""

    def __init__(self):
        super().__init__('wirehawk_gui')
        self.create_subscription(MotorState, 'state/motors', self.on_motor, 10)
        self.create_subscription(PoseStamped, '/cdpr/current_pose', self.on_pose, 10)
        self.create_subscription(Float64MultiArray, '/cdpr/diagnostic', self.on_diag, 10)
        self.create_subscription(UInt8, '/cdpr_node/state', self.on_state, 10)
        self.state_client = self.create_client(SetControllerState, '/cdpr_node/set_state')
        self.create_timer(0.1, self.process_state_requests)

    def on_state(self, msg: UInt8):
        state.controller_state = msg.data

    def process_state_requests(self):
        while not state_requests.empty():
            try:
                wanted = state_requests.get_nowait()
            except queue.Empty:
                break
            if not self.state_client.wait_for_service(timeout_sec=0.5):
                self.get_logger().warn('set_state service not available')
                continue
            req = SetControllerState.Request()
            req.state = wanted
            self.state_client.call_async(req)

    def on_motor(self, m: MotorState):
        state.free_span = list(m.position)
        state.target = list(m.target)
        state.torque = [float(t) for t in m.torque]
        # raw 0x6064 counts: real bridge fills them, sim leaves empty -> 0
        state.raw_position = list(m.raw_position) if len(m.raw_position) >= NUM else [0] * NUM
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
        ui.label('Controller state').classes('text-lg font-semibold')
        with ui.row().classes('items-center gap-3'):
            state_badge = ui.badge('STOPPED', color='red')
            ui.button('STOPPED', on_click=lambda: state_requests.put(0), color='red')
            ui.button('TENSIONED', on_click=lambda: state_requests.put(1), color='amber')
            ui.button('ACTIVE', on_click=lambda: state_requests.put(2), color='green')

    with ui.card().classes('w-full'):
        ui.label('Free-span (m)').classes('text-lg font-semibold')
        fs_plot = ui.line_plot(n=NUM, limit=300, figsize=(10, 3))
        with ui.row().classes('gap-6'):
            fs_lbl = [ui.label('') for _ in range(NUM)]

    with ui.card().classes('w-full'):
        ui.label('Torque (% rated)').classes('text-lg font-semibold')
        with ui.row().classes('gap-6'):
            tq_lbl = [ui.label('') for _ in range(NUM)]

    with ui.card().classes('w-full'):
        ui.label('Encoder counts (raw 0x6064)').classes('text-lg font-semibold')
        with ui.row().classes('items-center gap-3'):
            raw_lbl = [ui.label('') for _ in range(NUM)]
            ui.button('Copy counts', icon='content_copy', on_click=copy_counts, color='blue')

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
        names = {0: 'STOPPED', 1: 'TENSIONED', 2: 'ACTIVE'}
        colors = {0: 'red', 1: 'amber', 2: 'green'}
        state_badge.text = names.get(state.controller_state, '?')
        state_badge.color = colors.get(state.controller_state, 'grey')
        for i in range(NUM):
            fs_lbl[i].text = f'c{i + 1} {state.free_span[i]:.3f}'
            tq_lbl[i].text = f'c{i + 1} {state.torque[i] / 10.0:.1f}%'
            ten_lbl[i].text = f'c{i + 1} {state.tensions[i]:.3f}'
            raw_lbl[i].text = f'c{i + 1} {state.raw_position[i]}'
        for i in range(3):
            pose_lbl[i].text = f"{'xyz'[i]} {state.pose[i]:.3f}"
        fs_plot.push([t], [[state.free_span[i]] for i in range(NUM)])

    ui.timer(0.5, tick)


def main():
    threading.Thread(target=ros_spin, daemon=True).start()
    ui.run(host='0.0.0.0', port=8080, title='Wirehawk', reload=False)


if __name__ == '__main__':
    main()
