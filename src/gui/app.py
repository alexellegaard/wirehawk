#!/usr/bin/env python3
"""Wirehawk GUI — command-side dashboard.

Commands (left column) + live readouts (right column). Commands:
  - run-state + retighten
  - relief toggle (soft over-tension wind-out on/off)
  - waypoint (goal_pose -> trajectory_planner -> /cmd_vel)
  - cartesian velocity (WASD + hold buttons -> /cmd_vel)
  - z-lock (2D FK with z fixed)
  - individual motor jog (explicit JOG/POSITION bridge mode + hold-to-jog /bridge/jog_vel)

Run (ROS2 Jazzy + workspace sourced, GUI venv):
    source /opt/ros/jazzy/setup.bash
    source ~/wirehawk/install/setup.bash
    ~/wirehawk/.venv-gui/bin/python3 src/gui/app.py

Then open http://localhost:8080 — or http://<laptop-ip>:8080 from a phone.
"""
import json
import queue
import sys
import threading
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float64MultiArray, UInt8, String
from wirehawk_msgs.msg import MotorState
from wirehawk_msgs.srv import SetControllerState, Retighten, JogVel, SetBridgeMode, SetZLock, SetRelief

from nicegui import ui

NUM = 4  # cables / masts

# WASD (+ Q/E for z) -> task-space velocity direction, field frame
# (+x = right, +y = up, +z = lift).
KEY_VEL = {
    'w': (0, 1, 0),
    's': (0, -1, 0),
    'a': (-1, 0, 0),
    'd': (1, 0, 0),
    'q': (0, 0, 1),
    'e': (0, 0, -1),
}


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
    controller_state: int = 0
    raw_position: list = field(default_factory=lambda: [0] * NUM)
    state_feedback: str = ''
    # command side
    cmd_mode: str = 'velocity'              # 'velocity' | 'waypoint'
    desired_vel: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    vel_mag: float = 0.1                    # m/s per held direction
    retighten_feedback: str = ''
    jog_feedback: str = ''
    zlock_feedback: str = ''
    relief_feedback: str = ''
    bridge_mode: int = 0                    # 0 = POSITION, 1 = JOG
    bridge_mode_feedback: str = ''


state = S()
held = set()                          # currently held velocity keys (W/A/S/D/Q/E)

state_requests = queue.Queue()         # UI -> ROS: run-state (int)
retighten_requests = queue.Queue()     # UI -> ROS: trigger retighten
jog_vel_requests = queue.Queue()      # UI -> ROS: (motor, velocity_mps)
zlock_requests = queue.Queue()         # UI -> ROS: (enable, z, use_current)
relief_requests = queue.Queue()        # UI -> ROS: enable (bool)
bridge_mode_requests = queue.Queue()   # UI -> ROS: mode (0=POSITION, 1=JOG)
goal_requests = queue.Queue()          # UI -> ROS: (x, y, z) waypoint, or None = cancel


def copy_counts():
    payload = json.dumps(state.raw_position)
    ui.run_javascript(f'navigator.clipboard.writeText({json.dumps(payload)})')


def recompute_vel():
    v = [0.0, 0.0, 0.0]
    for k in held:
        dv = KEY_VEL[k]
        v = [v[i] + dv[i] for i in range(3)]
    state.desired_vel = [c * state.vel_mag for c in v]


def press(k):
    if state.cmd_mode != 'velocity':
        return
    held.add(k)
    recompute_vel()


def release(k):
    if state.cmd_mode != 'velocity':
        return
    held.discard(k)
    recompute_vel()


def stop_all():
    held.clear()
    recompute_vel()


def handle_key(e):
    k = e.key.name.lower()
    if k not in KEY_VEL:
        return
    if e.action.repeat:
        return
    if e.action.keydown:
        press(k)
    elif e.action.keyup:
        release(k)


class Monitor(Node):
    """Subscribes to bridge/controller topics and exposes command services/pubs."""

    def __init__(self, backend='real'):
        super().__init__('wirehawk_gui')
        # The bridges remap state/motors to /real/state/motors (EtherCAT) or
        # /sim/state/motors (Gazebo echo) — mirror cdpr.launch.py's backend arg,
        # since a standalone GUI run can't inherit the launch-file remap.
        motor_topic = '/sim/state/motors' if backend == 'sim' else '/real/state/motors'
        # read-only subscriptions
        self.create_subscription(MotorState, motor_topic, self.on_motor, 10)
        self.create_subscription(PoseStamped, '/cdpr/current_pose', self.on_pose, 10)
        self.create_subscription(Float64MultiArray, '/cdpr/diagnostic', self.on_diag, 10)
        self.create_subscription(UInt8, '/cdpr_node/state', self.on_state, 10)
        self.create_subscription(String, '/cdpr_node/retighten_status', self.on_retighten_status, 10)
        # service clients
        self.state_client = self.create_client(SetControllerState, '/cdpr_node/set_state')
        self.retighten_client = self.create_client(Retighten, '/cdpr_node/retighten')
        self.jog_vel_client = self.create_client(JogVel, '/bridge/jog_vel')
        self.zlock_client = self.create_client(SetZLock, '/cdpr_node/set_z_lock')
        self.relief_client = self.create_client(SetRelief, '/cdpr_node/set_relief')
        self.bridge_mode_client = self.create_client(SetBridgeMode, '/bridge/set_mode')
        # command publishers
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # timers
        self.create_timer(0.1, self.process_state_requests)
        self.create_timer(0.1, self.process_retighten_requests)
        self.create_timer(0.1, self.process_jog_vel_requests)
        self.create_timer(0.1, self.process_zlock_requests)
        self.create_timer(0.1, self.process_relief_requests)
        self.create_timer(0.1, self.process_bridge_mode_requests)
        self.create_timer(0.1, self.process_goal_requests)
        self.create_timer(0.05, self.publish_velocity)

    def on_state(self, msg):
        state.controller_state = msg.data

    def on_retighten_status(self, msg):
        state.retighten_feedback = msg.data

    def on_motor(self, m):
        state.free_span = list(m.position)
        state.target = list(m.target)
        state.torque = [float(t) for t in m.torque]
        state.raw_position = list(m.raw_position) if len(m.raw_position) >= NUM else [0] * NUM
        state.n_motor += 1

    def on_pose(self, p):
        state.pose = [p.pose.position.x, p.pose.position.y, p.pose.position.z]

    def on_diag(self, d):
        v = list(d.data)
        if len(v) >= 22:
            state.err = v[10:13]
            state.fk_ok = v[13] > 0.5
            state.tensions = v[14:18]
            state.n_diag += 1

    # --- request processors (ROS thread only; the UI just queues) ---

    def process_state_requests(self):
        while not state_requests.empty():
            wanted = state_requests.get_nowait()
            if not self.state_client.wait_for_service(timeout_sec=0.5):
                state.state_feedback = 'set_state service not available'
                continue
            req = SetControllerState.Request()
            req.state = wanted
            fut = self.state_client.call_async(req)
            fut.add_done_callback(self._on_state_done)

    def _on_state_done(self, fut):
        try:
            res = fut.result()
            names = {0: 'STOPPED', 1: 'TENSIONED', 2: 'ACTIVE'}
            state.state_feedback = f'state -> {names.get(res.result_state, "?")}'
        except Exception as e:
            state.state_feedback = f'set_state call failed: {e}'

    def process_retighten_requests(self):
        while not retighten_requests.empty():
            retighten_requests.get_nowait()
            if not self.retighten_client.wait_for_service(timeout_sec=0.5):
                state.retighten_feedback = 'retighten service not available'
                continue
            fut = self.retighten_client.call_async(Retighten.Request())
            fut.add_done_callback(self._on_retighten_done)

    def _on_retighten_done(self, fut):
        try:
            state.retighten_feedback = fut.result().message
        except Exception as e:
            state.retighten_feedback = f'retighten call failed: {e}'

    def process_jog_vel_requests(self):
        while not jog_vel_requests.empty():
            motor, vel = jog_vel_requests.get_nowait()
            if state.bridge_mode != 1:
                state.jog_feedback = 'refused: switch to JOG mode first'
                continue
            if not self.jog_vel_client.wait_for_service(timeout_sec=0.5):
                state.jog_feedback = (
                    f'motor {motor}: jog service not available (bridge not updated yet)')
                continue
            req = JogVel.Request()
            req.motor = motor
            req.velocity_mps = vel
            fut = self.jog_vel_client.call_async(req)
            self.get_logger().info(f'sending jog_vel: motor {motor} {vel:.4f} m/s')
            fut.add_done_callback(self._on_jog_vel_done)

    def _on_jog_vel_done(self, fut):
        try:
            state.jog_feedback = fut.result().message
            self.get_logger().info(f'jog_vel -> {state.jog_feedback}')
        except Exception as e:
            state.jog_feedback = f'jog call failed: {e}'
            self.get_logger().error(f'jog failed: {e}')

    def process_zlock_requests(self):
        while not zlock_requests.empty():
            enable, z, use_current = zlock_requests.get_nowait()
            if not self.zlock_client.wait_for_service(timeout_sec=0.5):
                state.zlock_feedback = 'z-lock service not available'
                continue
            req = SetZLock.Request()
            req.enable = enable
            req.z = float(z) if z is not None else 0.0
            req.use_current = use_current
            fut = self.zlock_client.call_async(req)
            fut.add_done_callback(self._on_zlock_done)

    def _on_zlock_done(self, fut):
        try:
            state.zlock_feedback = fut.result().message
        except Exception as e:
            state.zlock_feedback = f'z-lock call failed: {e}'

    def process_relief_requests(self):
        while not relief_requests.empty():
            enable = relief_requests.get_nowait()
            if not self.relief_client.wait_for_service(timeout_sec=0.5):
                state.relief_feedback = 'relief service not available'
                continue
            req = SetRelief.Request()
            req.enable = enable
            fut = self.relief_client.call_async(req)
            fut.add_done_callback(self._on_relief_done)

    def _on_relief_done(self, fut):
        try:
            state.relief_feedback = fut.result().message
        except Exception as e:
            state.relief_feedback = f'relief call failed: {e}'

    def process_bridge_mode_requests(self):
        while not bridge_mode_requests.empty():
            mode = bridge_mode_requests.get_nowait()
            if not self.bridge_mode_client.wait_for_service(timeout_sec=0.5):
                state.bridge_mode_feedback = 'bridge set_mode service not available'
                continue
            req = SetBridgeMode.Request()
            req.mode = mode
            self.get_logger().info(f'sending set_mode({mode})')
            fut = self.bridge_mode_client.call_async(req)
            fut.add_done_callback(lambda f, m=mode: self._on_bridge_mode_done(m, f))

    def _on_bridge_mode_done(self, mode, fut):
        try:
            state.bridge_mode_feedback = fut.result().message
            state.bridge_mode = mode
            self.get_logger().info(f'set_mode({mode}) -> {state.bridge_mode_feedback}')
        except Exception as e:
            state.bridge_mode_feedback = f'bridge set_mode call failed: {e}'
            self.get_logger().error(f'set_mode({mode}) failed: {e}')

    def process_goal_requests(self):
        while not goal_requests.empty():
            goal = goal_requests.get_nowait()
            msg = PoseStamped()
            msg.header.frame_id = 'world'
            if goal is None:  # cancel = hold current pose (stops the planner)
                msg.pose.position.x = float(state.pose[0])
                msg.pose.position.y = float(state.pose[1])
                msg.pose.position.z = float(state.pose[2])
            else:
                msg.pose.position.x = float(goal[0])
                msg.pose.position.y = float(goal[1])
                msg.pose.position.z = float(goal[2])
            self.goal_pub.publish(msg)

    def publish_velocity(self):
        # Velocity mode owns /cmd_vel; waypoint mode leaves it to the planner.
        if state.cmd_mode != 'velocity':
            return
        msg = Twist()
        msg.linear.x = float(state.desired_vel[0])
        msg.linear.y = float(state.desired_vel[1])
        msg.linear.z = float(state.desired_vel[2])
        self.vel_pub.publish(msg)


stop_event = threading.Event()


def ros_spin():
    rclpy.init()
    # Field GUI reads the real EtherCAT bridge by default; run with `backend:=sim`
    # to read the sim echo instead (same arg as cdpr.launch.py).
    backend = 'real'
    for a in sys.argv[1:]:
        if a.startswith('backend:='):
            backend = a.split(':=', 1)[1]
    node = Monitor(backend)
    ex = rclpy.executors.MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        while not stop_event.is_set():
            ex.spin_once(timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def vel_button(label, key):
    b = ui.button(label, color='grey')
    b.on('mousedown', lambda: press(key))
    b.on('mouseup', lambda: release(key))
    b.on('mouseleave', lambda: release(key))
    b.on('touchstart', lambda: press(key))
    b.on('touchend', lambda: release(key))
    return b


def stat_row(headers):
    """A row of fixed-width stat readouts (aligned across cards) plus a Plot toggle button."""
    lbls = []
    with ui.row(wrap=False).classes('items-center gap-6'):
        for h in headers:
            with ui.column().classes('items-start gap-0 w-24'):
                ui.label(h).classes('text-xs font-semibold text-grey-7')
                lbls.append(ui.label('—').classes('font-mono text-sm'))
        btn = ui.button('Plot', icon='expand_more').props('flat dense')
    return lbls, btn


def wire_plot(btn, n_lines):
    """Create a hidden line_plot and wire the button to toggle it."""
    plot = ui.line_plot(n=n_lines, limit=300, figsize=(7, 2.5))
    plot.set_visibility(False)

    def toggle():
        show = not plot.visible
        plot.set_visibility(show)
        btn.props(f'icon={"expand_less" if show else "expand_more"}')

    btn.on('click', toggle)
    return plot


@ui.page('/')
def index():
    ui.label('Wirehawk').classes('text-2xl font-bold')

    with ui.row().classes('w-full items-start gap-4'):
        # ================= LEFT column: commands =================
        with ui.column().classes('flex-1 min-w-0 gap-4'):
            # Bridge mode toggle (always visible, top of the column)
            with ui.card().classes('w-full'):
                ui.label('Bridge mode').classes('text-lg font-semibold')
                with ui.row(wrap=False).classes('items-center gap-2'):
                    bridge_mode_badge = ui.badge('POSITION', color='grey')
                    ui.button('JOG mode', on_click=lambda: bridge_mode_requests.put(1), color='amber')
                    ui.button('POSITION mode', on_click=lambda: bridge_mode_requests.put(0), color='grey')
                mode_fb = ui.label('')

            # POSITION-mode commands (hidden in JOG mode)
            position_section = ui.column().classes('w-full gap-4')
            with position_section:
                with ui.card().classes('w-full'):
                    ui.label('Controller state').classes('text-lg font-semibold')
                    with ui.row(wrap=False).classes('items-center gap-2'):
                        state_badge = ui.badge('STOPPED', color='red')
                        ui.button('STOPPED', on_click=lambda: state_requests.put(0), color='red')
                        ui.button('TENSIONED', on_click=lambda: state_requests.put(1), color='amber')
                        ui.button('ACTIVE', on_click=lambda: state_requests.put(2), color='green')
                        retighten_btn = ui.button('Retighten', on_click=lambda: retighten_requests.put(True), color='purple')
                    ret_fb = ui.label('')
                    state_fb = ui.label('')

                with ui.card().classes('w-full'):
                    ui.label('Z-lock (2D FK)').classes('text-lg font-semibold')
                    with ui.row(wrap=False).classes('items-center gap-2'):
                        zlock_badge = ui.badge('3D FK', color='grey')
                        ui.button('Lock current', on_click=lambda: zlock_requests.put((True, None, True)), color='blue')
                        zlock_z = ui.number(value=1.2, format='%.2f').classes('w-20')
                        ui.button('Lock value', on_click=lambda: zlock_requests.put((True, float(zlock_z.value), False)), color='blue')
                        ui.button('Unlock', on_click=lambda: zlock_requests.put((False, None, False)), color='red')
                    zlock_fb = ui.label('')

                with ui.card().classes('w-full'):
                    ui.label('Command').classes('text-lg font-semibold')
                    with ui.row(wrap=False).classes('items-center gap-2'):
                        mode_badge = ui.badge('VELOCITY', color='green')
                        ui.button('Velocity', on_click=lambda: set_mode('velocity'))
                        ui.button('Waypoint', on_click=lambda: set_mode('waypoint'))

                    def set_mode(m):
                        state.cmd_mode = m
                        mode_badge.text = m.upper()
                        mode_badge.color = 'green' if m == 'velocity' else 'blue'
                        velocity_section.set_visibility(m == 'velocity')
                        waypoint_section.set_visibility(m == 'waypoint')
                        if m == 'velocity':
                            stop_all()
                            goal_requests.put(None)  # cancel any running planner

                    velocity_section = ui.column().classes('w-full gap-2')
                    with velocity_section:
                        def set_vel_mag(e):
                            state.vel_mag = float(e.value)
                            recompute_vel()

                        with ui.row().classes('items-center gap-2'):
                            ui.label('speed (m/s)').classes('text-sm')
                            ui.number(value=0.1, min=0.01, max=0.2, step=0.01,
                                      format='%.2f', on_change=set_vel_mag)

                        ui.label('hold a button or use WASD '
                                 '(W=+y S=-y A=-x D=+x Q=+z E=-z)').classes('text-xs text-grey-7')
                        with ui.row(wrap=False).classes('gap-1'):
                            vel_button('+x', 'd')
                            vel_button('-x', 'a')
                            vel_button('+y', 'w')
                            vel_button('-y', 's')
                            vel_button('+z', 'q')
                            vel_button('-z', 'e')
                            ui.button('STOP', on_click=stop_all, color='red')

                    waypoint_section = ui.column().classes('w-full gap-2')
                    with waypoint_section:
                        ui.label('Waypoint (x/y/z)').classes('text-xs text-grey-7')
                        with ui.row().classes('items-center gap-1'):
                            ui.label('x').classes('text-sm'); wp_x = ui.number(value=0.0, format='%.2f').classes('w-20')
                            ui.label('y').classes('text-sm'); wp_y = ui.number(value=0.0, format='%.2f').classes('w-20')
                            ui.label('z').classes('text-sm'); wp_z = ui.number(value=1.2, format='%.2f').classes('w-20')
                            ui.button('Go', on_click=lambda: send_waypoint(), color='blue')

                    def send_waypoint():
                        set_mode('waypoint')
                        goal_requests.put((float(wp_x.value), float(wp_y.value), float(wp_z.value)))

                    velocity_section.set_visibility(state.cmd_mode == 'velocity')
                    waypoint_section.set_visibility(state.cmd_mode == 'waypoint')

                with ui.card().classes('w-full'):
                    ui.label('Relief (soft over-tension)').classes('text-lg font-semibold')
                    with ui.row().classes('items-center gap-2'):
                        relief_badge = ui.badge('OFF', color='red')
                        ui.button('Enable', on_click=lambda: relief_requests.put(True), color='green')
                        ui.button('Disable', on_click=lambda: relief_requests.put(False), color='red')
                    relief_fb = ui.label('')

            # JOG-mode commands (hidden in POSITION mode)
            jog_section = ui.column().classes('w-full gap-4')
            with jog_section:
                with ui.card().classes('w-full'):
                    ui.label('Motor jog').classes('text-lg font-semibold')
                    with ui.row(wrap=False).classes('items-center gap-2'):
                        ui.label('speed (m/s)').classes('text-sm')
                        jog_speed = ui.number(value=0.05, min=0.001, max=0.2, step=0.005, format='%.3f').classes('w-24')
                    ui.label('hold a button to jog').classes('text-xs text-grey-7')
                    jog_buttons = []

                    def jog_button(label, motor, sign, color):
                        b = ui.button(label, color=color)
                        b.on('mousedown', lambda m=motor, s=sign: jog_vel_requests.put((m, s * float(jog_speed.value))))
                        b.on('mouseup', lambda m=motor: jog_vel_requests.put((m, 0.0)))
                        b.on('mouseleave', lambda m=motor: jog_vel_requests.put((m, 0.0)))
                        b.on('touchstart', lambda m=motor, s=sign: jog_vel_requests.put((m, s * float(jog_speed.value))))
                        b.on('touchend', lambda m=motor: jog_vel_requests.put((m, 0.0)))
                        jog_buttons.append(b)
                        return b

                    with ui.row(wrap=False).classes('gap-2'):
                        for m in range(1, NUM + 1):
                            jog_button(f'M{m} In', m, -1, 'orange')
                            jog_button(f'M{m} Out', m, 1, 'teal')
                    jog_fb = ui.label('')

        # ================= RIGHT column: readouts =================
        with ui.column().classes('flex-1 min-w-0 gap-4'):
            with ui.card().classes('w-full'):
                with ui.row().classes('items-center gap-4'):
                    fk_badge = ui.badge('FK: waiting', color='grey')
                    cnt = ui.label('')

            with ui.card().classes('w-full'):
                ui.label('FK pose (m)').classes('text-lg font-semibold')
                pose_lbl, pose_btn = stat_row(['x', 'y', 'z'])
                pose_plot = wire_plot(pose_btn, 3)

            with ui.card().classes('w-full'):
                ui.label('Free-span (m)').classes('text-lg font-semibold')
                fs_lbl, fs_btn = stat_row([f'c{i + 1}' for i in range(NUM)])
                fs_plot = wire_plot(fs_btn, NUM)

            with ui.card().classes('w-full'):
                ui.label('Torque (% rated)').classes('text-lg font-semibold')
                tq_lbl, tq_btn = stat_row([f'c{i + 1}' for i in range(NUM)])
                tq_plot = wire_plot(tq_btn, NUM)

            with ui.card().classes('w-full'):
                with ui.row(wrap=False).classes('items-center justify-between'):
                    ui.label('Encoder counts (raw 0x6064)').classes('text-lg font-semibold')
                    ui.button('Copy counts', icon='content_copy', on_click=copy_counts, color='blue').props('flat dense')
                raw_lbl, raw_btn = stat_row([f'c{i + 1}' for i in range(NUM)])
                raw_plot = wire_plot(raw_btn, NUM)

            with ui.card().classes('w-full'):
                ui.label('Cable tension (N)').classes('text-lg font-semibold')
                ten_lbl, ten_btn = stat_row([f'c{i + 1}' for i in range(NUM)])
                ten_plot = wire_plot(ten_btn, NUM)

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
        retighten_btn.set_enabled(state.controller_state == 1)
        for i in range(NUM):
            fs_lbl[i].text = f'{state.free_span[i]:.3f}'
            tq_lbl[i].text = f'{state.torque[i] / 10.0:.1f}%'
            ten_lbl[i].text = f'{state.tensions[i]:.1f}'
            raw_lbl[i].text = f'{state.raw_position[i]}'
        for i in range(3):
            pose_lbl[i].text = f'{state.pose[i]:.3f}'
        fs_plot.push([t], [[state.free_span[i]] for i in range(NUM)])
        tq_plot.push([t], [[state.torque[i] / 10.0] for i in range(NUM)])
        raw_plot.push([t], [[state.raw_position[i]] for i in range(NUM)])
        ten_plot.push([t], [[state.tensions[i]] for i in range(NUM)])
        pose_plot.push([t], [[state.pose[i]] for i in range(3)])
        ret_fb.text = state.retighten_feedback or ''
        state_fb.text = state.state_feedback or ''
        jog_fb.text = state.jog_feedback or ''
        zlock_fb.text = state.zlock_feedback or ''
        relief_fb.text = state.relief_feedback or ''
        if 'disabled' in state.zlock_feedback.lower():
            zlock_badge.text = '3D FK'
            zlock_badge.color = 'grey'
        elif 'enabled' in state.zlock_feedback.lower():
            zlock_badge.text = 'Z-LOCKED'
            zlock_badge.color = 'green'
        if 'disabled' in state.relief_feedback.lower():
            relief_badge.text = 'OFF'
            relief_badge.color = 'red'
        elif 'enabled' in state.relief_feedback.lower():
            relief_badge.text = 'ON'
            relief_badge.color = 'green'
        bridge_mode_badge.text = 'JOG' if state.bridge_mode == 1 else 'POSITION'
        bridge_mode_badge.color = 'amber' if state.bridge_mode == 1 else 'grey'
        mode_fb.text = state.bridge_mode_feedback or ''
        jog_on = state.bridge_mode == 1
        position_section.set_visibility(not jog_on)
        jog_section.set_visibility(jog_on)
        for b in jog_buttons:
            b.set_enabled(jog_on)

    ui.timer(0.5, tick)
    ui.keyboard(on_key=handle_key, repeating=False, ignore=['input', 'select', 'textarea'])


def main():
    ros_thread = threading.Thread(target=ros_spin, daemon=True)
    ros_thread.start()
    try:
        ui.run(host='0.0.0.0', port=8080, title='Wirehawk', reload=False)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop the ROS executor cleanly before the interpreter tears down, so
        # rclpy's C++ runtime doesn't abort mid-shutdown (the old Ctrl+C path
        # died with "terminate called without an active exception").
        stop_event.set()
        ros_thread.join(timeout=3.0)


if __name__ == '__main__':
    main()
