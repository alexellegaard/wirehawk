import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import Float64MultiArray, UInt32, UInt8, String
from wirehawk_msgs.msg import MotorCommand, MotorState
from wirehawk_msgs.srv import SetControllerState, Retighten, SetZLock, SetRelief

from wirehawk_control.controller import CDPRController, ControllerState

# MotorState schema version — must match wirehawk_ethercat_bridge bridge.hpp::
# kSchemaVersion. Bump BOTH together whenever MotorState.msg changes. A mismatch
# means the Pi's wirehawk_msgs is stale: its MotorState deserializes to garbage
# and the controller would run blind (field spool break).
SCHEMA_VERSION = 5


class CDPRNode(Node):
    """The backend-agnostic CDPR controller node.

    Task input:     /cmd_vel (Twist)            — from teleop or trajectory planner
    Backend output:  cmd/motors (MotorCommand)  — target free-span lengths [m]
    Backend input:   state/motors (MotorState)  — measured free-span lengths [m]
    Diagnostic:      /cdpr/current_pose         — FK position estimate (from lengths)

    It never reads ground-truth pose. Whether `state/motors` comes from the real
    EtherCAT bridge or the Gazebo bridge is decided by which backend is running —
    this node is agnostic. The raw-encoder <-> free-span conversion lives in the
    bridge.
    """
    def __init__(self):
        super().__init__('cdpr_node')

        # --- world params (single source of truth: cdpr_params_<world>.yaml) ---
        self.declare_parameter('anchors', rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('start_position', rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('workspace_min', rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('workspace_max', rclpy.Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('max_linear_speed', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('max_linear_accel', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('max_linear_decel', -1.0)
        self.declare_parameter('max_cable_speed', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('max_cable_accel', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('rate_hz', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('cmd_timeout', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('cable_axial_stiffness', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('payload_mass', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('fk_gain', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('tcp_attachment_length', 0.0)
        self.declare_parameter('slack_threshold', 0.02)
        self.declare_parameter('rated_torque_nm', 3.18)
        self.declare_parameter('drum_radius_m', 0.011)
        self.declare_parameter('retighten_torque_low', 60.0)
        self.declare_parameter('retighten_torque_high', 130.0)
        self.declare_parameter('retighten_step', 0.005)
        self.declare_parameter('retighten_max_ticks', 500)
        self.declare_parameter('relief_torque_high', 130.0)
        self.declare_parameter('relief_step', 0.005)
        # Startup-race guard: publish nothing until the first valid feedback
        # arrives (set True for backend:=real). False for the sim, whose bridge
        # only echoes commands and would otherwise deadlock.
        self.declare_parameter('hold_until_feedback', False)

        raw_anchors = self.get_parameter('anchors').value
        if not raw_anchors or len(raw_anchors) % 3 != 0:
            raise RuntimeError("Parameter 'anchors' must be a flattened list of (x, y, z) points.")

        rate_hz = float(self.get_parameter('rate_hz').value)
        self.dt = 1.0 / rate_hz
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        # Elastic band between the rope end and the TCP: the bridge reports
        # anchor->rope-end length, but the FK/IK work in anchor->TCP. Add it on
        # feedback, subtract it on command.
        self.tcp_attachment_length = float(self.get_parameter('tcp_attachment_length').value)
        self.hold_until_feedback = self.get_parameter('hold_until_feedback').value
        # Gravity feed-forward conversion: tension [N] -> motor torque [0.1% rated].
        # tau = T * r / rated_torque * 1000. Nominal drum radius (core + rope/2) is
        # the WORST case: it under-delivers at larger windings (safe — TCP sags,
        # not over-tight). Refine to the spool model's live radius later if needed.
        self.rated_torque_nm = float(self.get_parameter('rated_torque_nm').value)
        self.drum_radius_m = float(self.get_parameter('drum_radius_m').value)

        self.controller = CDPRController(
            anchors=np.array(raw_anchors, dtype=float).reshape(-1, 3),
            start_pos=np.array(self.get_parameter('start_position').value, dtype=float),
            ws_min=np.array(self.get_parameter('workspace_min').value, dtype=float),
            ws_max=np.array(self.get_parameter('workspace_max').value, dtype=float),
            max_speed=float(self.get_parameter('max_linear_speed').value),
            max_accel=float(self.get_parameter('max_linear_accel').value),
            max_decel=float(self.get_parameter('max_linear_decel').value),
            EA=float(self.get_parameter('cable_axial_stiffness').value),
            mass=float(self.get_parameter('payload_mass').value),
            fk_gain=float(self.get_parameter('fk_gain').value),
            max_cable_speed=float(self.get_parameter('max_cable_speed').value),
            max_cable_accel=float(self.get_parameter('max_cable_accel').value),
            slack_threshold=float(self.get_parameter('slack_threshold').value),
            retighten_torque_low=float(self.get_parameter('retighten_torque_low').value),
            retighten_torque_high=float(self.get_parameter('retighten_torque_high').value),
            retighten_step=float(self.get_parameter('retighten_step').value),
            retighten_max_ticks=int(self.get_parameter('retighten_max_ticks').value),
            relief_torque_high=float(self.get_parameter('relief_torque_high').value),
            relief_step=float(self.get_parameter('relief_step').value),
        )

        self.last_cmd_time = self.get_clock().now()
        self.measured_lengths = None      # None until the first state/motors arrives
        self.feedback_invalid = False     # True while readback has negative free span (bridge zero/mast_run mismatch)
        self.last_state_time = None
        self.measured_torque = None        # |0x6077| from the latest MotorState (0.1% rated)
        self.prev_state = None             # previous controller state, to detect entry into STOPPED

        # --- backend interface (relative names so they can be remapped) ---
        self.cmd_pub = self.create_publisher(MotorCommand, 'cmd/motors', 10)
        self.state_sub = self.create_subscription(
            MotorState, 'state/motors', self.state_cb, 10)

        # Schema-version check on a STABLE std_msgs type: readable even when the
        # MotorState schema is mismatched. Refuse to command motion on mismatch.
        self.schema_mismatch = False
        self.schema_sub = self.create_subscription(
            UInt32, '/wirehawk/schema_version', self.schema_cb, 10)

        # --- task input + diagnostic (legacy names, kept for teleop/planner) ---
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/cdpr/current_pose', 10)
        self.diag_pub = self.create_publisher(Float64MultiArray, '/cdpr/diagnostic', 10)

        # Run-state service (terminal + GUI call the same interface) and a state
        # topic so the GUI can show the current state.
        self.set_state_srv = self.create_service(SetControllerState, '~/set_state', self.set_state_cb)
        self.retighten_srv = self.create_service(Retighten, '~/retighten', self.retighten_cb)
        self.zlock_srv = self.create_service(SetZLock, '~/set_z_lock', self.set_z_lock_cb)
        self.relief_srv = self.create_service(SetRelief, '~/set_relief', self.set_relief_cb)
        self.state_pub = self.create_publisher(UInt8, '/cdpr_node/state', 10)
        self.retighten_status_pub = self.create_publisher(String, '/cdpr_node/retighten_status', 10)
        self.last_retighten_status = ''

        self.timer = self.create_timer(self.dt, self.timer_callback)
        self.get_logger().info(
            f"CDPR Node (free-span interface): WS {self.controller.ws_min.tolist()} to "
            f"{self.controller.ws_max.tolist()} | EA={self.controller.EA} N, "
            f"mass={self.controller.mass} kg, gain={self.controller.fk_gain} 1/s")

    def cmd_vel_cb(self, msg: Twist):
        if self.controller.state != ControllerState.ACTIVE:
            return  # position commands only apply in ACTIVE
        self.controller.set_target_velocity([
            msg.linear.x, msg.linear.y, msg.linear.z])
        self.last_cmd_time = self.get_clock().now()

    def set_state_cb(self, request, response):
        try:
            target = ControllerState(request.state)
        except ValueError:
            self.get_logger().warn(f"set_state: invalid state value {request.state}")
            response.success = False
            response.result_state = self.controller.state.value
            return response
        ok = self.controller.set_state(target)
        if ok and target == ControllerState.ACTIVE:
            # Don't trip the stale-/cmd_vel watchdog on entry (it would zero the
            # velocity for one tick before the first command arrives).
            self.last_cmd_time = self.get_clock().now()
        response.success = ok
        response.result_state = self.controller.state.value
        self.get_logger().info(f"set_state -> {self.controller.state.name}")
        return response

    def retighten_cb(self, request, response):
        ok, msg = self.controller.request_retighten()
        response.success = ok
        response.message = msg
        self.get_logger().info(f"retighten -> {msg}")
        return response

    def set_z_lock_cb(self, request, response):
        ok, msg = self.controller.set_z_lock(request.enable, request.z, request.use_current)
        response.success = ok
        response.message = msg
        self.get_logger().info(f"z-lock -> {msg}")
        return response

    def set_relief_cb(self, request, response):
        ok, msg = self.controller.set_relief_enabled(request.enable)
        response.success = ok
        response.message = msg
        self.get_logger().info(f"relief -> {msg}")
        return response

    def schema_cb(self, msg):
        if msg.data != SCHEMA_VERSION and not self.schema_mismatch:
            self.get_logger().fatal(
                f"MotorState schema mismatch: bridge reports v{msg.data}, this "
                f"controller expects v{SCHEMA_VERSION}. The Pi's wirehawk_msgs "
                f"is stale — rebuild it (colcon build --packages-select "
                f"wirehawk_msgs wirehawk_ethercat_bridge). REFUSING to command motion.")
            self.schema_mismatch = True
            self.controller.set_state(ControllerState.STOPPED)
        elif msg.data == SCHEMA_VERSION:
            self.schema_mismatch = False

    def state_cb(self, msg: MotorState):
        # Free-span feedback (metres) is the ONLY measurement this controller trusts.
        lengths = np.asarray(msg.position, dtype=float)
        if np.any(lengths < 0):
            # Negative free span = bridge zero/mast_run mismatch. Drop the bad
            # feedback and hold: publish nothing, so the bridge keeps the last
            # (safe) target.
            self.get_logger().warn(
                f"negative free span {lengths.tolist()} ignored — "
                f"bridge zero/mast_run mismatch; holding position")
            self.controller.set_state(ControllerState.STOPPED)
            self.measured_lengths = None
            self.feedback_invalid = True
            self.last_state_time = self.get_clock().now()
            return
        self.measured_lengths = lengths + self.tcp_attachment_length
        self.measured_torque = np.asarray(msg.torque, dtype=float) if msg.torque else None
        self.feedback_invalid = False
        self.last_state_time = self.get_clock().now()

    def timer_callback(self):
        self.state_pub.publish(UInt8(data=self.controller.state.value))
        # Publish retighten status changes so the GUI can show both "started" and "finished".
        if self.controller.retighten_status != self.last_retighten_status:
            self.last_retighten_status = self.controller.retighten_status
            self.retighten_status_pub.publish(String(data=self.controller.retighten_status))
        now = self.get_clock().now()

        # Schema mismatch: never command motion (the controller would be blind).
        if self.schema_mismatch:
            return

        # Negative feedback (direction/calibration mismatch): do NOT command
        # motion. The bridge holds the last target — the motors stay put.
        if self.feedback_invalid:
            return

        # Startup-race guard: publish NOTHING until the first valid feedback
        # arrives, so the controller can't command "home" before it has read the
        # motors. (backend:=sim disables this — its bridge only echoes commands.)
        if self.hold_until_feedback and self.measured_lengths is None:
            return

        # Watchdog: zero velocity if the task input stops (stale /cmd_vel).
        if (now - self.last_cmd_time).nanoseconds / 1e9 > self.cmd_timeout:
            self.controller.stop()

        lengths = self.controller.step(self.dt, self.measured_lengths, self.measured_torque)

        # STOPPED: FREEZE the motors at their CURRENT position. The bridge's
        # interpolator keeps ramping toward the last target after we stop
        # publishing, so "publish nothing" lets it keep winding in (the safety
        # bug). Publish ONE hold-current command on the transition into STOPPED
        # so the bridge holds where the motors ARE, then publish nothing.
        if self.controller.state == ControllerState.STOPPED:
            if self.prev_state != ControllerState.STOPPED and self.measured_lengths is not None:
                hold = MotorCommand()
                hold.header.stamp = now.to_msg()
                hold.ctrl_word = 0
                hold.position = [float(l) - self.tcp_attachment_length for l in self.measured_lengths]
                hold.gravity_torque = [float(t) * self.drum_radius_m / self.rated_torque_nm * 1000.0
                                       for t in self.controller.gravity_tensions]
                self.cmd_pub.publish(hold)
                self.get_logger().info("STOPPED: published hold-current (motors frozen at current position)")
            self.prev_state = self.controller.state
            return

        self.prev_state = self.controller.state

        cmd = MotorCommand()
        cmd.header.stamp = now.to_msg()
        cmd.ctrl_word = 0                       # reserved; lifecycle not wired yet
        cmd.position = [float(l) - self.tcp_attachment_length for l in lengths]
        cmd.gravity_torque = [float(t) * self.drum_radius_m / self.rated_torque_nm * 1000.0
                              for t in self.controller.gravity_tensions]
        self.cmd_pub.publish(cmd)

        pose = PoseStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = 'world'
        pose.pose.position.x = float(self.controller.P_est[0])
        pose.pose.position.y = float(self.controller.P_est[1])
        pose.pose.position.z = float(self.controller.P_est[2])
        self.pose_pub.publish(pose)

        # Diagnostic: FK estimate, target, integral length correction, the
        # position error, FK convergence flag, cable tensions (slack indicator)
        # and the measured cable lengths (raw feedback cross-check).
        diag = Float64MultiArray()
        diag.data = (
            [float(x) for x in self.controller.P_est]
            + [float(x) for x in self.controller.target_pos]
            + [float(x) for x in self.controller.L_integral]
            + [float(x) for x in (self.controller.target_pos - self.controller.P_est)]
            + [1.0 if self.controller.fk_converged else 0.0]
            + [float(x) for x in self.controller.tensions]
            + [float(x) for x in self.controller.L_m]
        )
        self.diag_pub.publish(diag)


def main(args=None):
    rclpy.init(args=args)
    node = CDPRNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
