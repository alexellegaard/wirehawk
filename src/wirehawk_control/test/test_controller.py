"""Controller core tests (pure numpy): closed-loop settle with free-span feedback."""
import unittest
import numpy as np

from wirehawk_control.controller import CDPRController, ControllerState


def make_controller():
    # 20x20_3m world params (matching cdpr_params_20x20_3m.yaml).
    anchors = np.array([
        [10.0, 10.0, 3.0], [10.0, -10.0, 3.0],
        [-10.0, -10.0, 3.0], [-10.0, 10.0, 3.0]])
    c = CDPRController(
        anchors=anchors,
        start_pos=[0.0, 0.0, 1.5],
        ws_min=[-7.0, -7.0, 0.3], ws_max=[7.0, 7.0, 2.7],
        max_speed=1.0, max_accel=0.5, max_decel=0.5,
        EA=98100.0, mass=3.0, fk_gain=0.5,
        max_cable_speed=6.0, max_cable_accel=4.0)
    c.set_state(ControllerState.ACTIVE)  # tests drive the controller
    return c


class TestController(unittest.TestCase):
    def test_settles_with_perfect_tracking_feedback(self):
        c = make_controller()
        dt = 1.0 / 50.0
        # Resume first: seed the command + latch the target over a few readbacks.
        for _ in range(5):
            c.step(dt, c.command_lengths)
        self.assertTrue(c.target_latched, "resume should latch the target")
        target = np.array([2.0, 1.0, 1.2])
        # Drive toward the target via the velocity input (the realistic path the
        # teleop/planner uses) — a direct target_pos write is a step the slew
        # limiter would never produce, and it overshoots the cable-accel clamp.
        for _ in range(3000):
            c.set_target_velocity(np.clip((target - c.P_est) * 2.0, -0.5, 0.5))
            # Perfect-tracking virtual winch: measured lengths == last command.
            c.step(dt, c.command_lengths)
            self.assertTrue(np.isfinite(c.P_est).all(), "non-finite FK estimate")
        err = float(np.linalg.norm(c.P_est - target))
        self.assertLess(err, 0.05, f"settle error {err:.4f} m, P_est={c.P_est}, target={target}")

    def test_command_lengths_in_range(self):
        c = make_controller()
        dt = 1.0 / 50.0
        c.target_pos = np.array([0.5, -0.5, 1.6])
        lengths = c.step(dt, None)          # no feedback yet -> nominal lengths
        self.assertTrue(np.isfinite(lengths).all())
        self.assertTrue(np.all(lengths > 0.1))
        self.assertTrue(np.all(lengths <= 60.0))

    def test_feedback_changes_estimate(self):
        # Longer measured lengths (more cable out) -> payload estimate drops.
        c = make_controller()
        c.target_pos = np.array([0.0, 0.0, 1.5])
        L_nominal = c.L_m.copy()
        L_slacker = L_nominal + 0.2
        c.step(1.0 / 50.0, L_slacker)
        self.assertLess(c.P_est[2], 1.5, "slack cable should lower the FK estimate")

    def test_resume_seeds_command_from_feedback(self):
        # Resume startup: the first non-home feedback must seed the command to
        # the measured lengths (hold in place), not leave it at the home command
        # (which would slew the payload home).
        c = make_controller()
        dt = 1.0 / 50.0
        actual = np.array([2.0, 1.0, 1.2])
        lengths = c.kinematics.compute_commanded_lengths(actual)
        c.step(dt, lengths)
        np.testing.assert_allclose(c.command_lengths, lengths)

        for _ in range(200):
            c.step(dt, lengths)
        self.assertTrue(c.target_latched, "target should latch once FK converges")
        # The latched target is the geometric (taut-subset) estimate; the elastic
        # FK then sags ~6 cm under the 3 kg mass, so allow that.
        self.assertLess(np.linalg.norm(c.target_pos - c.P_est), 0.1)
        self.assertLess(np.linalg.norm(c.P_est - actual), 0.2)


    def test_stopped_holds_position(self):
        c = make_controller()
        c.set_state(ControllerState.STOPPED)
        dt = 1.0 / 50.0
        for _ in range(5):
            c.step(dt, c.command_lengths)  # resume + converge
        L_hold = c.command_lengths.copy()
        # Velocity is refused in STOPPED, so even a direct drive must not move it.
        c.set_target_velocity([0.5, 0.0, 0.0])
        for _ in range(50):
            c.step(dt, c.command_lengths)
        np.testing.assert_allclose(c.command_lengths, L_hold,
                                   err_msg="STOPPED must hold position, not move")

    def test_state_transitions(self):
        c = make_controller()
        self.assertEqual(c.state, ControllerState.ACTIVE)
        c.set_state(ControllerState.TENSIONED)
        self.assertEqual(c.state, ControllerState.TENSIONED)
        c.set_state(ControllerState.STOPPED)
        self.assertEqual(c.state, ControllerState.STOPPED)
        c.set_state(ControllerState.ACTIVE)
        self.assertEqual(c.state, ControllerState.ACTIVE)
        self.assertFalse(c.set_state(99))  # invalid state value

    def test_retighten_winds_slack_in_and_tight_out(self):
        c = make_controller()
        c.set_state(ControllerState.TENSIONED)
        dt = 1.0 / 50.0
        for _ in range(5):
            c.step(dt, c.command_lengths)
        ok, _ = c.request_retighten()
        self.assertTrue(ok, "retighten must be accepted in TENSIONED")
        self.assertTrue(c.retighten_active)
        torque = np.array([10.0, 200.0, 100.0, 100.0])
        L_before = c.command_lengths.copy()
        c.step(dt, c.command_lengths, measured_torque=torque)
        self.assertLess(c.command_lengths[0], L_before[0], "slack cable must wind in (shorten)")
        self.assertGreater(c.command_lengths[1], L_before[1], "over-tight cable must wind out (lengthen)")
        self.assertEqual(c.command_lengths[2], L_before[2], "in-band cable must hold")

    def test_retighten_refused_outside_tensioned(self):
        c = make_controller()  # starts ACTIVE
        ok, _ = c.request_retighten()
        self.assertFalse(ok, "retighten must be refused in ACTIVE")
        c.set_state(ControllerState.STOPPED)
        ok, _ = c.request_retighten()
        self.assertFalse(ok, "retighten must be refused in STOPPED")

    def test_relief_winds_out_over_tight_cable(self):
        c = make_controller()
        c.set_relief_enabled(True)  # relief defaults off; enable for this test
        c.set_state(ControllerState.TENSIONED)
        dt = 1.0 / 50.0
        for _ in range(5):
            c.step(dt, c.command_lengths)
        torque = np.array([100.0, 200.0, 100.0, 100.0])  # cable 2 (index 1) over-tight
        L_before = c.command_lengths.copy()
        c.step(dt, c.command_lengths, measured_torque=torque)
        self.assertGreater(c.command_lengths[1], L_before[1],
                           "over-tight cable must wind out (relief)")

    def test_z_lock_2d_fk_recovers_xy(self):
        from wirehawk_control.kinematics import CDPRKinematics
        anchors = np.array([
            [10.0, 10.0, 3.0], [10.0, -10.0, 3.0],
            [-10.0, -10.0, 3.0], [-10.0, 10.0, 3.0]])
        kin = CDPRKinematics(anchors)
        true = np.array([2.0, 1.0, 1.5])
        L = kin.compute_commanded_lengths(true)
        P, ok, n, mask = kin.forward_kinematics_2d(
            L, 1.5, np.array([0.0, 0.0, 1.5]), np.array([0.0, 0.0, 1.5]))
        self.assertTrue(ok, "2D FK must converge with consistent lengths")
        np.testing.assert_allclose(P[:2], true[:2], atol=0.05)
        self.assertEqual(P[2], 1.5, "z must stay at the locked value")

    def test_z_lock_ignores_z_velocity(self):
        c = make_controller()
        c.set_state(ControllerState.ACTIVE)
        c.set_z_lock(True, z=1.5)
        c.set_target_velocity([0.1, 0.1, 0.5])
        np.testing.assert_allclose(c.target_vel, [0.1, 0.1, 0.0],
                                   err_msg="z-velocity must be zeroed while z is locked")

    def test_z_lock_roundtrip(self):
        c = make_controller()
        ok, _ = c.set_z_lock(True, z=1.5)
        self.assertTrue(ok)
        self.assertEqual(c.z_locked, 1.5)
        ok, _ = c.set_z_lock(False)
        self.assertTrue(ok)
        self.assertIsNone(c.z_locked)

    def test_retighten_lifts_toward_locked_plane(self):
        c = make_controller()
        c.set_state(ControllerState.TENSIONED)
        c.set_z_lock(True, z=1.5)
        dt = 1.0 / 50.0
        # Simulate slack cables: measured lengths longer than the locked-plane target.
        L_slack = c.kinematics.compute_commanded_lengths(c.target_pos) + 0.2
        for _ in range(5):
            c.step(dt, L_slack, measured_torque=np.zeros(4))
        ok, _ = c.request_retighten()
        self.assertTrue(ok)
        L_before = c.command_lengths.copy()
        c.step(dt, L_slack, measured_torque=np.zeros(4))
        self.assertLess(c.command_lengths[0], L_before[0],
                        "z-locked retighten must wind in (lift) toward the locked plane")

    def test_relief_can_be_disabled(self):
        c = make_controller()
        self.assertFalse(c.relief_enabled)  # default OFF
        ok, _ = c.set_relief_enabled(True)
        self.assertTrue(ok)
        self.assertTrue(c.relief_enabled)
        ok, _ = c.set_relief_enabled(False)
        self.assertTrue(ok)
        self.assertFalse(c.relief_enabled)


if __name__ == '__main__':
    unittest.main()
