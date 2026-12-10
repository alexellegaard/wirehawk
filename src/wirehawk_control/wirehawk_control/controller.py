"""Backend-agnostic CDPR controller core (pure numpy, no ROS).

Converts a task-space velocity target into per-winch free-span cable-length
commands and reconstructs the payload pose from *measured* free spans via forward
kinematics. It talks only in free-span metres (anchor/pulley -> TCP) to the
outside world, so it never knows whether those lengths came from the real
EtherCAT bridge or the Gazebo bridge — the backend is chosen by which process
publishes `state/motors` and subscribes `cmd/motors`. The raw-encoder -> free-span
conversion lives entirely in the bridge.

Fidelity: this controller reads only what a real sensor gives (cable lengths).
It never reads ground-truth Cartesian pose; position is reconstructed by FK.
FK is geometric (rigid cables); EA is used only for the elastic tension indicator.
"""
from __future__ import annotations

import numpy as np
from enum import Enum

from .kinematics import CDPRKinematics


class ControllerState(Enum):
    """Controller run-state (matches SetControllerState.srv uint8). Each state
    adds exactly one controller, so STOPPED commands nothing."""
    STOPPED = 0     # hold at measured pose; nothing runs (node publishes nothing)
    TENSIONED = 1   # tension/slack controller only (position controller off)
    ACTIVE = 2      # full control: /cmd_vel position + tension


class CDPRController:
    def __init__(self, anchors, start_pos, ws_min, ws_max, max_speed, max_accel, max_decel,
                 EA, mass, fk_gain, max_cable_speed, max_cable_accel,
                 slack_threshold=0.02, cable_correction_gain=0.3, cable_correction_clip=2.0,
                 slack_torque_enable=False, slack_torque_low=100.0, slack_torque_high=200.0,
                 slack_torque_gain=1.0e-4, slack_torque_clip=1.0):
        self.kinematics = CDPRKinematics(np.asarray(anchors, dtype=float))
        self.start_pos = np.asarray(start_pos, dtype=float)
        self.ws_min = np.asarray(ws_min, dtype=float)
        self.ws_max = np.asarray(ws_max, dtype=float)
        self.max_speed = float(max_speed)
        self.max_accel = float(max_accel)
        self.max_decel = float(max_decel)
        if self.max_decel <= 0.0:
            self.max_decel = self.max_accel  # unset -> symmetric
        self.EA = float(EA)
        self.mass = float(mass)
        self.fk_gain = float(fk_gain)
        self.max_cable_speed = float(max_cable_speed)   # m/s (free span)
        self.max_cable_accel = float(max_cable_accel)   # m/s^2
        self.slack_threshold = float(slack_threshold)           # m: FK consistency threshold (residual norm)
        self.cable_correction_gain = float(cable_correction_gain)  # 1/s: tension-maintenance gain
        self.cable_correction_clip = float(cable_correction_clip)  # m: anti-windup bound
        self.slack_torque_enable = bool(slack_torque_enable)       # True -> torque (0x6077) tension feedback
        self.slack_torque_low = float(slack_torque_low)            # |0x6077| below = slack -> wind in
        self.slack_torque_high = float(slack_torque_high)          # |0x6077| above = over-tight -> wind out
        self.slack_torque_gain = float(slack_torque_gain)          # m/s per torque-unit (weak)
        self.slack_torque_clip = float(slack_torque_clip)          # m anti-windup

        self.target_pos = np.clip(self.start_pos, self.ws_min, self.ws_max)
        self.target_vel = np.zeros(3, dtype=float)
        self.filtered_vel = np.zeros(3, dtype=float)
        self.P_est = self.target_pos.copy()
        # Nominal measured length until the first feedback readback arrives.
        self.L_m = self.kinematics.compute_commanded_lengths(self.target_pos)
        self.L_integral = np.zeros(self.kinematics.num_cables, dtype=float)
        self.L_corr = np.zeros(self.kinematics.num_cables, dtype=float)
        self.L_slack = np.zeros(self.kinematics.num_cables, dtype=float)  # torque tension correction
        self.n_taut = self.kinematics.num_cables
        self.P_est_prev2 = self.P_est.copy()   # two-tick history for the FK's temporal prior
        self.taut_mask = np.ones(self.kinematics.num_cables, dtype=bool)
        self._last_status = None
        self._tick = 0
        self._last_print_tick = -10**9   # cooldown for the rate-limited FK status print
        self.fk_converged = True
        self.tensions = np.zeros(self.kinematics.num_cables, dtype=float)
        self.command_lengths = self.L_m.copy()          # free-span [m]
        self.command_vel = np.zeros(self.kinematics.num_cables, dtype=float)  # m/s
        self.command_was_clamped = np.zeros(self.kinematics.num_cables, dtype=bool)
        # Resume state: latch the actual pose on startup instead of commanding
        # home. `resumed` flips once the first readback seeds the command;
        # `target_latched` flips once the FK converges and the target is latched
        # to the estimated pose.
        self.resumed = False
        self.target_latched = False
        self.state = ControllerState.STOPPED   # start stopped: nothing until enabled

    def set_target_velocity(self, v) -> None:
        """Task-space velocity command (from /cmd_vel). Refused unless ACTIVE."""
        if self.state != ControllerState.ACTIVE:
            return
        v = np.asarray(v, dtype=float)
        self.target_vel = np.clip(v, -self.max_speed, self.max_speed)

    def stop(self) -> None:
        self.target_vel = np.zeros(3, dtype=float)

    def set_state(self, state: ControllerState) -> bool:
        """Transition to a run-state; returns True on success (no-op if unchanged)."""
        if state not in ControllerState:
            return False
        if state == self.state:
            return True
        if state == ControllerState.STOPPED:
            self.target_vel = np.zeros(3, dtype=float)
            self.filtered_vel = np.zeros(3, dtype=float)
        elif state == ControllerState.TENSIONED:
            # Freeze the position target at the actual pose (the tension controller
            # then maintains cables at where the payload IS, not a stale target).
            self.target_pos = self.P_est.copy()
            self.target_vel = np.zeros(3, dtype=float)
            self.filtered_vel = np.zeros(3, dtype=float)
        elif state == ControllerState.ACTIVE:
            # Resume from the actual pose (no jump) before accepting /cmd_vel.
            self.target_pos = self.P_est.copy()
        self.state = state
        return True

    def step(self, dt: float, measured_lengths, measured_torque=None) -> np.ndarray:
        """Advance one control step; returns the commanded free-span lengths [m].

        measured_lengths: float array of per-winch free spans (anchor->TCP), or
        None if no feedback has arrived yet (then the last known length is reused).
        measured_torque: float array of per-winch |0x6077| torque (0.1% rated),
        or None. Used by the torque tension controller when slack_torque_enable.
        """
        # 1. Asymmetric slew-rate limiter: snappy acceleration (max_accel),
        #    gentle braking/reversal (max_decel). Overshoot happens only on
        #    deceleration (speed-loop integral windup on reversal), so brake
        #    gently but accelerate hard.
        vel_diff = self.target_vel - self.filtered_vel
        diff_mag = float(np.linalg.norm(vel_diff))
        speeding_up = float(np.dot(vel_diff, self.filtered_vel)) >= 0.0
        a = self.max_accel if speeding_up else self.max_decel
        max_dv = a * dt
        if diff_mag > max_dv and diff_mag > 0.0:
            self.filtered_vel += (vel_diff / diff_mag) * max_dv
        else:
            self.filtered_vel = self.target_vel.copy()

        # 2. Integrate velocity -> target position with a soft workspace
        #    boundary: brake each axis only as it approaches an edge, using the
        #    constant-acceleration stopping distance v <= sqrt(2*a*d). The clamp
        #    is ONE-SIDED per axis: moving away from a boundary is never limited.
        d_upper = np.maximum(self.ws_max - self.target_pos, 0.0)
        d_lower = np.maximum(self.target_pos - self.ws_min, 0.0)
        vmax_upper = np.sqrt(2.0 * self.max_decel * d_upper)
        vmax_lower = np.sqrt(2.0 * self.max_decel * d_lower)
        vel = np.minimum(self.filtered_vel, vmax_upper)
        vel = np.maximum(vel, -vmax_lower)
        self.target_pos += vel * dt
        self.target_pos = np.clip(self.target_pos, self.ws_min, self.ws_max)

        # 3. Measured cable lengths (free span, metres) — the only feedback.
        if measured_lengths is not None:
            self.L_m = np.asarray(measured_lengths, dtype=float)
            if not self.resumed:
                # Resume: seed the command to the actual lengths so the
                # controller holds wherever the cables are (no home slew).
                self.command_lengths = self.L_m.copy()
                self.resumed = True
                print("[wirehawk] resumed — command seeded to measured lengths", flush=True)

        # 4. FK from MEASURED lengths (not the commanded ones) — one solver that
        #    predicts the pose with a temporal prior (this tick's seed and the one
        #    two ticks ago) and selects among all taut-count hypotheses.
        P_prev = self.P_est
        P_prev2 = self.P_est_prev2
        self.P_est, self.fk_converged, self.n_taut, self.taut_mask = self.kinematics.forward_kinematics(
            self.L_m, P_prev, P_prev2, self.slack_threshold, self.n_taut, self.taut_mask)
        self.P_est_prev2 = P_prev
        # Reject an unphysical FK pose (outside the workspace — e.g. below the
        # floor from miscalibrated lengths) instead of clipping it into the
        # workspace and latching to the clipped phantom pose. Holding is the
        # safe fallback: the TCP stays put until the FK reads a plausible pose.
        if np.any(self.P_est < self.ws_min) or np.any(self.P_est > self.ws_max):
            self.fk_converged = False
        self.P_est = np.clip(self.P_est, self.ws_min, self.ws_max)

        # Status print (on change only): which taut-count state we're in and,
        # if the FK detected slack, which cable(s) it flagged — so the operator
        # can compare against what they see.
        if not self.fk_converged:
            status = "FK: unconverged (holding)"
            full = status
        else:
            slack = np.where(~self.taut_mask)[0]
            if len(slack) == 0:
                status = f"FK: {self.n_taut}/4 taut (no slack detected)"
            else:
                cables = ", ".join(str(i + 1) for i in slack)
                status = f"FK: {self.n_taut}/4 taut — slack cable(s): {cables}"
            # Leave-one-out residual (positive = slack) for the heartbeat only:
            # it changes every tick, so it must NOT drive the on-change print.
            r_loo = self.kinematics.leave_one_out_residuals(self.L_m, self.P_est)
            full = status + " | LOO [" + ", ".join(f"{r:+.2f}" for r in r_loo) + "]"
        self._tick += 1
        # Rate-limit the FK status print to ~1 Hz: it thrashes between taut-counts
        # when the lengths are marginal, so the on-change trigger fires every tick.
        if self._tick - self._last_print_tick >= 50:
            print(f"[wirehawk] {full}", flush=True)
            self._last_print_tick = self._tick
            self._last_status = status

        # 4b. Cable tensions at the FK estimate — the slack indicator for
        # workspace-boundary tuning (a far cable's tension -> 0 means the payload
        # hangs from fewer cables and the FK loses observability).
        self.tensions = self.kinematics.cable_tensions(self.P_est, self.L_m, self.EA)

        # STOPPED: command nothing. Hold the measured lengths (no corrections).
        # The node discards this and publishes nothing, so the bridge keeps its
        # last target and the motors stay put.
        if self.state == ControllerState.STOPPED:
            self.command_lengths = self.L_m.copy()
            self.command_vel = np.zeros(self.kinematics.num_cables, dtype=float)
            return self.command_lengths

        # Hold the winches whenever the FK is invalid (unphysical pose) — at
        # startup OR after the lengths drift post-latch. Without this, the
        # feedforward IK(target_pos) keeps driving the cables toward a phantom
        # pose (e.g. releasing rope toward a clipped above-ceiling pose). Re-seed
        # the command to the measured lengths so the winches stay put.
        if not self.fk_converged:
            self.command_lengths = self.L_m.copy()
            self.command_vel = np.zeros(self.kinematics.num_cables, dtype=float)
            return self.command_lengths

        # Resume startup: the FK has converged (guaranteed here), so latch the
        # target to the estimated pose and resume normal control from there.
        if self.resumed and not self.target_latched:
            self.target_pos = self.P_est.copy()
            self.target_latched = True
            print(f"[wirehawk] target latched at P_est = "
                  f"({self.P_est[0]:.3f}, {self.P_est[1]:.3f}, {self.P_est[2]:.3f}) m", flush=True)

        # 5-6. Position error + integral length feedback (position control) —
        # ACTIVE only. In TENSIONED the position controller is off, so the
        # integral must not integrate the frozen target error.
        if self.state == ControllerState.ACTIVE:
            e = self.target_pos - self.P_est
            u = self.kinematics.anchor_unit_vectors(self.P_est)
            proj = u @ e
            # Anti-windup: if a motor's command was rate-limited last step, its
            # position error is a transient the drive is still catching up on —
            # hold the integral. The ±0.5 m bound is a safety clamp. Convergence
            # gate: under fast motion the FK may not converge, so the position
            # error is a fallback-jump artifact — freeze the integral then.
            freeze = not self.fk_converged
            self.L_integral -= np.where(self.command_was_clamped | freeze, 0.0,
                                        self.fk_gain * proj * dt)
            # Null-space projection: 4 cables drive 3 DOF, so L_integral has a
            # redundant-cable component that drifts uncorrected. Keep only the
            # position-relevant part (least-squares projection onto u).
            coeffs = np.linalg.lstsq(u, self.L_integral, rcond=None)[0]
            self.L_integral = u @ coeffs
            self.L_integral = np.clip(self.L_integral, -0.5, 0.5)

        # 6b. Tension controller — owns the redundant cable DOF. ONE controller
        # with a chosen signal: torque (0x6077, physical tension) when enabled
        # (real backend), else the geometric model-consistency residual
        # e_rt = L_ideal - L_m (sim / no-torque fallback). Never both — they
        # target the same DOF and would fight.
        if self.slack_torque_enable and measured_torque is not None:
            tau = np.abs(np.asarray(measured_torque, dtype=float))
            # Two-sided dead-band: wind IN slack cables (below low), wind OUT
            # over-tensioned cables (above high), hold in between so spring
            # compliance and payload load-sharing stay untouched.
            e_tau = np.where(tau < self.slack_torque_low, tau - self.slack_torque_low,
                             np.where(tau > self.slack_torque_high, tau - self.slack_torque_high, 0.0))
            self.L_slack += self.slack_torque_gain * e_tau * dt
            self.L_slack = np.clip(self.L_slack, -self.slack_torque_clip,
                                   self.slack_torque_clip)
            L_tension = self.L_slack
        else:
            # Geometric fallback: pull slack cables toward their ideal length.
            # e_rt < 0 on a slack cable (measured exceeds the chord), ~0 on taut.
            # Anti-windup: freeze while rate-limited (the feedforward IK(target)
            # already winds a slack cable in to just-taut; double-counting over-tensions).
            L_ideal = self.kinematics.compute_commanded_lengths(self.P_est)
            e_rt = L_ideal - self.L_m
            self.L_corr += np.where(self.command_was_clamped, 0.0,
                                    self.cable_correction_gain * e_rt * dt)
            self.L_corr = np.clip(self.L_corr, -self.cable_correction_clip,
                                  self.cable_correction_clip)
            L_tension = self.L_corr

        # 7. Commanded lengths = geometric IK + integral position feedback +
        #    tension correction (torque or geometric).
        L_ff = self.kinematics.compute_commanded_lengths(self.target_pos)
        L_d = np.clip(L_ff + self.L_integral + L_tension, 0.05, 60.0)

        # 8. Commanded free spans, with a per-cable speed clamp so the commanded
        #    drum rate never exceeds the task cable-speed limit. The real bridge
        #    enforces the drive's own limit (max_speed), so sim and real agree.
        desired_vel = (L_d - self.command_lengths) / dt
        max_dv = self.max_cable_accel * dt
        accel_clamped = np.abs(desired_vel - self.command_vel) > max_dv
        self.command_vel += np.clip(desired_vel - self.command_vel, -max_dv, max_dv)
        # Uniform speed clamp: if ANY cable would exceed max_cable_speed, scale
        # ALL cable velocities by the same factor so the fastest just hits the
        # limit (preserves task-space direction).
        max_v = float(np.max(np.abs(self.command_vel)))
        speed_clamped = max_v > self.max_cable_speed
        if speed_clamped:
            self.command_vel *= self.max_cable_speed / max_v
        self.command_was_clamped = accel_clamped | speed_clamped
        self.command_lengths = self.command_lengths + self.command_vel * dt
        return self.command_lengths

    def snapshot(self) -> dict:
        """Observable state for telemetry/debug (no ground truth leaks back in)."""
        return {
            'position': self.P_est.copy(),          # FK estimate (from lengths)
            'target': self.target_pos.copy(),
            'measured_lengths': self.L_m.copy(),
            'tensions': self.tensions.copy(),
            'command_lengths': self.command_lengths.copy(),
            'n_taut': self.n_taut,
            'taut_mask': self.taut_mask.astype(float),
            'cable_correction': self.L_corr.copy(),
            'torque_correction': self.L_slack.copy(),
        }
