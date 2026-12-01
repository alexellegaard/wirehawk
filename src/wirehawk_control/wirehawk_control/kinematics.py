import numpy as np


class CDPRKinematics:
    """
    Geometric inverse kinematics + a single forward-kinematics cascade for an
    N-cable CDPR. The controller consumes free-span cable lengths (anchor/pulley
    -> TCP, in metres) — the raw-encoder -> free-span conversion lives in the
    bridge, not here.

    IK is pure geometry (L_i = ||a_i - p||). FK is ONE solver
    (`forward_kinematics`) that picks the estimate by how many cables are taut:
      * 4 taut -> least-squares trilateration over all four.
      * 3 taut -> exact trilateration of the three (leave-one-out: the excluded
        cable's residual marks it slack).
      * 2 taut -> two-cable static equilibrium (payload hangs in the vertical
        plane of the pair).
      * 1 taut -> hangs straight down from that anchor.
      * 0 taut -> unobservable (returns unconverged).
    No mass, no tension, no force balance for 3+ cables — the only force
    assumption is the 2-/1-cable cases, where lengths alone under-determine
    the pose.

    Slack detection is warm-start + consistency, NOT residual magnitude: the
    taut 3-cable subset triangulates nearest the previous estimate, while any
    subset that includes a slack cable is dragged away from it. The excluded
    cable's residual magnitude alone is unusable — it smears to ~the slack size
    on the taut cables too.
    """
    def __init__(self, anchors: np.ndarray):
        self.anchors = np.asarray(anchors, dtype=float)
        self.num_cables = len(self.anchors)

    def inverse_kinematics(self, pos: np.ndarray) -> np.ndarray:
        """Nominal Euclidean distance from each anchor to the payload."""
        diffs = self.anchors - pos
        return np.linalg.norm(diffs, axis=1)

    def compute_commanded_lengths(self, pos: np.ndarray) -> np.ndarray:
        """Direct 1:1 mapping to geometric lengths."""
        return self.inverse_kinematics(pos)

    def anchor_unit_vectors(self, pos: np.ndarray) -> np.ndarray:
        """Unit vectors u_i = (a_i - p)/||a_i - p|| pointing from payload to anchors."""
        d = self.anchors - pos
        c = np.linalg.norm(d, axis=1)
        c = np.maximum(c, 1e-9)
        return d / c[:, None]

    def cable_tensions(self, pos: np.ndarray, lengths: np.ndarray, EA: float) -> np.ndarray:
        """Elastic cable tensions T_i = EA * max(C_i - L_i, 0) / L_i at a position.

        T_i == 0 means the cable is slack (the measured length exceeds the
        straight-line distance to the anchor), which is the observable sign that
        the payload is hanging from fewer than all cables — the FK loses
        observability. Used as the workspace-boundary slack indicator.
        """
        lengths = np.asarray(lengths, dtype=float)
        pos = np.asarray(pos, dtype=float)
        d = self.anchors - pos
        c = np.linalg.norm(d, axis=1)
        c = np.maximum(c, 1e-9)
        stretch = c - lengths
        return EA * np.maximum(stretch, 0.0) / np.maximum(lengths, 1e-9)

    def trilateration(self, lengths, P_init, idx=None):
        """
        Least-squares trilateration: min_P sum_i (||a_i - P|| - L_i)^2 over the
        anchors in `idx` (default: all). Pure geometry — no mass, no tension, no
        equilibrium assumption. Gauss-Newton; needs a rough seed only.
        """
        lengths = np.asarray(lengths, dtype=float)
        if idx is None:
            idx = list(range(self.num_cables))
        A = self.anchors[idx]
        L = lengths
        P = np.array(P_init, dtype=float)
        for _ in range(50):
            d = A - P
            C = np.linalg.norm(d, axis=1)
            C = np.maximum(C, 1e-9)
            u = d / C[:, None]          # (n,3) unit vectors from payload to anchors
            r = C - L                   # (n,) residuals
            J = -u                      # dr_i/dP = -u_i
            JtJ = J.T @ J
            Jtr = J.T @ r
            try:
                dP = np.linalg.solve(JtJ, -Jtr)
            except np.linalg.LinAlgError:
                break
            if not np.all(np.isfinite(dP)):
                break
            P = P + dP
            if np.linalg.norm(dP) < 1e-9:
                break
        return P

    def two_cable_equilibrium(self, i, j, lengths):
        """Static equilibrium of a payload hanging from two taut cables i, j.

        The two cable tensions' horizontal components cancel, so the payload's
        horizontal projection lies on the line through anchors i and j; the two
        lengths then fix it uniquely (the payload hangs below the anchors).
        Returns P, or None if the lengths cannot span the anchor separation
        (the pair is not actually taut).
        """
        ai = self.anchors[i]
        aj = self.anchors[j]
        Li = float(lengths[i])
        Lj = float(lengths[j])
        dh = aj[:2] - ai[:2]
        d = float(np.linalg.norm(dh))
        if d < 1e-9:
            return None
        uhat = dh / d
        dz = float(aj[2] - ai[2])

        # Unknowns: t = signed horizontal distance from ai toward aj; z = height.
        #   t^2 + (z - ai_z)^2 = Li^2 ; (d - t)^2 + (aj_z - z)^2 = Lj^2
        # Subtract -> linear relation d*t + dz*z = B.
        B = (Li * Li - Lj * Lj + d * d + aj[2] * aj[2] - ai[2] * ai[2]) / 2.0

        if abs(dz) < 1e-9:
            t = B / d
            r2 = Li * Li - t * t
            if r2 < 0.0:
                return None
            z = ai[2] - np.sqrt(r2)
        else:
            k = B / dz
            A = 1.0 + (d / dz) ** 2
            Bc = -2.0 * (k - ai[2]) * (d / dz)
            Cc = (k - ai[2]) ** 2 - Li * Li
            disc = Bc * Bc - 4.0 * A * Cc
            if disc < 0.0:
                return None
            sq = np.sqrt(disc)
            t1 = (-Bc + sq) / (2.0 * A)
            t2 = (-Bc - sq) / (2.0 * A)
            z1 = (B - d * t1) / dz
            z2 = (B - d * t2) / dz
            if z1 <= z2:
                t, z = t1, z1
            else:
                t, z = t2, z2

        P = ai.copy()
        P[0] += t * uhat[0]
        P[1] += t * uhat[1]
        P[2] = z
        return P

    def forward_kinematics(self, lengths, P_init, slack_threshold=0.10):
        """Single FK: cascade keyed by the number of taut cables.

        0 slack: the leave-one-out fit nearest the previous estimate has a
        consistent excluded residual -> 4-cable least-squares.
        1 slack: that nearest fit excludes a cable whose residual is slack
        (positive, above threshold) -> use the 3-cable fit.
        2+ slack: the nearest fit's excluded cable is over-tight (no taut
        3-cable subset stayed near the estimate) -> try each taut pair's static
        equilibrium, then a single hanging cable, then unconverged.

        Returns (P, converged, n_taut).
        """
        lengths = np.asarray(lengths, dtype=float)
        P_init = np.asarray(P_init, dtype=float)
        n = self.num_cables

        # Level 1: leave-one-out. The taut subset triangulates nearest the
        # previous estimate (the payload moves little per tick); a subset
        # containing a slack cable is dragged away from it.
        poses = [np.zeros(3) for _ in range(n)]
        residuals = np.empty(n)
        dists = np.empty(n)
        for excl in range(n):
            keep = [i for i in range(n) if i != excl]
            P = self.trilateration(lengths[keep], P_init, idx=keep)
            poses[excl] = P
            residuals[excl] = lengths[excl] - float(
                np.linalg.norm(self.anchors[excl] - P))
            dists[excl] = float(np.linalg.norm(P - P_init))

        j = int(np.argmin(dists))

        if residuals[j] > slack_threshold:
            # 1 slack: the nearest fit excludes the slack cable -> 3 taut.
            return poses[j], True, n - 1

        if residuals[j] < -slack_threshold:
            # The nearest fit's excluded cable is OVER-TIGHT: no taut 3-cable
            # subset stayed near the previous estimate -> 2+ slack.
            # NOTE: reliable 2-slack detection needs RANSAC / a temporal prior
            # (on the to-do list); this over-tight trigger is a best-effort.
            P, n_taut = self._two_cable_cascade(lengths, slack_threshold)
            if P is not None:
                return P, True, n_taut
            P, n_taut = self._one_cable_cascade(lengths, slack_threshold)
            if P is not None:
                return P, True, n_taut
            return P_init.copy(), False, 0

        # 0 slack: the nearest fit's excluded cable is consistent -> all taut.
        return self.trilateration(lengths, P_init), True, n

    def _two_cable_cascade(self, lengths, slack_threshold):
        """Try each taut pair's static equilibrium; the other two cables must
        read slack. Returns (P, n_taut) or (None, 0)."""
        n = self.num_cables
        for i in range(n):
            for j in range(i + 1, n):
                P = self.two_cable_equilibrium(i, j, lengths)
                if P is None:
                    continue
                others = [k for k in range(n) if k != i and k != j]
                if all(lengths[k] - float(np.linalg.norm(self.anchors[k] - P))
                       > slack_threshold for k in others):
                    return P, 2
        return None, 0

    def _one_cable_cascade(self, lengths, slack_threshold):
        """Try each single taut cable (payload hangs straight down); the other
        three must read slack. Returns (P, n_taut) or (None, 0)."""
        n = self.num_cables
        for i in range(n):
            P = self.anchors[i].copy()
            P[2] -= float(lengths[i])
            others = [k for k in range(n) if k != i]
            if all(lengths[k] - float(np.linalg.norm(self.anchors[k] - P))
                   > slack_threshold for k in others):
                return P, 1
        return None, 0
