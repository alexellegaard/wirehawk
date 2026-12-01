import numpy as np


class CDPRKinematics:
    """
    Geometric inverse kinematics + a single forward-kinematics cascade for an
    N-cable CDPR. The controller consumes free-span cable lengths (anchor/pulley
    -> TCP, in metres) — the raw-encoder -> free-span conversion lives in the
    bridge, not here.

    IK is pure geometry (L_i = ||a_i - p||). FK is ONE solver
    (`forward_kinematics`) that predicts the pose with a temporal prior, then
    selects among EVERY taut-count hypothesis (4 / 3 / 2 / 1 cables) by proximity
    to that prediction — the winning hypothesis IS the taut count:
      * 4 taut -> least-squares trilateration over all four.
      * 3 taut -> exact trilateration of the three (the excluded cable is slack).
      * 2 taut -> two-cable static equilibrium (payload hangs in the vertical
        plane of the pair).
      * 1 taut -> hangs straight down from that anchor.
    No mass, no tension, no force balance for 3+ cables — the only force
    assumption is the 2-/1-cable cases, where lengths alone under-determine
    the pose.

    Slack detection is a temporal prior, NOT residual magnitude: the prior
    P_pred = P_prev + (P_prev - P_prev2) predicts where the payload is (it moves
    little per tick), the correct hypothesis triangulates near it, and a
    slack-contaminated hypothesis is dragged away from it. A residual threshold
    is used only as a physical validity gate: no cable may be in compression
    (residual < -threshold), which rejects spurious low-order hypotheses.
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

    def leave_one_out_residuals(self, lengths, P_init):
        """For each cable, fit the other three and report the excluded cable's
        residual r_j = L_j - ||a_j - P|| (positive = slack). This concentrates
        a slack cable's excess length on ITS residual (unlike the 4-cable LS,
        which smears it), so it is the clean diagnostic for which cable is
        loose. Used for telemetry, not for the FK selection.
        """
        n = self.num_cables
        lengths = np.asarray(lengths, dtype=float)
        P_init = np.asarray(P_init, dtype=float)
        r = np.empty(n)
        for excl in range(n):
            keep = [i for i in range(n) if i != excl]
            P = self.trilateration(lengths[keep], P_init, idx=keep)
            r[excl] = lengths[excl] - float(np.linalg.norm(self.anchors[excl] - P))
        return r

    def forward_kinematics(self, lengths, P_prev, P_prev2, slack_threshold=0.10):
        """Single FK: select the best pose among all taut-count hypotheses by
        proximity to a temporal prior.

        The prior is a linear one-tick extrapolation of the last two estimates,
        P_pred = P_prev + (P_prev - P_prev2). Every candidate pose is generated
        (4-cable LS, four 3-cable fits, six 2-cable equilibria, four 1-cable
        hang-downs), seeded from P_pred, and the one CLOSEST to P_pred wins.
        Near-ties (within 1 mm) prefer the higher-taut (fuller) model.

        The prediction discriminates which cable(s) are slack — the correct
        hypothesis triangulates near it, a slack-contaminated one is dragged
        away. A residual threshold is still needed, but only as a physical
        validity gate: a hanging payload can never have a cable in COMPRESSION
        (residual below -threshold), so any candidate that requires one is
        rejected. This rejects the spurious low-order hypotheses (a 2-cable
        equilibrium that happens to sit near a bad prior but over-stretches a
        third cable) that the prediction alone would wrongly pick.

        Returns (P, converged, n_taut, taut_mask) — taut_mask is a bool array
        naming which cables the winning hypothesis treats as taut.
        """
        lengths = np.asarray(lengths, dtype=float)
        P_prev = np.asarray(P_prev, dtype=float)
        P_prev2 = np.asarray(P_prev2, dtype=float)
        n = self.num_cables

        # Temporal prior: damped one-tick extrapolation (dt cancels). alpha < 1
        # smooths the prior so a noisy velocity estimate during the settling
        # transient doesn't make the FK bounce between hypotheses.
        P_pred = P_prev + 0.5 * (P_prev - P_prev2)

        # Candidates ordered 4 -> 3 -> 2 -> 1 taut, so a near-tie prefers the
        # fullest (most-taut) model. Each carries a taut-mask naming WHICH cables
        # its hypothesis treats as taut (the complement are slack).
        cands = [(self.trilateration(lengths, P_pred), n, np.ones(n, dtype=bool))]
        for excl in range(n):
            keep = [i for i in range(n) if i != excl]
            mask = np.ones(n, dtype=bool)
            mask[excl] = False
            cands.append((self.trilateration(lengths[keep], P_pred, idx=keep), n - 1, mask))
        for i in range(n):
            for j in range(i + 1, n):
                P = self.two_cable_equilibrium(i, j, lengths)
                if P is not None:
                    mask = np.zeros(n, dtype=bool)
                    mask[i] = mask[j] = True
                    cands.append((P, 2, mask))
        for i in range(n):
            P = self.anchors[i].copy()
            P[2] -= float(lengths[i])
            mask = np.zeros(n, dtype=bool)
            mask[i] = True
            cands.append((P, 1, mask))

        best_P = None
        best_d = np.inf
        best_n = -1
        best_mask = np.zeros(n, dtype=bool)
        for P, n_taut, mask in cands:
            r = lengths - np.linalg.norm(self.anchors - P, axis=1)
            if np.min(r) < -slack_threshold:
                continue  # a cable would be in compression -> physically impossible
            d = float(np.linalg.norm(P - P_pred))
            if d < best_d - 1e-3 or (d <= best_d + 1e-3 and n_taut > best_n):
                best_P, best_d, best_n, best_mask = P, d, n_taut, mask

        if best_P is None:
            # No physically valid candidate -> lengths are inconsistent garbage.
            return P_pred.copy(), False, 0, np.zeros(n, dtype=bool)

        return best_P, True, best_n, best_mask
