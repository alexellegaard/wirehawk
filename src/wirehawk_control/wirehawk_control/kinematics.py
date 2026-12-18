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

    def gravity_tensions(self, pos: np.ndarray, mass: float, tension_floor: float = 0.0) -> np.ndarray:
        """Cable tensions [N] that balance the payload weight at `pos`, all positive.

        Solves A @ T = -m*g (force balance: cables pull UP against the downward
        weight) with the least-norm solution, then adds the minimum null-space
        bias so every tension is >= tension_floor (cables are tension-only).

        A = [u_1 .. u_N] (3 x N), u_i = unit vector payload->anchor. The null
        space of A is 1-D (N cables, 3 force equations); its basis vector is the
        last right-singular vector. The bias lifts the least-tension cable to the
        floor without changing the net force.

        Returns the least-internal-tension distribution. If the pose is outside
        the wrench-feasible region no all-positive solution exists and the
        min-norm (possibly negative) result is returned — caller should treat it
        as infeasible.
        """
        A = self.anchor_unit_vectors(pos).T   # 3 x N
        F = np.array([0.0, 0.0, mass * 9.81])   # upward force the cables must supply
        T_mn, *_ = np.linalg.lstsq(A, F, rcond=None)
        if np.all(T_mn >= tension_floor):
            return T_mn
        # Null-space basis + minimum bias lifting the least-tension cable to the floor.
        _, _, Vt = np.linalg.svd(A)
        N = Vt[-1]                       # null-space direction (N-vector)
        with np.errstate(divide='ignore', invalid='ignore'):
            r = (tension_floor - T_mn) / N
        lo = np.max(r[N > 1e-9]) if np.any(N > 1e-9) else -np.inf
        hi = np.min(r[N < -1e-9]) if np.any(N < -1e-9) else np.inf
        lam = lo if lo <= hi else 0.0    # infeasible -> keep min-norm
        return T_mn + lam * N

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
            JtJ = J.T @ J + 1e-3 * np.eye(3)
            Jtr = J.T @ r
            try:
                dP = np.linalg.solve(JtJ, -Jtr)
            except np.linalg.LinAlgError:
                break
            if not np.all(np.isfinite(dP)) or float(np.linalg.norm(dP)) > 100.0:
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

    def forward_kinematics(self, lengths, P_prev, P_prev2, slack_threshold=0.02,
                           prev_n_taut=None, prev_taut_mask=None):
        """Single FK: detect the taut-cable set and reconstruct the pose.

        Fast path:
          1. 4-cable least squares. If the four lengths are mutually consistent
             (residual norm <= slack_threshold) all four cables are taut.
          2. Otherwise one cable is slack. A loose cable's excess length shows up
             as a characteristic residual *pattern* of the 4-cable LS — column k
             of the residual Jacobian — so solve `S @ delta = r` for the per-cable
             slack vector, take argmax(delta) as the loose cable, and
             re-triangulate from the other three.
        Fallback (2+ cables slack): 2-cable static equilibria and 1-cable
        hang-downs, selected by proximity to the temporal prior with a
        compression gate.
        """
        lengths = np.asarray(lengths, dtype=float)
        P_prev = np.asarray(P_prev, dtype=float)
        P_prev2 = np.asarray(P_prev2, dtype=float)
        n = self.num_cables

        # Temporal prior is only a SEED here (not the selection criterion), so it
        # cannot self-reinforce a wrong "all taut" state the way the old
        # proximity-to-prior selection did.
        P_pred = P_prev + 0.5 * (P_prev - P_prev2)

        # 1. 4-cable LS — consistent lengths => all taut.
        P4 = self.trilateration(lengths, P_pred)
        r4 = lengths - np.linalg.norm(self.anchors - P4, axis=1)
        # Hysteresis: once slack is detected, require a stronger consistency signal
        # to declare "all taut" again — prevents 4<->3 flicker when the residual
        # norm hovers at the threshold.
        thr = slack_threshold * 0.5 if (prev_n_taut is not None and prev_n_taut < n) else slack_threshold
        if float(np.linalg.norm(r4)) <= thr:
            return P4, True, n, np.ones(n, dtype=bool)

        # 2. Single slack: solve for the per-cable slack vector.
        S = self._slack_jacobian(lengths, P_pred)
        try:
            delta = np.linalg.solve(S, r4)
        except np.linalg.LinAlgError:
            delta = np.zeros(n)
        k = int(np.argmax(delta))
        # Sticky cable identity: keep the previous single slack cable unless the
        # new argmax is clearly (2x) slacker — stops the 2<->3 dipole flip from
        # oscillating the TCP for marginal slack.
        if prev_taut_mask is not None and prev_n_taut == n - 1:
            prev_slack = np.where(~prev_taut_mask)[0]
            if prev_slack.size == 1:
                x = int(prev_slack[0])
                if x != k and delta[x] > 0.0 and delta[k] < 2.0 * delta[x]:
                    k = x
        keep = [i for i in range(n) if i != k]
        P3 = self.trilateration(lengths[keep], P_pred, idx=keep)
        mask = np.ones(n, dtype=bool)
        mask[k] = False
        r3 = lengths - np.linalg.norm(self.anchors - P3, axis=1)
        if float(np.linalg.norm(r3[mask])) <= slack_threshold:
            return P3, True, n - 1, mask

        # 3. Fallback: 2-cable equilibria + 1-cable hang-downs (2+ cables slack).
        cands = []
        for i in range(n):
            for j in range(i + 1, n):
                P = self.two_cable_equilibrium(i, j, lengths)
                if P is not None:
                    m = np.zeros(n, dtype=bool)
                    m[i] = m[j] = True
                    cands.append((P, 2, m))
        for i in range(n):
            P = self.anchors[i].copy()
            P[2] -= float(lengths[i])
            m = np.zeros(n, dtype=bool)
            m[i] = True
            cands.append((P, 1, m))
        best_P, best_d, best_n, best_mask = None, np.inf, -1, np.zeros(n, dtype=bool)
        for P, n_taut, m in cands:
            r = lengths - np.linalg.norm(self.anchors - P, axis=1)
            if np.min(r) < -slack_threshold:
                continue  # a cable would be in compression -> physically impossible
            d = float(np.linalg.norm(P - P_pred))
            if d < best_d - 1e-3 or (d <= best_d + 1e-3 and n_taut > best_n):
                best_P, best_d, best_n, best_mask = P, d, n_taut, m
        if best_P is None:
            return P_pred.copy(), False, 0, np.zeros(n, dtype=bool)
        return best_P, True, best_n, best_mask

    def trilateration_2d(self, lengths, P_init, z_locked, idx=None):
        """2D least-squares trilateration with z fixed at z_locked.

        min_{x,y} sum_i (||a_i - (x,y,z_locked)|| - L_i)^2. Gauss-Newton over the
        two horizontal DOF only — z never moves, so there is no vertical mirror
        and no z-amplification. Needs only a rough horizontal seed.
        """
        lengths = np.asarray(lengths, dtype=float)
        if idx is None:
            idx = list(range(self.num_cables))
        A = self.anchors[idx]
        L = lengths
        x, y = float(P_init[0]), float(P_init[1])
        z = float(z_locked)
        for _ in range(50):
            P = np.array([x, y, z], dtype=float)
            d = A - P
            C = np.linalg.norm(d, axis=1)
            C = np.maximum(C, 1e-9)
            u = d / C[:, None]
            r = C - L
            J = -u[:, :2]                       # dr_i/d(x,y) = -u_i (horizontal only)
            JtJ = J.T @ J + 1e-3 * np.eye(2)
            Jtr = J.T @ r
            try:
                dP = np.linalg.solve(JtJ, -Jtr)
            except np.linalg.LinAlgError:
                break
            if not np.all(np.isfinite(dP)) or float(np.linalg.norm(dP)) > 100.0:
                break
            x += dP[0]
            y += dP[1]
            if float(np.linalg.norm(dP)) < 1e-9:
                break
        return np.array([x, y, z], dtype=float)

    def forward_kinematics_2d(self, lengths, z_locked, P_prev, P_prev2,
                              slack_threshold=0.02, prev_n_taut=None,
                              prev_taut_mask=None):
        """2D FK: z fixed at z_locked; estimate only (x, y).

        Fast path: 4-cable 2D LS (mutually consistent -> all taut). Otherwise one
        cable is slack — re-fit each 3-cable subset in 2D and keep the one whose
        kept-cable residual is consistent and closest to the prior. No 2/1-cable
        equilibria (severe multi-slack -> unconverged, hold).
        """
        lengths = np.asarray(lengths, dtype=float)
        P_prev = np.asarray(P_prev, dtype=float)
        P_prev2 = np.asarray(P_prev2, dtype=float)
        n = self.num_cables
        P_pred = P_prev + 0.5 * (P_prev - P_prev2)
        P_pred[2] = float(z_locked)

        P4 = self.trilateration_2d(lengths, P_pred, z_locked)
        r4 = lengths - np.linalg.norm(self.anchors - P4, axis=1)
        thr = slack_threshold * 0.5 if (prev_n_taut is not None and prev_n_taut < n) else slack_threshold
        if float(np.linalg.norm(r4)) <= thr:
            return P4, True, n, np.ones(n, dtype=bool)

        best_P, best_d, best_k = None, np.inf, -1
        for k in range(n):
            keep = [i for i in range(n) if i != k]
            P3 = self.trilateration_2d(lengths[keep], P_pred, z_locked, idx=keep)
            r3 = lengths - np.linalg.norm(self.anchors - P3, axis=1)
            if float(np.linalg.norm(r3[keep])) > slack_threshold:
                continue  # kept cables not mutually consistent
            d = float(np.linalg.norm(P3[:2] - P_pred[:2]))
            if d < best_d:
                best_P, best_d, best_k = P3, d, k
        if best_P is not None:
            mask = np.ones(n, dtype=bool)
            mask[best_k] = False
            return best_P, True, n - 1, mask

        return P_pred.copy(), False, 0, np.zeros(n, dtype=bool)

    def _slack_jacobian(self, lengths, P_seed, eps=1e-3):
        """Residual Jacobian of the 4-cable LS: S[:, k] = d(residual)/d(L_k).

        Column k is the residual pattern a unit excess length on cable k produces.
        Finite difference (eps = 1 mm) around P_seed.
        """
        n = self.num_cables
        lengths = np.asarray(lengths, dtype=float)
        P4 = self.trilateration(lengths, P_seed)
        r0 = lengths - np.linalg.norm(self.anchors - P4, axis=1)
        S = np.zeros((n, n))
        for k in range(n):
            Lp = lengths.copy()
            Lp[k] += eps
            Pk = self.trilateration(Lp, P_seed)
            S[:, k] = ((Lp - np.linalg.norm(self.anchors - Pk, axis=1)) - r0) / eps
        return S
