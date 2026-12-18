# CST first-launch / bench checklist

Check these IN ORDER before trusting anything moves. The bridge is a torque-mode
(CST) impedance controller now, not a position (CSP) interpolator.

## 1. PDO remap actually took (critical)

Look at the RT log right after `mapped O=... I=... bytes`:

- ✅ `mapped O=4 I=28 bytes` — the RxPDO remap to `[0x6040 + 0x6071]` worked.
- ❌ `WARNING PDO sizes don't match (O ... vs 4, ...)` — SOEM read the PDO from
  the ESI, not the slave; the remap didn't take. **Do not proceed.** Fall back to
  the ESI's `0x1702` mapping and fix the RxPDO struct to its real layout.

## 2. Mode and clamp took

RT log should print, once per slave:

```
RT: slave N CST mode (0x6060=10) OK
RT: slave N torque limit 0x60E0/0x60E1 = <max_torque>
```

## 3. Zero-torque on enable — expect a free motor

In CST, "operation enabled" with no command = **zero torque, motor free** (not a
position hold like CSP). The bridge commands torque only after the control node
sends a `cmd/motors` (target + gravity). If the TCP is suspended at enable it
will sag until the first command — keep the `hold_until_feedback` window short.

## 4. Friction measurement (before tuning)

In **CSP** (or any mode where `0x6077` is a real load reading), command a slow
constant-speed wind per motor, read `|0x6077|` during the coast = friction. Do it
in both directions, 2–3 speeds → `τ_coulomb·sign + τ_viscous·ω`. Fill in
`friction_coulomb` / `friction_viscous` in `ethercat_bridge.yaml`.

## 5. Tune the impedance (start at zero, raise slowly)

All of `impedance_stiffness`, `impedance_damping`, `friction_*` start at 0 → the
bridge commands zero torque (safe no-op). Bring up:

1. `friction_*` first (from step 4) — removes the dead-zone.
2. `impedance_damping` (c) — this is ALSO the pre-tension speed limiter
   (wind-in speed ≈ `gravity_torque / c`). Tune it high enough that the initial
   tautening is a slow wind, not a whip.
3. `impedance_stiffness` (k) last, raising slowly — this is the spring.

## 6. Watchdogs to expect

- **Deflection** (`max_deflection`, `|target−actual|`): trips if the spring is
  over-stretched (over-load). Set it ~ a few cm of cable; don't be surprised if
  it trips while you're still tuning.
- **Speed** (`max_speed`): trips if a slack cable + torque spins the motor up.
- Both latch until bridge restart.

## 7. Gravity compensation

Sent by the control node in `MotorCommand.gravity_torque`. All-zeros = off
(the GUI toggle). The first cut uses a NOMINAL drum radius (core + rope/2), so
the delivered tension is under-delivered at larger windings (safe direction —
the TCP sags rather than over-tensions). Refine the radius later if needed.
