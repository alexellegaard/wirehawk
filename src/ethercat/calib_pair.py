#!/usr/bin/env python3
"""Measure one mast-pair distance by pulling two tied cables taut.

Runs `a6_calib` (the C EtherCAT tool) to wind one winch in until the cable is
taut (torque threshold), then converts the two raw encoder positions to
free-span metres with the SAME spool model the bridge uses, so the calibration
is self-consistent with the runtime (scale errors cancel). Appends the result to
a JSON file, so an interrupted run never loses a completed pair.

Run once per pair (6 pairs: 1-2, 2-3, 3-4, 4-1, 1-3, 2-4). The operator ties
the two rope ends together, runs this, then unties and moves to the next pair.

Bare python3 + pyyaml only (no numpy). Stdlib re-implementation of the scalar
spool-model functions, kept in sync with wirehawk_spool/spool_model.py.
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys

try:
    import yaml
except ImportError:
    yaml = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WIREHAWK_ROOT = os.path.dirname(os.path.dirname(SCRIPT_DIR))  # ~/wirehawk, resolves correctly even as root


# ---- stdlib spool model (scalar functions mirror spool_model.py) ------------
def _circ(spec, layer):
    d = spec["core_d_m"] + (2 * layer - 1) * spec["rope_d_m"]
    return math.pi * d


def _turns_to_wound(turns, spec):
    rem = turns
    wound = 0.0
    for layer in range(1, spec["max_layers"] + 1):
        c = _circ(spec, layer)
        if rem <= spec["turns_per_layer"] + 1e-12:
            wound += max(0.0, rem) * c
            return wound
        wound += spec["turns_per_layer"] * c
        rem -= spec["turns_per_layer"]
    raise ValueError(f"{turns:.3f} turns exceeds spool capacity")


def counts_to_length(counts, spec):
    turns = counts / (spec["counts_per_rev"] * spec["gear_ratio"])
    return spec["total_m"] - _turns_to_wound(turns, spec)


def length_to_counts(length_m, spec):
    wound = spec["total_m"] - length_m
    rem = wound
    turns = 0.0
    for layer in range(1, spec["max_layers"] + 1):
        if rem <= 1e-12:
            break
        c = _circ(spec, layer)
        length = min(rem, spec["turns_per_layer"] * c)
        turns += length / c
        rem -= length
    return int(round(turns * spec["counts_per_rev"] * spec["gear_ratio"]))


def free_span_m(raw, zero, direction, mast_run, spec):
    """Bridge conversion: raw 0x6064 -> free-span metres (anchor/pulley -> rope end)."""
    total_counts = int((raw - zero) * direction) + length_to_counts(mast_run, spec)
    return counts_to_length(total_counts, spec) - mast_run


def load_spec(yaml_path):
    if yaml is None:
        sys.exit("pyyaml not installed: pip install pyyaml")
    data = yaml.safe_load(open(yaml_path).read())
    p = data["ethercat_bridge"]["ros__parameters"]
    spec = {
        "total_m": float(p["spool_total_m"]),
        "core_d_m": float(p["spool_core_d_m"]),
        "rope_d_m": float(p["spool_rope_d_m"]),
        "turns_per_layer": int(p["spool_turns_per_layer"]),
        "max_layers": int(p["spool_max_layers"]),
        "counts_per_rev": int(p["counts_per_rev"]),
        "gear_ratio": float(p["gear_ratio"]),
    }
    return spec, float(p["mast_run"]), list(p["zero_ticks"]), list(p["direction"])


PAIRS = {
    "1-2": (1, 2), "2-3": (2, 3), "3-4": (3, 4),
    "4-1": (4, 1), "1-3": (1, 3), "2-4": (2, 4),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pair", required=True, choices=sorted(PAIRS), help="mast pair, e.g. 1-2")
    ap.add_argument("--torque", type=int, default=100, help="|torque_actual| threshold (0.1%% rated; 1000=100%%)")
    ap.add_argument("--speed", type=int, default=100, help="wind-in step [counts/cycle] (pre-tension default 100)")
    ap.add_argument("--pull", type=int, default=0, help="which mast pulls (0 = lower mast number)")
    ap.add_argument("--flip", action="store_true", help="flip the wind-in direction (if the cable slackens instead of tensioning)")
    ap.add_argument("--ifname", default="eth0", help="EtherCAT interface")
    ap.add_argument("--yaml", default=os.path.join(
        WIREHAWK_ROOT, "src/wirehawk_ethercat_bridge/config/ethercat_bridge.yaml"))
    ap.add_argument("--results", default=os.path.join(SCRIPT_DIR, "mast_calib_results.json"))
    ap.add_argument("--a6-calib", default=os.path.join(SCRIPT_DIR, "a6_calib"))
    args = ap.parse_args()

    if os.geteuid() != 0:
        sys.exit(f"run this with sudo (the EtherCAT tool needs root):  sudo python3 calib_pair.py --pair {args.pair}")

    a, b = PAIRS[args.pair]
    pull = args.pull if args.pull else min(a, b)
    windin_dir = 1 if args.flip else -1

    if not os.path.exists(args.a6_calib):
        sys.exit(f"a6_calib not found at {args.a6_calib} — build it first (make -C src/ethercat)")

    print(f"Pair {args.pair}: tie mast {a} and mast {b} rope ends together, then pull mast {pull} "
          f"until |torque|>={args.torque}.")

    cmd = [args.a6_calib, args.ifname, str(a), str(b),
           str(args.torque), str(args.speed), str(pull), str(windin_dir)]
    print("running:", " ".join(cmd))
    # Let a6_calib own Ctrl+C: ignore SIGINT here while it runs, so the key goes
    # to a6_calib alone (it releases the hold and exits cleanly) instead of
    # killing this wrapper and SIGKILLing the tool mid-shutdown.
    # Stream its output line-by-line so the RESULT appears the moment the torque
    # limit is hit (while the tool then holds), not only after it exits.
    prev_sigint = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        output = []
        assert proc.stdout is not None   # stdout=PIPE guarantees this
        for ln in proc.stdout:
            print(ln, end="", flush=True)
            output.append(ln)
        proc.wait()
    finally:
        signal.signal(signal.SIGINT, prev_sigint)
    out = "".join(output)

    line = None
    for ln in out.splitlines():
        if ln.startswith("RESULT "):
            line = ln
    if line is None:
        sys.exit("a6_calib failed (no RESULT line) — see output above.")

    _, sa, ra, sb, rb, ta, tb = line.split()
    sa, sb = int(sa), int(sb)
    rawA, rawB = int(ra), int(rb)

    spec, mast_run, zeros, dirs = load_spec(args.yaml)
    # slave index = mast#-1, so mast N -> arrays[N-1]
    la = free_span_m(rawA, zeros[sa - 1], dirs[sa - 1], mast_run, spec)
    lb = free_span_m(rawB, zeros[sb - 1], dirs[sb - 1], mast_run, spec)
    dist = la + lb

    print(f"\n  mast {sa}: ticks={rawA}  free_span={la:.4f} m")
    print(f"  mast {sb}: ticks={rawB}  free_span={lb:.4f} m")
    print(f"  TOTAL {args.pair} distance = {dist:.4f} m")

    # persist (load-modify-save; the file survives a crash of any earlier pair)
    results = {}
    if os.path.exists(args.results):
        with open(args.results) as f:
            try:
                results = json.load(f)
            except (json.JSONDecodeError, ValueError):
                results = {}
    results.setdefault("pairs", {})[args.pair] = {
        "ticks": [rawA, rawB],
        "free_span_m": [round(la, 4), round(lb, 4)],
        "distance_m": round(dist, 4),
    }
    with open(args.results, "w") as f:
        json.dump(results, f, indent=2)
    print(f"  saved to {args.results}")


if __name__ == "__main__":
    main()
