#!/usr/bin/env python3
"""Jog one winch from the laptop: extend or retract its cable by metres or counts.

Thin wrapper over the C tools a6_encoder (reads the current 0x6064 position in
Safe-OP) and a6_jog (moves one drive). For --meters it reads the current
position, converts the free-span change to raw encoder counts with the SAME
spool model the bridge uses, then jogs that many counts.

Examples:
  python3 jog.py --motor 2 --dir out --meters 0.5   # pay out ~0.5 m of cable
  python3 jog.py --motor 2 --dir in  --meters 0.3   # wind in ~0.3 m
  python3 jog.py --motor 3 --dir out --counts 50000 # move 50000 raw counts

Bare python3 + pyyaml (no numpy). Spool functions mirror wirehawk_spool/spool_model.py.
"""
import argparse
import math
import os
import re
import subprocess
import sys

try:
    import yaml
except ImportError:
    yaml = None

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
WIREHAWK_ROOT = os.path.dirname(os.path.dirname(SCRIPT_DIR))  # ~/wirehawk, resolves correctly even as root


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


def read_raw(encoder_tool, ifname, motor):
    """Run a6_encoder and return motor's 0x6064 raw position."""
    proc = subprocess.run([encoder_tool, ifname], capture_output=True, text=True)
    positions = re.findall(r"pos\s+0x6064\s*=\s*(-?\d+)\s+counts", proc.stdout)
    if len(positions) < motor:
        sys.exit(f"couldn't read position of motor {motor} from a6_encoder output:\n{proc.stdout}")
    return int(positions[motor - 1])


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--motor", type=int, required=True, help="motor 1..4 (slave = mast#)")
    ap.add_argument("--dir", required=True, choices=["in", "out"], help="in = retract, out = extend")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--meters", type=float, help="distance to move [m]")
    g.add_argument("--counts", type=int, help="raw encoder counts to move")
    ap.add_argument("--speed", type=int, default=500, help="jog rate [counts/cycle], default 500")
    ap.add_argument("--ifname", default="eth0")
    ap.add_argument("--yaml", default=os.path.join(
        WIREHAWK_ROOT, "src/wirehawk_ethercat_bridge/config/ethercat_bridge.yaml"))
    ap.add_argument("--a6-jog", default=os.path.join(SCRIPT_DIR, "a6_jog"))
    ap.add_argument("--a6-encoder", default=os.path.join(SCRIPT_DIR, "a6_encoder"))
    args = ap.parse_args()

    if os.geteuid() != 0:
        sys.exit(f"run this with sudo (the EtherCAT tool needs root):  sudo python3 jog.py --motor {args.motor} --dir {args.dir} ...")

    if not 1 <= args.motor <= 4:
        sys.exit("--motor must be 1..4")
    dir_val = 1 if args.dir == "out" else -1  # +1 extend (raw up), -1 retract (raw down)
    label = "extend" if args.dir == "out" else "retract"

    if args.counts is not None:
        amount = args.counts
        print(f"{label} motor {args.motor} by {amount} counts (speed {args.speed})")
    else:
        spec, mast_run, zeros, dirs = load_spec(args.yaml)
        raw = read_raw(args.a6_encoder, args.ifname, args.motor)
        L = free_span_m(raw, zeros[args.motor - 1], dirs[args.motor - 1], mast_run, spec)
        target_L = L + args.meters if args.dir == "out" else L - args.meters
        if target_L < 0:
            sys.exit(f"that would wind past the zero point (current free-span {L:.3f} m)")
        amount = abs(length_to_counts(target_L + mast_run, spec) - length_to_counts(L + mast_run, spec))
        print(f"{label} motor {args.motor} by {args.meters:.3f} m "
              f"(free-span {L:.3f} -> {target_L:.3f} m, {amount} counts, speed {args.speed})")

    cmd = [args.a6_jog, args.ifname, str(args.motor), str(dir_val), str(amount), str(args.speed)]
    print("running:", " ".join(cmd))
    proc = subprocess.run(cmd, capture_output=True, text=True)
    print(proc.stdout, end="")
    if proc.stderr.strip():
        print(proc.stderr, end="", file=sys.stderr)


if __name__ == "__main__":
    main()
