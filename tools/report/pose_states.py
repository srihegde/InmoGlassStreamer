"""Tracker state shares and tracking time per phone run folder, from poses.csv and stream-index.csv.

Usage (from the repository root):
    tools/replay/.venv/bin/python tools/report/pose_states.py <run_dir> [<run_dir> ...] [--out states.jsonl]

Prints one JSON object per run folder (JSON Lines). A run with no tracker (stream poses, Record only) has no
poses and reports tracked = 0.
"""
import argparse
import collections
import csv
import json
from pathlib import Path


def analyse(d: Path) -> dict:
    with open(d / "poses.csv") as f:
        rows = list(csv.DictReader(f))
    with open(d / "stream-index.csv") as f:
        recv = sum(1 for r in csv.DictReader(f) if r["type"] == "3")
    c = collections.Counter(r["state"] for r in rows)
    n = len(rows)
    tm = sorted(float(r["trackMs"]) for r in rows if r["trackMs"])
    maps = sorted({r["mapId"] for r in rows if r["mapId"] not in ("", None)})
    return {"run": d.name, "framesReceived": recv, "tracked": n, "states": dict(c), "mapIds": maps,
            "TRACKING_pct_of_tracked": round(100 * c["TRACKING"] / n, 1) if n else None,
            "TRACKING_pct_of_received": round(100 * c["TRACKING"] / recv, 1) if n and recv else None,
            "trackMs_mean": round(sum(tm) / len(tm), 1) if tm else None,
            "trackMs_p95": round(tm[int(.95 * len(tm))], 1) if tm else None}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("runs", nargs="+", type=Path, help="phone run folders (runs/<runId>/)")
    ap.add_argument("--out", type=Path, help="also write the JSON Lines to this file")
    a = ap.parse_args(argv)
    lines = [json.dumps(analyse(d)) for d in a.runs]
    print("\n".join(lines))
    if a.out:
        a.out.write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
