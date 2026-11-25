"""Part A streaming KPIs for phone run folders (see tools/replay/RUN_FOLDER.md, "Part A KPIs").

Usage (from the repository root):
    tools/replay/.venv/bin/python tools/report/part_a_kpis.py <run_dir> [<run_dir> ...] [--out kpis.jsonl]

Prints one JSON object per run folder (JSON Lines). Figures that need the glasses' clock, FrameTiming or
GlassesStats (latency, RTT, bitrate, glasses load) are null for a replay from the Mac ("input": "mac"),
which has none of them.
"""
import argparse
import csv
import json
import statistics as st
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "replay"))
from streamwire import read_messages, Frame, GlassesStats, FrameTiming, ImuBatch  # noqa: E402


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p * len(v)))]


def spread(v, nd=1):
    if not v:
        return None
    return {"median": round(st.median(v), nd), "p95": round(pct(v, .95), nd), "max": round(max(v), nd)}


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def frame_rows(d: Path) -> list:
    """stream-index.csv rows of the Frame messages, in arrival order."""
    return [r for r in rows(d / "stream-index.csv") if r["type"] == "3"]


def inter_arrival_ms(fr_rows) -> list:
    """Gaps between consecutive frame arrivals on the phone, in ms."""
    ra = [int(r["phoneRecvNs"]) for r in fr_rows]
    return [(b - a) / 1e6 for a, b in zip(ra, ra[1:])]


def latency_samples(msgs, frames, fr_rows, fin) -> dict:
    """Per-frame sensor -> phone delay and its glasses-side split, in ms. Empty lists without a clock offset."""
    recv = {f.pts_us: int(r["phoneRecvNs"]) for f, r in zip(frames, fr_rows)}
    tim = {t.pts_us: t for t in msgs if isinstance(t, FrameTiming)}
    L = {k: [] for k in ("total", "camera", "encoder", "send_queue", "batch_write", "link")}
    if fin is None:
        return L
    for p, t in tim.items():
        if p not in recv:
            continue
        L["total"].append((recv[p] - (t.sensor_ns - fin)) / 1e6)
        L["camera"].append((t.arrival_ns - t.sensor_ns) / 1e6)
        L["encoder"].append((t.encode_out_ns - t.encode_in_ns) / 1e6)
        L["send_queue"].append((t.write_start_ns - t.enqueue_ns) / 1e6)
        L["batch_write"].append((t.write_end_ns - t.write_start_ns) / 1e6)
        L["link"].append((recv[p] - (t.write_end_ns - fin)) / 1e6)
    return L


def analyse(d: Path) -> dict:
    j = json.loads((d / "run.json").read_text())
    S = j["settings"]["stream"]
    with open(d / "stream.bin", "rb") as f:
        msgs = list(read_messages(f))
    frames = [m for m in msgs if isinstance(m, Frame)]
    pts = [f.pts_us for f in frames]
    span_f = (pts[-1] - pts[0]) / 1e6 if len(pts) > 1 else 0
    # A replay's frame rate is the recording's, not the phone's setting: infer it from the pts steps.
    step = [(b - a) / 1e3 for a, b in zip(pts, pts[1:])]
    fps = S["fps"] if j["input"] == "glasses" else round(1000 / st.median(step))
    period = 1000 / fps
    out = {"run": j["runId"], "input": j["input"], "source": j.get("source"),
           "stream": f'{S["width"]}x{S["height"]}/{S["fps"]}fps/{S["bitrateBps"]/1e6:g}Mbps/kf{S["keyframeIntervalMs"]}ms',
           "fps_used_for_expected": fps, "trackingMode": j["settings"].get("trackingMode"), "recordOnly": j["recordOnly"],
           "runjson_duration_s": round((j["end"]["phoneNs"] - j["start"]["phoneNs"]) / 1e9, 1),
           "pts_span_s": round(span_f, 1), "frames": len(frames),
           # A replay's own frame times are irregular (TUM), so "expected" is only given for glasses runs.
           "frames_expected": round(fps * span_f) if j["input"] == "glasses" else None,
           "delivered_pct": round(100 * len(frames) / (fps * span_f), 1) if span_f and j["input"] == "glasses" else None,
           "fps_mean": round(len(frames) / span_f, 1) if span_f else None,
           "pts_steps_over_1p5_periods": sum(1 for s in step if s > 1.5 * period),
           "pts_step_max_ms": round(max(step), 1) if step else None}
    # IMU
    imu = {}
    for m in msgs:
        if isinstance(m, ImuBatch):
            for s in m.samples:
                imu.setdefault(s.kind, []).append(s.timestamp_ns)
    out["imu"] = {}
    for k, ts in imu.items():
        ts.sort()
        sp = (ts[-1] - ts[0]) / 1e9
        out["imu"][k] = {"n": len(ts), "rate_hz": round(len(ts) / sp, 1),
                         "max_gap_ms": round(max(b - a for a, b in zip(ts, ts[1:])) / 1e6, 1),
                         "gaps_over_20ms": sum(1 for a, b in zip(ts, ts[1:]) if b - a > 20e6)}
    # link.csv (periods of about a second; the last, shorter one is left out of the rates)
    link = rows(d / "link.csv")
    full = [r for r in link if int(r["periodNs"]) > 5e8]
    upk = [int(r["upBytes"]) * 8 / (int(r["periodNs"]) / 1e9) / 1e3 for r in full]
    dn = [int(r["downBytes"]) * 8 / (int(r["periodNs"]) / 1e9) for r in full]
    fpp = [int(r["frames"]) for r in full]
    out["uplink_kbps"] = {"median": round(st.median(upk)), "p5": round(pct(upk, .05)), "p95": round(pct(upk, .95)),
                          "max": round(max(upk))} if upk else None
    out["downlink_bps_median"] = round(st.median(dn)) if dn else None
    out["frames_per_1s_period_min_max"] = [min(fpp), max(fpp)] if fpp else None
    out["zero_frame_periods"] = sum(1 for r in link if int(r["frames"]) == 0)
    # GlassesStats
    stats = [json.loads(m.json) for m in msgs if isinstance(m, GlassesStats)]
    ab = [s["achievedBitrate"] / 1e3 for s in stats if s.get("achievedBitrate")]
    out["achieved_bitrate_kbps"] = {"median": round(st.median(ab)), "p5": round(pct(ab, .05)), "p95": round(pct(ab, .95)),
                                    "target": stats[-1]["targetBitrate"]} if ab else None
    sizes = [len(f.data) for f in frames]
    ks = [len(f.data) for f in frames if f.is_keyframe]
    ds = [len(f.data) for f in frames if not f.is_keyframe]
    out["frame_kB"] = {"mean": round(st.mean(sizes) / 1e3, 1), "idr_mean": round(st.mean(ks) / 1e3, 1) if ks else None,
                       "idr_n": len(ks), "delta_mean": round(st.mean(ds) / 1e3, 1) if ds else None,
                       "video_kbps_from_frames": round(sum(sizes) * 8 / span_f / 1e3) if span_f else None}
    out["glasses"] = {"queueDrops": stats[-1]["queueDrops"], "cpuApp_mean_pct": round(100 * st.mean(s["cpuApp"] for s in stats), 1),
                      "memApp_MB": round(stats[-1]["memApp"] / 1e6), "tempC": [stats[0].get("tempC"), stats[-1].get("tempC")],
                      "battery": [stats[0]["battery"], stats[-1]["battery"]], "charging": stats[-1].get("charging")} if stats else None
    # inter-arrival (phone receive times of Frame messages)
    fr_rows = frame_rows(d)
    ra = [int(r["phoneRecvNs"]) for r in fr_rows]
    ia = inter_arrival_ms(fr_rows)
    out["inter_arrival_ms"] = {"mean": round(st.mean(ia), 1), "sd": round(st.pstdev(ia), 1), "p5": round(pct(ia, .05), 1),
                               "p95": round(pct(ia, .95), 1), "gaps_over_2_periods": sum(1 for g in ia if g > 2 * period),
                               "gaps_over_200": sum(1 for g in ia if g > 200), "max": round(max(ia)),
                               "gaps_over_200_per_min": round(sum(1 for g in ia if g > 200) / ((ra[-1] - ra[0]) / 6e10), 1)}
    # clock
    clock = rows(d / "clock.csv")
    fin = (j.get("clock") or {}).get("finalOffsetNs")
    if len(clock) >= 3 and fin is not None:
        rtt = [int(r["rttNs"]) / 1e6 for r in clock]
        out["clock"] = {"pings": len(clock), "rtt_median": round(st.median(rtt), 1), "rtt_p10": round(pct(rtt, .1), 1),
                        "rtt_p90": round(pct(rtt, .9), 1), "rtt_min": round(min(rtt), 1), "rtt_max": round(max(rtt), 1),
                        "final_rtt_estimate_ms": round(j["clock"]["rttNs"] / 1e6, 1)}
    else:
        out["clock"] = None
    # latency sensor -> received, with the glasses' split (needs the clock offset and FrameTiming)
    L = latency_samples(msgs, frames, fr_rows, fin)
    out["latency_ms"] = {k: spread(v) for k, v in L.items()} if L["total"] else None
    # phone stages
    pt = {}
    for r in rows(d / "phone-timing.csv"):
        pt.setdefault(int(r["ptsUs"]), {})[r["stage"]] = int(r["phoneNs"])
    dec = [(v["decoded"] - v["received"]) / 1e6 for v in pt.values() if "decoded" in v and "received" in v]
    out["received_to_decoded_ms"] = dict(n=len(dec), **spread(dec)) if dec else None
    out["received_not_decoded"] = sum(1 for v in pt.values() if "received" in v and "decoded" not in v)
    # phone utilization
    util = rows(d / "utilization.csv")
    cpu = [float(r["cpuApp"]) for r in util if r["cpuApp"]]
    mem = [int(r["memAppBytes"]) / 1e6 for r in util]
    th = [int(r["thermalStatus"]) for r in util]
    hr = [float(r["thermalHeadroom"]) for r in util if r["thermalHeadroom"] not in ("", "NaN")]
    out["phone"] = {"cpu_cores_mean": round(st.mean(cpu), 2), "cpu_cores_max": round(max(cpu), 2),
                    "pss_MB_start_peak_end": [round(mem[0]), round(max(mem)), round(mem[-1])],
                    "thermal_status_max": max(th), "headroom_min": round(min(hr), 2) if hr else None}
    ev = rows(d / "events.csv")
    out["disconnects"] = [e["detail"] for e in ev if e["event"] == "disconnected"]
    out["decoder_errors"] = sum(1 for e in ev if e["event"] == "decoder_error")
    out["droppedEntries"] = j["droppedEntries"]
    return out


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
