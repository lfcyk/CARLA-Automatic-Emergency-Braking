"""Turn run logs into a results table, plots and a single demo video.

Usage: python analyze.py --dir results
"""
import argparse
import json
import math
from pathlib import Path

import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from aeb.controller import AEBConfig

ORDER = ["lead_stopped", "lead_braking", "pedestrian"]


def metrics(df, meta):
    first_warn = df.loc[df.stage != "NONE", "t"]
    first_brake = df.loc[df.aeb_brake > 0, "t"]
    # mean deceleration from the first AEB brake command until the car stops (or hits);
    # a peak value is dominated by CARLA's wheel lock in the last few km/h
    braking = df[df.aeb_brake > 0] if meta["aeb"] else df.iloc[0:0]
    mean_decel = None
    if len(braking):
        t0, v0 = braking.t.iloc[0], braking.speed.iloc[0]
        end = df[(df.t > t0) & ((df.speed < 0.2) | (df.collided == 1))]
        if len(end):
            mean_decel = round((v0 - end.speed.iloc[0]) / (end.t.iloc[0] - t0), 1)
    return {
        "scenario": meta["scenario"],
        "aeb": "on" if meta["aeb"] else "off",
        "start_speed_kmh": round(meta["ego_speed_kmh"], 1),
        "collision": "yes" if meta["collided"] else "no",
        "impact_speed_kmh": round(meta["impact_speed_kmh"], 1)
        if meta["impact_speed_kmh"] is not None else None,
        "min_gap_m": round(df.gap.min(), 2) if df.gap.notna().any() else None,
        "final_gap_m": round(df.gap.dropna().iloc[-1], 2) if df.gap.notna().any() else None,
        "min_ttc_s": round(df.ttc.min(), 2) if df.ttc.notna().any() else None,
        "first_warning_s": round(first_warn.iloc[0], 2) if len(first_warn) else None,
        "first_brake_s": round(first_brake.iloc[0], 2) if len(first_brake) else None,
        "mean_brake_decel_ms2": mean_decel,
    }


def to_markdown(rows):
    cols = list(rows[0].keys())
    lines = ["| " + " | ".join(cols) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        lines.append("| " + " | ".join("-" if r[c] is None or (isinstance(r[c], float)
                     and math.isnan(r[c])) else str(r[c]) for c in cols) + " |")
    return "\n".join(lines)


def plot(scenario, runs, out):
    cfg = AEBConfig()
    fig, axes = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    for aeb, (df, _) in sorted(runs.items()):
        style = dict(color="#1f77b4" if aeb == "on" else "#999999",
                     label=f"AEB {aeb}", lw=2)
        axes[0].plot(df.t, df.speed * 3.6, **style)
        axes[1].plot(df.t, df.gap, **style)
        axes[2].plot(df.t, df.ttc, **style)
        hit = df.loc[df.collided == 1, "t"]
        if len(hit):
            for ax in axes:
                ax.axvline(hit.iloc[0], color="#d62728", ls=":", lw=1)
    for y, name in [(cfg.ttc_warning, "warn"), (cfg.ttc_partial, "partial"),
                    (cfg.ttc_full, "full")]:
        axes[2].axhline(y, ls="--", lw=1, color="#888")
        axes[2].text(0.1, y + 0.05, name, fontsize=8, color="#555")
    axes[0].set_ylabel("speed (km/h)")
    axes[1].set_ylabel("gap (m)")
    axes[2].set_ylabel("TTC (s)")
    axes[2].set_ylim(0, 5)
    axes[2].set_xlabel("time (s)")
    axes[0].legend()
    axes[0].set_title(next(iter(runs.values()))[1]["title"])
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=120)
    plt.close(fig)


def make_demo(d, metas, out):
    import cv2
    from aeb.overlay import title_card
    writer = None
    fps = 20
    for sc in ORDER:
        for aeb in ("off", "on"):
            path = d / f"{sc}_{aeb}.mp4"
            if not path.exists():
                continue
            cap = cv2.VideoCapture(str(path))
            w, h = int(cap.get(3)), int(cap.get(4))
            if writer is None:
                writer = cv2.VideoWriter(str(out), cv2.VideoWriter_fourcc(*"mp4v"), fps, (w, h))
            m = metas[(sc, aeb)]
            result = "COLLISION" if m["collided"] else "no collision"
            for f in title_card(w, h, [m["title"], f"AEB {aeb.upper()}  ->  {result}"], fps * 2):
                writer.write(f)
            while True:
                ok, frame = cap.read()
                if not ok:
                    break
                writer.write(frame)
            cap.release()
    if writer:
        writer.release()
        return True
    return False


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dir", default="results")
    p.add_argument("--no-video", action="store_true")
    args = p.parse_args()
    d = Path(args.dir)

    rows, by_scenario, metas = [], {}, {}
    for js in sorted(d.glob("*.json")):
        meta = json.loads(js.read_text())
        csv = js.with_suffix(".csv")
        if not csv.exists():
            continue
        df = pd.read_csv(csv)
        aeb = "on" if meta["aeb"] else "off"
        rows.append(metrics(df, meta))
        by_scenario.setdefault(meta["scenario"], {})[aeb] = (df, meta)
        metas[(meta["scenario"], aeb)] = meta
    if not rows:
        raise SystemExit(f"No runs found in {d}")
    rows.sort(key=lambda r: (ORDER.index(r["scenario"]) if r["scenario"] in ORDER else 99,
                             r["aeb"]))

    pd.DataFrame(rows).to_csv(d / "metrics.csv", index=False)
    md = to_markdown(rows)
    (d / "metrics.md").write_text(md + "\n")
    print(md)
    for sc, runs in by_scenario.items():
        plot(sc, runs, d / f"{sc}.png")
    if not args.no_video and make_demo(d, metas, d / "demo.mp4"):
        print(f"Demo video: {d / 'demo.mp4'}")


if __name__ == "__main__":
    main()
