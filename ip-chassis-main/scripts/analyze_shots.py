#!/usr/bin/env python3
"""Analysis of the shots recorded with the "Analysis run" of the web interface.

Download shots.csv and samples.csv after a run (buttons in the web interface) and put each run in its own folder:

    runs/2026-12-01_a/shots.csv
    runs/2026-12-01_a/samples.csv
    runs/2026-12-01_b/...

Then:

    pip install pandas scikit-learn matplotlib
    python3 analyze_shots.py runs/2026-12-01_a runs/2026-12-01_b     # one or more run folders
    python3 analyze_shots.py runs/*                                    # all runs

Output: a report in the terminal plus report.txt and plots in ./analysis-out (or --out <folder>).

What it does
  1. Hit rate per house / row / balcony / slide, and per balcony the rpm of the hits vs the misses.
  2. Compares every recorded variable between hits and misses (ranked by effect size).
  3. Decision tree (readable rules), random forest (which variables matter most) and
     logistic regression (direction of each effect), all checked with cross-validation.
  4. Plots: hit rate per variable, rpm curves of hits vs misses around the revolver start.

Only shots marked Hit or Miss are used. Shots without a mark are skipped, and so are shots where no cube came out
(barrier sensor, recorded automatically): those say nothing about the shooting itself.
With fewer than ~50 labelled shots the models are only a hint; collect more data with varied settings.
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

try:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:  # plots are optional
    plt = None

# Variables that describe the result or only identify the row: never used to predict the result
NOT_FEATURES = {
    "shot_id", "label", "segment", "t_ms", "hit", "run", "source", "fired", "package_detected", "aborted",
    "rpm_after", "rpm_drop_min", "rpm_drop",  # measured while the cube goes through = partly the result itself
}


# ---------------------------------------------------------------- loading
def load_runs(folders):
    shots_all, samples_all = [], []
    for folder in folders:
        folder = Path(folder)
        shots_file = folder / "shots.csv" if folder.is_dir() else folder
        if not shots_file.exists():
            print(f"skipped {folder}: no shots.csv")
            continue
        run = folder.name if folder.is_dir() else folder.stem
        shots = pd.read_csv(shots_file)
        shots["run"] = run
        shots_all.append(shots)
        samples_file = shots_file.parent / "samples.csv"
        if samples_file.exists():
            samples = pd.read_csv(samples_file)
            samples["run"] = run
            samples_all.append(samples)
    if not shots_all:
        sys.exit("No shots.csv found. Pass the folders that contain shots.csv (and samples.csv).")
    shots = pd.concat(shots_all, ignore_index=True)
    samples = pd.concat(samples_all, ignore_index=True) if samples_all else None
    return shots, samples


def add_sample_features(shots, samples):
    """Per-shot features from the time series (robot position on the line, rpm curve, ...)."""
    if samples is None or samples.empty:
        return shots
    feats = []
    for (run, shot_id), g in samples[samples["shot_id"] > 0].groupby(["run", "shot_id"]):
        spin = g[g["shot_phase"] == 1]
        rev = g[g["shot_phase"] == 2]
        row = {
            "run": run,
            "shot_id": shot_id,
            # where the robot stands on the line while shooting (0 = centred), and whether it moved
            "line_error_mean": g["pid_error"].mean(),
            "line_error_abs_mean": g["pid_error"].abs().mean(),
            "wheel_speed_abs_max": max(g["left_speed"].abs().max(), g["right_speed"].abs().max()),
            # shooter controller during spin-up
            "spinup_rpm_std": spin["enc_rpm"].std() if len(spin) > 2 else np.nan,
            "spinup_duty_mean": spin["enc_duty"].mean() if len(spin) else np.nan,
            # cube passing the barrier sensor
            "barrier_min_us": rev["barrier_us"].min() if len(rev) else np.nan,
            "revolver_duty_end": rev["enc_duty"].iloc[-1] if len(rev) else np.nan,
        }
        if g["battery_v"].notna().any():
            row["battery_v_samples"] = g["battery_v"].mean()
        feats.append(row)
    if not feats:
        return shots
    return shots.merge(pd.DataFrame(feats), on=["run", "shot_id"], how="left")


def prepare(shots):
    shots = shots.copy()
    shots["label"] = shots["label"].fillna("").astype(str)
    shots["target_rpm"] = pd.to_numeric(shots["target_rpm"], errors="coerce")
    shots["rpm_error_at_fire"] = shots["rpm_at_fire"] - shots["target_rpm"]
    shots["rpm_error_mean"] = shots["rpm_mean"] - shots["target_rpm"]
    shots["rpm_range"] = shots["rpm_max"] - shots["rpm_min"]
    shots["slide_right"] = (shots["slide"] == "right").astype(int)
    shots["is_test"] = (shots["source"] == "test").astype(int)
    shots["where"] = np.where(
        shots["source"] == "test",
        "test " + shots["target_rpm"].astype("Int64").astype(str) + " rpm",
        "H" + shots["house"].astype("Int64").astype(str) + " R" + shots["row"].astype("Int64").astype(str)
        + " B" + shots["balcony"].astype("Int64").astype(str),
    )
    labelled = shots[shots["label"] != ""].copy()
    labelled["hit"] = (labelled["label"] == "hit").astype(int)  # older logs: short / long / ... all count as miss
    labelled["label"] = np.where(labelled["hit"] == 1, "hit", "miss")
    return shots, labelled


# ---------------------------------------------------------------- report helpers
class Report:
    def __init__(self):
        self.lines = []

    def __call__(self, text=""):
        print(text)
        self.lines.append(str(text))

    def title(self, text):
        self("")
        self("=" * len(text))
        self(text)
        self("=" * len(text))

    def save(self, path):
        Path(path).write_text("\n".join(self.lines) + "\n")


def numeric_features(df):
    cols = []
    for c in df.columns:
        if c in NOT_FEATURES or not pd.api.types.is_numeric_dtype(df[c]):
            continue
        s = df[c]
        if s.notna().sum() < max(5, 0.5 * len(df)) or s.nunique(dropna=True) < 2:
            continue
        cols.append(c)
    return cols


# ---------------------------------------------------------------- analyses
def overview(rep, shots, no_cube, lab):
    rep.title("1. Overview")
    rep(f"shots recorded: {len(shots)}   marked hit/miss: {len(lab)}   runs: {shots['run'].nunique()}")
    if no_cube:
        rep(f"shots without a cube (revolver empty / jammed / barrier sensor): {no_cube}  -> not used for the analysis")
    if lab.empty:
        rep("No marked shots yet: mark the shots Hit / Miss in the web interface and download shots.csv again.")
        return
    rep(f"hit rate: {lab['hit'].mean():.0%}  ({lab['hit'].sum()} hits, {len(lab) - lab['hit'].sum()} misses)")
    for col, name in [("slide", "slide"), ("rpm_reached", "rpm reached (0 = fired via the 65 rpm fallback)"),
                      ("unjam_tries", "unjam tries"), ("source", "mission / test shot")]:
        t = lab.groupby(col)["hit"].agg(["count", "mean"])
        if len(t) < 2:
            continue
        rep("")
        rep(f"hit rate by {name}:")
        for k, r in t.iterrows():
            rep(f"  {str(k):>8}: {r['mean']:5.0%}  (n={int(r['count'])})")


def per_balcony(rep, lab):
    rep.title("2. Per balcony")
    rep("rpm at fire of the hits vs the misses: if the misses had clearly more or less rpm than the hits,")
    rep("that is a hint which way to change the rpm in the shot table (the script cannot see short vs long).")
    rep("")
    rep(f"{'where':<14}{'n':>4}{'hit':>6}{'rpm hits':>10}{'rpm misses':>12}   hint")
    for where, g in sorted(lab.groupby("where")):
        hits, misses = g[g["hit"] == 1], g[g["hit"] == 0]
        rh = hits["rpm_at_fire"].mean() if len(hits) else np.nan
        rm = misses["rpm_at_fire"].mean() if len(misses) else np.nan
        hint = ""
        if len(hits) >= 2 and len(misses) >= 2 and abs(rh - rm) >= 2:
            hint = f"misses had {'more' if rm > rh else 'less'} rpm than the hits -> keep the rpm near {rh:.0f}"
        elif len(g) >= 3 and g["hit"].mean() == 0:
            hint = "never hit: try other rpm values here (test shots)"
        fmt = lambda v: f"{v:.1f}" if np.isfinite(v) else "-"
        rep(f"{where:<14}{len(g):>4}{g['hit'].mean():>6.0%}{fmt(rh):>10}{fmt(rm):>12}   {hint}")

    multi = lab.groupby("where")["target_rpm"].nunique()
    multi = multi[multi > 1].index
    if len(multi):
        rep("")
        rep("hit rate per target rpm (where several rpm were tried):")
        for where in multi:
            g = lab[lab["where"] == where].groupby("target_rpm")["hit"].agg(["count", "mean"])
            parts = [f"{int(rpm)}: {r['mean']:.0%} (n={int(r['count'])})" for rpm, r in g.iterrows()]
            rep(f"  {where:<14} " + "   ".join(parts))


def compare_features(rep, lab, feats):
    rep.title("3. Hits vs misses for every variable (largest difference first)")
    if lab["hit"].nunique() < 2:
        rep("Needs both hits and misses.")
        return []
    hits, misses = lab[lab["hit"] == 1], lab[lab["hit"] == 0]
    rows = []
    for c in feats:
        a, b = hits[c].dropna(), misses[c].dropna()
        if len(a) < 2 or len(b) < 2:
            continue
        pooled = np.sqrt((a.var(ddof=1) + b.var(ddof=1)) / 2)
        d = (a.mean() - b.mean()) / pooled if pooled > 0 else 0.0
        rows.append((c, a.mean(), b.mean(), d))
    rows.sort(key=lambda r: -abs(r[3]))
    rep("effect size d: |d| > 0.8 strong, 0.5 medium, 0.2 small (positive = higher for hits)")
    rep(f"{'variable':<24}{'hits':>10}{'misses':>10}{'d':>8}")
    for c, ma, mb, d in rows:
        flag = "  <--" if abs(d) >= 0.5 else ""
        rep(f"{c:<24}{ma:>10.2f}{mb:>10.2f}{d:>8.2f}{flag}")

    return [r[0] for r in rows]


def models(rep, lab, feats):
    rep.title("4. Models (cross-validated)")
    try:
        from sklearn.ensemble import RandomForestClassifier
        from sklearn.impute import SimpleImputer
        from sklearn.inspection import permutation_importance
        from sklearn.linear_model import LogisticRegression
        from sklearn.model_selection import StratifiedKFold, cross_val_score
        from sklearn.pipeline import make_pipeline
        from sklearn.preprocessing import StandardScaler
        from sklearn.tree import DecisionTreeClassifier, export_text
    except ImportError:
        rep("scikit-learn missing: pip install scikit-learn")
        return
    y = lab["hit"].values
    if len(np.unique(y)) < 2 or min(np.bincount(y)) < 3:
        rep("Needs at least 3 hits and 3 misses.")
        return
    if len(lab) < 50:
        rep(f"Only {len(lab)} labelled shots: treat the results below as hints, not facts.")
    X = lab[feats].astype(float)
    folds = max(2, min(5, int(min(np.bincount(y)))))
    cv = StratifiedKFold(n_splits=folds, shuffle=True, random_state=0)
    baseline = max(y.mean(), 1 - y.mean())
    rep(f"baseline (always guess the most common result): {baseline:.0%}")

    tree = make_pipeline(SimpleImputer(strategy="median"),
                         DecisionTreeClassifier(max_depth=3, min_samples_leaf=max(3, len(lab) // 20), random_state=0))
    forest = make_pipeline(SimpleImputer(strategy="median"),
                           RandomForestClassifier(n_estimators=300, min_samples_leaf=2, random_state=0))
    logreg = make_pipeline(SimpleImputer(strategy="median"), StandardScaler(),
                           LogisticRegression(C=0.5, max_iter=2000))
    for name, model in [("decision tree", tree), ("random forest", forest), ("logistic regression", logreg)]:
        acc = cross_val_score(model, X, y, cv=cv, scoring="accuracy")
        better = "better than guessing" if acc.mean() > baseline + 0.05 else "NOT better than guessing"
        rep(f"{name:<20} accuracy {acc.mean():.0%} ± {acc.std():.0%}   ({better})")

    rep("")
    rep("Decision tree rules (class 1 = hit; read: condition -> mostly hit / miss):")
    tree.fit(X, y)
    rep(export_text(tree[-1], feature_names=feats, show_weights=True))

    forest.fit(X, y)
    imp = permutation_importance(forest, X, y, n_repeats=20, random_state=0)
    order = np.argsort(-imp.importances_mean)
    rep("Random forest: most important variables (permutation importance):")
    for i in order[:12]:
        if imp.importances_mean[i] <= 0:
            break
        rep(f"  {feats[i]:<24}{imp.importances_mean[i]:.3f}")

    logreg.fit(X, y)
    coefs = logreg[-1].coef_[0]
    order = np.argsort(-np.abs(coefs))
    rep("")
    rep("Logistic regression: direction of the effect (per standard deviation of the variable):")
    for i in order[:12]:
        direction = "more hits when HIGHER" if coefs[i] > 0 else "more hits when LOWER"
        rep(f"  {feats[i]:<24}{coefs[i]:+.2f}  {direction}")


# ---------------------------------------------------------------- plots
def plots(rep, lab, samples, ranked, out):
    if plt is None:
        rep("matplotlib missing: no plots (pip install matplotlib)")
        return
    rep.title("5. Plots")
    made = []
    for c in ranked[:6]:
        s = lab[[c, "hit"]].dropna()
        if s[c].nunique() < 3:
            continue
        bins = pd.qcut(s[c], q=min(5, s[c].nunique()), duplicates="drop")
        t = s.groupby(bins, observed=True)["hit"].agg(["mean", "count"])
        fig, ax = plt.subplots(figsize=(6, 3.2))
        ax.bar([str(i) for i in t.index], t["mean"], color="#ff7a1a")
        for i, (m, n) in enumerate(zip(t["mean"], t["count"])):
            ax.text(i, m + 0.02, f"n={n}", ha="center", fontsize=8)
        ax.set_ylim(0, 1.1)
        ax.set_ylabel("hit rate")
        ax.set_title(f"hit rate by {c}")
        ax.tick_params(axis="x", labelrotation=30, labelsize=7)
        fig.tight_layout()
        path = out / f"hitrate_{c}.png"
        fig.savefig(path, dpi=110)
        plt.close(fig)
        made.append(path.name)

    if samples is not None and not samples.empty:
        fig, ax = plt.subplots(figsize=(7, 3.6))
        groups = list(samples[samples["shot_id"] > 0].groupby(["run", "shot_id"]))
        hit_of = {(r, s): h for r, s, h in zip(lab["run"], lab["shot_id"], lab["hit"])}
        groups.sort(key=lambda kg: hit_of.get(kg[0], -1))  # misses first, hits drawn on top
        for (run, shot_id), g in groups:
            m = lab[(lab["run"] == run) & (lab["shot_id"] == shot_id)]
            if m.empty:
                continue
            rev = g[g["shot_phase"] == 2]
            if rev.empty:
                continue
            t0 = rev["t_ms"].iloc[0]
            rel = g["enc_rpm"] - m["target_rpm"].iloc[0]
            color = "#19c37d" if m["hit"].iloc[0] else "#ff3b4e"
            ax.plot((g["t_ms"] - t0) / 1000, rel, color=color, alpha=0.35, lw=1)
        ax.axvline(0, color="#888", lw=0.8)
        ax.set_xlim(-1.0, 2.5)
        ax.set_xlabel("s after the revolver starts")
        ax.set_ylabel("rpm - target")
        ax.set_title("rpm curves: green = hit, red = miss")
        fig.tight_layout()
        path = out / "rpm_curves.png"
        fig.savefig(path, dpi=110)
        plt.close(fig)
        made.append(path.name)

    if "rpm_error_at_fire" in lab and "battery_v" in lab and lab["battery_v"].notna().any():
        fig, ax = plt.subplots(figsize=(6, 3.6))
        colors = {"hit": "#19c37d", "miss": "#ff3b4e"}
        for k, g in lab.groupby("label"):
            ax.scatter(g["battery_v"], g["rpm_error_at_fire"], s=18, label=k, color=colors.get(k, "#444"))
        ax.axhline(0, color="#888", lw=0.8)
        ax.set_xlabel("battery V")
        ax.set_ylabel("rpm at fire - target")
        ax.legend(fontsize=7)
        fig.tight_layout()
        path = out / "battery_vs_rpm_error.png"
        fig.savefig(path, dpi=110)
        plt.close(fig)
        made.append(path.name)
    rep("saved: " + ", ".join(made) if made else "no plots (too little data)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+", help="run folders with shots.csv (+ samples.csv), or shots.csv files")
    ap.add_argument("--out", default="analysis-out", help="output folder for report.txt and plots")
    ap.add_argument("--mission-only", action="store_true", help="ignore test shots")
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    shots, samples = load_runs(args.runs)
    shots = add_sample_features(shots, samples)
    shots, lab = prepare(shots)
    if args.mission_only:
        lab = lab[lab["is_test"] == 0]
    no_cube = int((lab["package_detected"] == 0).sum())
    lab = lab[lab["package_detected"] == 1]  # no cube came out: says nothing about the shot

    rep = Report()
    overview(rep, shots, no_cube, lab)
    if not lab.empty:
        per_balcony(rep, lab)
        feats = numeric_features(lab)
        ranked = compare_features(rep, lab, feats)
        models(rep, lab, feats)
        plots(rep, lab, samples, ranked, out)
    lab.to_csv(out / "labelled_shots_with_features.csv", index=False)
    rep.save(out / "report.txt")
    print(f"\nReport: {out / 'report.txt'}")


if __name__ == "__main__":
    main()
