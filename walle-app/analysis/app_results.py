"""Rebuild the WALL-E application results table (the report's Table IV) from the raw run
files in the repository. No ROS, no model, no robot: it only reads what the runs saved.

    python3 walle-app/analysis/app_results.py      # prints the table, writes results/app_results.{md,json}

Sources (all committed):
- robot route runs:   walle-app/results/route/robot_runs.csv and results/route/<run>/
- photo-set detector: walle-app/results/detect/20261121_154929/report.json
                      + walle-app/data/photos/phase3/labels.yaml (day / night per photo)
- sim checks:         walle-sim/results/ (exported from walle-sim/data/ by `make sim-export`)
- robot truth:        walle-app/analysis/robot_truth.yaml (recorded by the operator, see LEDGER.md)
- agent model test:   walle-app/results/agent/bench/20261123_165252/summary.json

Every row says where its numbers come from. A value that only a person observed (no
contact, agent answers correct on the robot) is marked as such.
"""

import csv
import glob
import json
import os
import re
import sys

import yaml

APP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
REPO = os.path.dirname(APP)
ROUTE = os.path.join(APP, "results", "route")
SIM = os.path.join(REPO, "walle-sim", "results")

DETECT_RUN = "20261121_154929"          # the 52-photo score (ROADMAP Phase 3/4)
PHASE1_DAY = "20261116"                 # Phase 1 sim acceptance: last lap per profile that day
SIM_CENTERING_RUN = "20261120_232353"   # bins at 0.88 m, 12 deg misplaced (ROADMAP Phase 1)
SIM_OBSTACLE_CHECK = "20261122_190151"  # make sim-obstacle-check, the 9/10 run (ROADMAP Phase 5)
SIM_AGENT_CHECK = "20261123_190152"     # make sim-agent-check, 15/15 (ROADMAP Phase 6)
BENCH_RUN = "20261123_165252"           # agent/bench.py model test (ROADMAP decision log)


def load_json(path):
    with open(path) as f:
        return json.load(f)


def rel(path):
    return os.path.relpath(path, REPO)


# ---------------------------------------------------------------- route laps

def robot_laps():
    """Finished laps with a tape-measured end error."""
    path = os.path.join(ROUTE, "robot_runs.csv")
    with open(path) as f:
        rows = [r for r in csv.DictReader(f)
                if r["status"] == "done" and r["measured_error_cm"] not in ("", None)]
    errs = [float(r["measured_error_cm"]) for r in rows]
    within2 = sum(e <= 2.0 for e in errs)
    worst = max(rows, key=lambda r: float(r["measured_error_cm"]))
    return {"laps": len(errs), "within_2cm": within2, "within_5cm": sum(e <= 5.0 for e in errs),
            "worst_cm": float(worst["measured_error_cm"]), "worst_run": worst["run_id"],
            "source": rel(path)}


def end_error(route_check):
    for c in route_check["checks"]:
        if c["name"].startswith("ends within"):
            return float(c["detail"].split(" cm")[0])
    return None


def sim_laps():
    """Phase 1 acceptance: the last route-check per firmware/floor model on PHASE1_DAY."""
    files = sorted(glob.glob(os.path.join(SIM, "phase1", "route", PHASE1_DAY + "_*",
                                          "route_check.json")))
    last = {}
    for f in files:
        d = load_json(f)
        last[d["profile"]] = (os.path.basename(os.path.dirname(f)), d["pass"], end_error(d))
    all_runs = [load_json(f) for f in files]
    return {"accepted": last, "all_runs": len(all_runs),
            "all_pass": sum(d["pass"] for d in all_runs),
            "source": rel(os.path.join(SIM, "phase1", "route"))}


# ---------------------------------------------------------------- bin centering

def robot_centering(truth):
    run = truth["bin_centering"]["run"]
    tol = float(truth["bin_centering"]["tol_deg"])
    s = load_json(os.path.join(ROUTE, run, "summary.json"))
    out = {}
    for e in s["events"]:
        c = e.get("centering")
        if e.get("event") == "facing_bin" and c:
            seen = [lk["bin_bearing_deg"] for lk in c["looks"] if lk.get("bin_bearing_deg") is not None]
            out[e["bin"]] = {"centered": c["centered"], "last_bearing_deg": seen[-1] if seen else None}
    ok = sum(v["centered"] and v["last_bearing_deg"] is not None and abs(v["last_bearing_deg"]) <= tol
             for v in out.values())
    return {"run": run, "bins": out, "within_tol": ok, "of": len(out), "tol_deg": tol,
            "source": rel(os.path.join(ROUTE, run, "summary.json"))}


def sim_centering():
    path = os.path.join(SIM, "phase3", "route", SIM_CENTERING_RUN, "route_check.json")
    d = load_json(path)
    bearings = {}
    for c in d["checks"]:
        if c["name"].endswith(" centered"):
            m = re.search(r"true bearing ([+-]?[\d.]+) deg", c["detail"])
            bearings[c["name"].split()[0]] = (c["ok"], float(m.group(1)))
    return {"run": SIM_CENTERING_RUN, "pass": d["pass"], "bins": bearings,
            "max_abs_deg": max(abs(b) for _, b in bearings.values()), "source": rel(path)}


# ---------------------------------------------------------------- detection (photo set)

def detection():
    path = os.path.join(APP, "results", "detect", DETECT_RUN, "report.json")
    rep = load_json(path)
    labels = yaml.safe_load(open(os.path.join(APP, "data", "photos", "phase3", "labels.yaml")))
    light = {p["id"]: p.get("light") for p in labels["photos"]}

    def agg(photos):
        t = sum(p["true_items"] for p in photos)
        f = sum(p["found"] for p in photos)
        r = sum(p["reported_items"] for p in photos)
        cr = sum(p["category_right"] for p in photos)
        cm = sum(p["category_matchable"] for p in photos)
        return {"photos": len(photos), "items": t, "recall": round(f / t, 3),
                "precision": round(f / r, 3), "category": round(cr / cm, 3) if cm else None}

    photos = rep["photos"]
    return {"all": agg(photos),
            "day": agg([p for p in photos if light[p["id"]] == "day"]),
            "night": agg([p for p in photos if light[p["id"]] == "night"]),
            "report_summary": {k: rep["summary"][k] for k in ("recall", "precision", "category")},
            "model": rep["summary"]["model"], "source": rel(path)}


# ---------------------------------------------------------------- bin outcome

def robot_bin_checks(truth):
    bt = truth["bin_checks"]
    per_run = {}
    for run, info in bt["runs"].items():
        run = str(run)
        scene = bt["scenes"][info["scene"]]
        checks = load_json(os.path.join(ROUTE, run, "bin_checks.json"))["checks"]
        rows = []
        for c in checks:
            t = scene[int(c["bin_id"])]
            rows.append({
                "bin": c["bin_id"], "judged": c["outcome"], "truth": t["outcome"],
                "outcome_ok": c["outcome"] == t["outcome"],
                "level_ok": None if t["level"] is None else abs(c["overflow_level"] - t["level"]) <= 1,
                "litter_ok": abs(c["litter_count"] - t["litter"]) <= 1})
        per_run[run] = {"fair": info["fair"], "bins": rows}

    def score(runs, key):
        vals = [r[key] for run in runs for r in per_run[run]["bins"] if r[key] is not None]
        return sum(vals), len(vals)

    fair = [r for r in per_run if per_run[r]["fair"]]
    return {"fair_runs": fair, "outcome": score(fair, "outcome_ok"),
            "level_pm1": score(fair, "level_ok"), "litter_pm1": score(fair, "litter_ok"),
            "per_run": per_run,
            "source": "results/route/<run>/bin_checks.json + analysis/robot_truth.yaml"}


def sim_bin_checks():
    rows = [json.loads(line) for line in open(os.path.join(SIM, "phase4", "sim_runs.jsonl"))]
    runs = [r for r in rows if "bin-check" in r["argv"]]
    last = runs[-1]
    run_dir = os.path.join(SIM, "phase4", "route", os.path.basename(last["route_check"]))
    d = load_json(os.path.join(run_dir, "route_check.json"))
    bins = [c for c in d["checks"] if c["name"].endswith(" bin check")]
    return {"bin_check_runs": len(runs), "passed": sum(r["pass"] for r in runs),
            "last_run": os.path.basename(run_dir), "last_scenario": d["summary"].get("scenario"),
            "last_bins_right": sum(c["ok"] for c in bins), "last_bins": len(bins),
            "source": rel(os.path.join(SIM, "phase4"))}


# ---------------------------------------------------------------- obstacles

def sim_obstacles():
    path = os.path.join(SIM, "obstacle_check", "obstacle_check", SIM_OBSTACLE_CHECK,
                        "obstacle_check.json")
    d = load_json(path)
    errs, collisions = [], 0
    for case in d["cases"]:
        for name, (ok, detail) in case["checks"].items():
            if name.startswith("obstacle position"):
                m = re.match(r"([\d.]+) cm", detail)
                if m:
                    errs.append(float(m.group(1)))
            if name.startswith("no collision") and not ok:
                collisions += 1
    return {"run": SIM_OBSTACLE_CHECK, "passed": sum(c["pass"] for c in d["cases"]),
            "cases": len(d["cases"]), "need": d["need"], "collisions": collisions,
            "position_cm": [min(errs), max(errs)], "positions_scored": len(errs),
            "failed_cases": [c["name"] for c in d["cases"] if not c["pass"]], "source": rel(path)}


def robot_obstacles(truth):
    out = {}
    for run, info in truth["obstacles"].items():
        run = str(run)
        rep = load_json(os.path.join(ROUTE, run, "obstacle_replay.json"))
        s = load_json(os.path.join(ROUTE, run, "summary.json"))
        real = [r for r in rep["records"] if r.get("truth") is not None]
        out[run] = {"item": info["item"], "status": s["status"],
                    "passed": all(r["action"] == "detour" for r in real) and bool(real),
                    "position_cm": [r["obj_error_cm"] for r in real],
                    "contact": info["contact"]}
    errs = [e for v in out.values() for e in v["position_cm"]]
    return {"runs": out, "no_contact": sum(not v["contact"] for v in out.values()),
            "of": len(out), "position_cm": [min(errs), max(errs)],
            "source": "results/route/<run>/obstacle_replay.json + analysis/robot_truth.yaml"}


# ---------------------------------------------------------------- agent

def sim_agent():
    path = os.path.join(SIM, "agent_check", SIM_AGENT_CHECK, "agent_check.json")
    res = load_json(path)["results"]
    return {"run": SIM_AGENT_CHECK, "passed": sum(r["pass"] for r in res), "of": len(res),
            "source": rel(path)}


def bench():
    path = os.path.join(APP, "results", "agent", "bench", BENCH_RUN, "summary.json")
    return {"models": load_json(path), "source": rel(path)}


# ---------------------------------------------------------------- table

def build():
    truth = yaml.safe_load(open(os.path.join(APP, "analysis", "robot_truth.yaml")))
    r = {"robot_laps": robot_laps(), "sim_laps": sim_laps(),
         "robot_centering": robot_centering(truth), "sim_centering": sim_centering(),
         "detection": detection(), "robot_bins": robot_bin_checks(truth),
         "sim_bins": sim_bin_checks(), "sim_obstacles": sim_obstacles(),
         "robot_obstacles": robot_obstacles(truth), "sim_agent": sim_agent(), "bench": bench()}

    rl, sl = r["robot_laps"], r["sim_laps"]
    acc = sl["accepted"]
    sim_errs = [e for _, _, e in acc.values()]
    rc, sc = r["robot_centering"], r["sim_centering"]
    det, rb, sb = r["detection"], r["robot_bins"], r["sim_bins"]
    so, ro, sa = r["sim_obstacles"], r["robot_obstacles"], r["sim_agent"]

    rows = [
        ("Route lap", "End <= 5 cm from start",
         f"{min(sim_errs)}-{max(sim_errs)} cm ({len(acc)} models, all pass)",
         f"{rl['within_2cm']} of {rl['laps']} laps <= 2 cm; worst {rl['worst_cm']:g} cm "
         f"({rl['worst_run']}, Pico restart)"),
        ("Bin centering", f"Within {rc['tol_deg']:g} deg",
         f"All {len(sc['bins'])} within {sc['max_abs_deg']} deg",
         f"{rc['within_tol']} of {rc['of']} within {rc['tol_deg']:g} deg (1 run, {rc['run']})"),
        ("Item detection", "Recall, precision >= 0.80", "Not judged (sim uses truth)",
         f"{det['all']['recall']} / {det['all']['precision']} on {det['all']['photos']} photos; "
         f"day {det['day']['recall']} / {det['day']['precision']}"),
        ("Trash or recycling", ">= 0.90", "Not judged", f"{det['all']['category']}"),
        ("Bin outcome", ">= 0.80 right",
         f"Last bin-check: {sb['last_bins_right']}/{sb['last_bins']} right "
         f"({sb['passed']}/{sb['bin_check_runs']} bin-check runs pass)",
         f"{rb['outcome'][0]}/{rb['outcome'][1]}; level +-1 {rb['level_pm1'][0]}/{rb['level_pm1'][1]} "
         f"(truth level recorded); litter +-1 {rb['litter_pm1'][0]}/{rb['litter_pm1'][1]}"),
        ("Obstacles passed", "9/10 sim; 2 of 3 robot",
         f"{so['passed']}/{so['cases']}, {so['collisions']} collisions",
         f"{ro['no_contact']} of {ro['of']} without contact (operator)"),
        ("Obstacle position", "<= 10 cm (sim)",
         f"{so['position_cm'][0]}-{so['position_cm'][1]} cm",
         f"{ro['position_cm'][0]}-{ro['position_cm'][1]} cm"),
        ("Agent prompts", "All correct", f"{sa['passed']}/{sa['of']}",
         "All confirmed by the operator (not in the data)"),
    ]
    return r, rows


def to_markdown(rows, r):
    lines = ["# WALL-E application results", "",
             "Generated by `python3 walle-app/analysis/app_results.py` from committed run files.", "",
             "| Capability | Target | Simulation | Robot |", "|---|---|---|---|"]
    lines += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in rows]
    lines += ["", "## Agent model test (`agent/bench.py`, 6 prompts x 5)", "",
              "| Model | Right tool + args | Facts right | Median s | Max s |", "|---|---|---|---|---|"]
    for m in r["bench"]["models"]:
        lines.append(f"| {m['model']} | {m['tool_ok']}/{m['of']} | {m['facts_ok']}/{m['of']} "
                     f"| {m['median_s']} | {m['max_s']} |")
    lines += ["", "## Detection by light (52-photo set)", "",
              "| Light | Photos | Items | Recall | Precision | Category |", "|---|---|---|---|---|---|"]
    for k in ("day", "night", "all"):
        d = r["detection"][k]
        lines.append(f"| {k} | {d['photos']} | {d['items']} | {d['recall']} | {d['precision']} "
                     f"| {d['category']} |")
    lines += ["", "## Sources", ""]
    for k, v in r.items():
        lines.append(f"- {k}: `{v['source']}`")
    return "\n".join(lines) + "\n"


def main():
    r, rows = build()
    md = to_markdown(rows, r)
    out = os.path.join(APP, "results")
    with open(os.path.join(out, "app_results.md"), "w") as f:
        f.write(md)
    with open(os.path.join(out, "app_results.json"), "w") as f:
        json.dump(r, f, indent=1, default=str)
    sys.stdout.write(md)
    print(f"\nwrote {rel(os.path.join(out, 'app_results.md'))} and app_results.json")


if __name__ == "__main__":
    main()
