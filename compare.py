"""
Compare solving methods from the command line.

  python compare.py                      benchmark: 5 competition + 40 generated mazes
  python compare.py --generated 10       fewer generated mazes, quicker
  python compare.py --site site          write the replay page as static files

The benchmark writes results/benchmark.json (read by the /compare page) and
results/benchmark.csv (one row per run).
"""
from __future__ import annotations
import argparse
import csv
import json
import shutil
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from statistics import mean, median

from mazes.loaders.maze_loader import MazeLoader
from mazes.race.planners import PLANNERS
from mazes.race.race import GENERATED, load_maze, run_race, run_solver
from mazes.race.sensors import SENSORS

ROOT = Path(__file__).resolve().parent
RESULTS = ROOT / "results"
PAGE = ROOT / "mazes" / "web" / "compare.html"
SHOWN_GENERATED = [f"{GENERATED}{i}" for i in (17, 2, 13)]  # on the page; methods differ here



def competition() -> dict[str, Path]:
    return MazeLoader(ROOT / "data").list_local()


ROW = ["group", "maze", "sensor", "key", "reached", "goal_s", "return_s", "speed_s",
       "route_quality", "steps", "cells_seen", "edges", "wrong_edges", "used", "new",
       "rejected", "drive", "turn", "sense", "work_mean", "work_max", "collisions"]


def _job(job):
    group, maze, sensor, solver = job
    r = run_solver(load_maze(maze, competition()), solver, sensor)
    r.update(group=group, maze=maze, sensor=sensor, **r["samples"], **r["spent"])
    return {k: r[k] for k in ROW}


def benchmark(generated: int) -> None:
    mazes = [("competition", n) for n in competition()] + \
            [("generated", f"{GENERATED}{i}") for i in range(1, generated + 1)]
    jobs = [(g, m, s, k) for g, m in mazes for s in SENSORS for k in PLANNERS]
    with ProcessPoolExecutor() as pool:
        rows = list(pool.map(_job, jobs, chunksize=4))

    RESULTS.mkdir(exist_ok=True)
    with open(RESULTS / "benchmark.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, ROW, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    summary = summarise(rows)
    (RESULTS / "benchmark.json").write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    show(summary)


def summarise(rows: list[dict]) -> list[dict]:
    """One line per group, sensor and method. Averages cover finished runs only."""
    best = {}
    for r in rows:
        if r["reached"]:
            k = r["maze"], r["sensor"]
            best[k] = min(best.get(k, 1e9), r["goal_s"])
    out = []
    for group in dict.fromkeys(r["group"] for r in rows):
        for sensor in SENSORS:
            for key, planner in PLANNERS.items():
                runs = [r for r in rows if (r["group"], r["sensor"], r["key"]) == (group, sensor, key)]
                ok = [r for r in runs if r["reached"]]
                back = [r for r in ok if r["speed_s"]]
                avg = lambda k, rs, n=1: round(mean(r[k] for r in rs), n) if rs else None
                out.append({
                    "group": group, "sensor": sensor, "key": key, "label": planner.label,
                    "mazes": len(runs), "reached": len(ok),
                    # Ties (within 1 s) count as first for everyone involved.
                    "first": sum(r["goal_s"] <= best[r["maze"], sensor] + 1 for r in ok),
                    "goal_mean": avg("goal_s", ok),
                    "goal_median": round(median(r["goal_s"] for r in ok), 1) if ok else None,
                    "return_mean": avg("return_s", back), "speed_mean": avg("speed_s", back),
                    "quality_mean": avg("route_quality", back, 3),
                    "cells_mean": avg("cells_seen", ok), "edges_mean": avg("edges", ok),
                    "wrong": sum(r["wrong_edges"] for r in runs),
                    "collisions": sum(r["collisions"] for r in runs),
                    "work_mean": avg("work_mean", runs), "work_max": max(r["work_max"] for r in runs),
                })
    return out


def show(summary: list[dict]) -> None:
    head = None
    for r in summary:
        if head != (r["group"], r["sensor"]):
            head = r["group"], r["sensor"]
            print(f"\n{r['mazes']} {r['group']} mazes, {SENSORS[r['sensor']].label}")
            print(f"  {'method':21}{'reached':>8}{'first':>6}{'goal s':>8}{'return s':>9}"
                  f"{'speed s':>8}{'route':>7}{'work':>7}{'wrong':>6}{'hits':>5}")
        f = lambda v: "-" if v is None else v
        print(f"  {r['label']:21}{r['reached']:>8}{r['first']:>6}{f(r['goal_mean']):>8}"
              f"{f(r['return_mean']):>9}{f(r['speed_mean']):>8}{f(r['quality_mean']):>7}"
              f"{r['work_mean']:>7}{r['wrong']:>6}{r['collisions']:>5}")


def race_file(maze: str, sensor: str) -> str:
    return f"{maze.lower().replace(' ', '-')}-{sensor}.json"


def _site_job(job):
    maze, sensor, out = job
    race = run_race(load_maze(maze, competition()), maze, sensor)
    (out / race_file(maze, sensor)).write_text(json.dumps(race, separators=(",", ":")), encoding="utf-8")


def page_html(api: str) -> str:
    """The page needs to know which mazes exist and where races come from."""
    config = {"api": api, "generated": SHOWN_GENERATED, "competition": list(competition()),
              "sensors": [{"key": s.key, "label": s.label} for s in SENSORS.values()]}
    return PAGE.read_text(encoding="utf-8").replace("/*CONFIG*/null", json.dumps(config))


def write_site(out: Path) -> None:
    (out / "races").mkdir(parents=True, exist_ok=True)
    jobs = [(m, s, out / "races") for m in SHOWN_GENERATED + list(competition()) for s in SENSORS]
    with ProcessPoolExecutor() as pool:
        list(pool.map(_site_job, jobs))
    shutil.copy(RESULTS / "benchmark.json", out / "races" / "benchmark.json")
    (out / "index.html").write_text(page_html(""), encoding="utf-8")
    print(f"Wrote {out}. Serve it with: python -m http.server -d {out}")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--generated", type=int, default=40, metavar="N")
    p.add_argument("--site", type=Path, metavar="DIR")
    a = p.parse_args()
    write_site(a.site) if a.site else benchmark(a.generated)
