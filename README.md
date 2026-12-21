# MicroMouse
SLAM environment for MicroMouse maze solving: a simulated mouse explores
real competition mazes in the browser, live over a WebSocket.

## Requirements

- Python 3.10 or newer (tested on 3.13)
- Internet access on first start, to download any maze files in
  `data/manifest.json` that are not already in `data/`
  (from [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles))

Python packages are listed in [`requirements.txt`](requirements.txt):
`fastapi`, `uvicorn[standard]` and `aiohttp`, plus `pytest` and `httpx2` for the tests.

> **Important:** install `uvicorn[standard]`, not plain `uvicorn`. The
> `[standard]` extra brings the `websockets` library. Without it the server
> starts, but the simulation page logs
> `No supported WebSocket library detected` and the `/ws/sim/...` request
> fails with a 404, so the mouse never moves.

## Setup

Clone the repo and create a virtual environment inside it.

**Windows (PowerShell)**

```powershell
git clone https://github.com/IamHenrikS/MicroMouse.git
cd MicroMouse
py -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

If PowerShell refuses to run `Activate.ps1` ("running scripts is disabled on
this system"), allow it for your user once and try again:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

In the classic Command Prompt (`cmd.exe`) activate with
`.venv\Scripts\activate.bat` instead.

**macOS / Linux**

```bash
git clone https://github.com/IamHenrikS/MicroMouse.git
cd MicroMouse
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Running

Start the server **from the repository root** (the folder with `main.py`),
because maze files are read from the relative `data/` folder:

```bash
uvicorn main:app --reload
```

Then open <http://127.0.0.1:8000>. You should see `✓ Mazes loaded` in the
terminal. The start page lists the mazes:

- **maze name** opens the live simulation (`/sim/<maze>`). Press **Start**
  to run the mouse.
- **static** shows the maze only (`/maze/<maze>`).

Stop the server with `Ctrl+C`.

If `uvicorn` is not found, the virtual environment is not active; activate it
again or run `python -m uvicorn main:app --reload`.

## Comparing solving methods

Open <http://127.0.0.1:8000/compare/>. Six mice run the same maze side by side:
flood fill, modified flood fill, Dijkstra (weighted by time), A*, depth-first
search and a left-wall follower. The first load of a maze takes several seconds
because all six runs are simulated, then you can play, pause and scrub.

None of them sees the maze. Each has three distance beams (front, left, right)
with limited range, noise and missed readings:

| Sensor | Range | Rate | What it sees |
|---|---|---|---|
| IR reflectance | 1.2 cells | 60 Hz | the walls of the current cell |
| Laser time-of-flight | 3 cells | 30 Hz | also a few cells down open corridors |

A wall is accepted after three more samples for it than against it. The noise
figures in `mazes/race/sensors.py` are plausible assumptions, not measurements;
replace them with values from your own sensors.

Each mouse searches for the goal, drives back while still mapping, then does a
speed run using only edges it has identified as open.

To run every method over the competition mazes plus 40 generated ones:

```bash
python compare.py
```

This takes one to several minutes, prints a table, and rewrites
`results/benchmark.csv` (one row per run) and `results/benchmark.json` (shown on
the page). `python compare.py --site site` saves the page as static files.

Not modelled: wheel slip and position drift (the mouse knows its true position),
acceleration limits, curved turns and diagonal driving. Compare the methods with
each other, but don't read the times as predictions for real hardware.

To add a method, subclass `Planner` in `mazes/race/planners.py`, implement
`next_cell()` and add it to `PLANNERS`. Give it a colour in
`mazes/web/compare.html` (`--key` and `FLOOR`).

## Running the tests

```bash
pytest
```

`tests/test_solve_mazes.py` runs the full competition (5 exploration runs and
a speed run) without the server on every maze in `data/manifest.json`. It
checks that the mouse reaches the goal on every run, never hits a wall, never
maps a wall that isn't there, and finds the true shortest path on the speed
run. It takes about 30 seconds. `tests/test_race.py` checks the solver comparison. `tests/test_mouse.py` is a quick check of the
mouse model on its own.

## How the controller works

1. The mouse starts knowing only the outer border of the maze.
2. At each cell centre, while facing straight along the grid, it reads its
   front, left and right distance sensors and records which sides have walls.
3. Flood fill from the goal over the walls it knows gives a distance for every
   cell, and the mouse steps to the neighbour with the lowest distance. It
   re-floods at every cell, and straight away if a newly seen wall blocks the
   next step.
4. It moves cell to cell along the grid lines: turn in place, then drive
   straight.
5. After reaching the goal it returns to the start. After five exploration
   runs it does one speed run using A* on the map it has learned.

## Adding a maze

Add an entry to `data/manifest.json` that maps a display name to a file name
from the `classic` folder of micromouseonline/mazefiles. It is downloaded on
the next server start, and the tests pick it up automatically.

## Project layout

```
main.py                       FastAPI app: pages + /ws/sim WebSocket
data/                         manifest.json + downloaded maze .txt files
mazes/loaders/maze_loader.py  downloads mazes listed in the manifest
mazes/parsers/ascii_parser.py parses ASCII maze files
mazes/renderers/              HTML/canvas rendering
mazes/robot/mouse.py          mouse model: motion, sensors, collisions
mazes/robot/controller.py     exploration / solving controller
mazes/race/sensors.py         IR and laser sensor models (range, rate, noise)
mazes/race/belief_map.py      wall votes: unknown / open / wall
mazes/race/planners.py        the six solving methods
mazes/race/explorer.py        drives the mouse with any planner, logs the run
mazes/race/generator.py       seeded random mazes
mazes/race/race.py            runs and scores methods on one maze
mazes/web/compare.html        replay page and charts
compare.py                    benchmark and static export
results/                      latest benchmark
tests/                        pytest suite (pytest)
```
