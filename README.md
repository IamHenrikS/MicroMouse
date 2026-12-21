# MicroMouse
SLAM environment for MicroMouse maze solving: a simulated mouse explores
real competition mazes in the browser, live over a WebSocket.

## Requirements

- Python 3.10 or newer (tested on 3.13)
- Internet access on first start, to download any maze files in
  `data/manifest.json` that are not already in `data/`
  (from [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles))

Python packages are listed in [`requirements.txt`](requirements.txt):
`fastapi`, `uvicorn[standard]` and `aiohttp`, plus `pytest` for the tests.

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

## Running the tests

```bash
pytest
```

`tests/test_solve_mazes.py` runs the full competition (5 exploration runs and
a speed run) without the server on every maze in `data/manifest.json`. It
checks that the mouse reaches the goal on every run, never hits a wall, never
maps a wall that isn't there, and finds the true shortest path on the speed
run. It takes about 30 seconds. `tests/test_mouse.py` is a quick check of the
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
tests/                        pytest suite (pytest)
```
