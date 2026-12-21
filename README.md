# MicroMouse
SLAM environment for MicroMouse maze solving: a simulated mouse explores
real competition mazes in the browser, live over a WebSocket.

## Requirements

- Python 3.10 or newer (tested on 3.13)
- Internet access on first start, to download any maze files in
  `data/manifest.json` that are not already in `data/`
  (from [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles))

Python packages are listed in [`requirements.txt`](requirements.txt):
`fastapi`, `uvicorn[standard]` and `aiohttp`.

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

## Quick model check

`test_mouse.py` drives the mouse model without the server and prints its pose,
the distance to the front wall and the encoder readings:

```bash
python test_mouse.py
```

## Project layout

```
main.py                       FastAPI app: pages + /ws/sim WebSocket
data/                         manifest.json + downloaded maze .txt files
mazes/loaders/maze_loader.py  downloads mazes listed in the manifest
mazes/parsers/ascii_parser.py parses ASCII maze files
mazes/renderers/              HTML/canvas rendering
mazes/robot/mouse.py          mouse model: motion, sensors, collisions
mazes/robot/controller.py     exploration / solving controller
test_mouse.py                 quick sanity check of the mouse model
```
