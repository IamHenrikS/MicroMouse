"""
MicroMouse SLAM Server + Live Simulation

Run: uvicorn main:app --reload
"""
import asyncio
import json
from contextlib import asynccontextmanager
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse

import compare

from mazes.loaders.maze_loader import MazeLoader
from mazes.parsers.ascii_parser import parse_maze_file
from mazes.robot.mouse import MicroMouse
from mazes.robot.controller import CompetitionController

loader = MazeLoader()

from functools import lru_cache

@lru_cache(maxsize=32)
def _get_maze(maze_name: str):
    available = loader.list_local()
    if maze_name not in available:
        return None
    return parse_maze_file(available[maze_name])

@asynccontextmanager
async def lifespan(app: FastAPI):
    await loader.fetch()
    print("✓ Mazes loaded")
    yield

app = FastAPI(title="MicroMouse SLAM", lifespan=lifespan)


@app.get("/", response_class=HTMLResponse)
def root():
    available = loader.list_local()
    links = "".join(
        f'<li><a href="/sim/{n}">{n}</a> '
        f'(<a href="/maze/{n}">static</a>)</li>'
        for n in available.keys()
    )
    return f"""
    <html><body style="font-family:Arial;max-width:600px;margin:50px auto">
    <h1>MicroMouse Mazes</h1>
    <p><a href="/compare/"><b>Compare solving methods side by side</b></a></p>
    <ul>{links}</ul>
    </body></html>
    """

@app.get("/compare/", response_class=HTMLResponse)
def compare_page():
    return compare.page_html("/compare/")


@app.get("/compare/races/benchmark.json")
def benchmark_results():
    path = compare.RESULTS / "benchmark.json"
    if not path.exists():
        raise HTTPException(404, "Run `python compare.py` first")
    return FileResponse(path)


@lru_cache(maxsize=32)
def _get_race(maze: str, sensor: str) -> dict:
    return compare.run_race(compare.load_maze(maze, compare.competition()), maze, sensor)


@app.get("/compare/races/{file}")
def race(file: str):
    """Runs all methods on one maze. Takes a few seconds, then it is cached."""
    for maze in compare.SHOWN_GENERATED + list(compare.competition()):
        for sensor in compare.SENSORS:
            if file == compare.race_file(maze, sensor):
                return _get_race(maze, sensor)
    raise HTTPException(404, "Race not found")


# Need to be looked over for improving the telemetry.
@app.get("/maze/{maze_name}", response_class=HTMLResponse)
def view_maze(maze_name: str):
    maze = _get_maze(maze_name)
    if maze is None:
        raise HTTPException(404, "Maze not found")
    return _render_sim_html(maze, maze_name)


@app.get("/sim/{maze_name}", response_class=HTMLResponse)
def sim_page(maze_name: str):
    maze = _get_maze(maze_name)
    if maze is None:
        raise HTTPException(404, "Maze not found")
    return _render_sim_html(maze, maze_name)


@app.websocket("/ws/sim/{maze_name}")
async def sim_ws(websocket: WebSocket, maze_name: str):
    """Streams simulation state. Waits for client 'start' command before running."""
    await websocket.accept()
    maze = _get_maze(maze_name)
    if maze is None:
        await websocket.close(code=1008)
        return

    state = {"mouse": None, "controller": None, "running": False}

    def make_sim():
        m = MicroMouse(maze)
        c = CompetitionController(m)
        state["mouse"] = m
        state["controller"] = c
        state["running"] = False

    make_sim()
    dt = 1 / 60
    frame_skip = 2

    async def send_frame(reading, collision):
        mouse = state["mouse"]
        controller = state["controller"]
        x, y, theta = mouse.pose()
        await websocket.send_text(json.dumps({
            "pose": {"x": x, "y": y, "theta": theta},
            "sensors": {
                "front": _finite(reading.dist_front),
                "left":  _finite(reading.dist_left),
                "right": _finite(reading.dist_right),
                "gyro_z": reading.gyro_z,
                "enc_l": reading.enc_left,
                "enc_r": reading.enc_right,
            },
            "collision": collision > 0,
            "last_collision": mouse.last_collision,
            "collision_count": mouse.collision_count,
            "status": controller.status,
            "running": state["running"],
        }))

    # Prime: send initial frame immediately
    reading = state["mouse"].sense(dt)
    await send_frame(reading, 0)

    # Background task: receive commands without blocking sim loop
    async def receiver():
        try:
            while True:
                msg = await websocket.receive_text()
                cmd = json.loads(msg).get("cmd")
                if cmd == "start":
                    state["running"] = True
                elif cmd == "pause":
                    state["running"] = False
                    state["mouse"].set_velocity(0.0, 0.0)
                elif cmd == "reset":
                    make_sim()
                    r = state["mouse"].sense(dt)
                    await send_frame(r, 0)
        except WebSocketDisconnect:
            pass

    recv_task = asyncio.create_task(receiver())

    tick = 0
    try:
        while True:
            if state["running"]:
                mouse = state["mouse"]
                controller = state["controller"]
                reading = mouse.sense(dt)
                controller.update(reading, dt)
                collision = mouse.step(dt)
                if tick % frame_skip == 0:
                    await send_frame(reading, collision)
                tick += 1
            await asyncio.sleep(dt)
    except WebSocketDisconnect:
        pass
    finally:
        recv_task.cancel()


def _finite(v: float) -> float:
    return v if v != float("inf") else -1.0


def _render_sim_html(maze, name: str) -> str:
    maze_json = json.dumps(maze.to_dict(), separators=(",", ":"))
    CELL = 30
    W = maze.width * CELL + 6
    H = maze.height * CELL + 6

    # Build the static parts with simple .format() placeholders
    # (avoids f-string brace doubling nightmare in JS)
    template = """<!DOCTYPE html>
<html><head><title>Sim: __NAME__</title></head>
<body style="margin:0;font-family:monospace;background:#1e1e2e;color:#cdd6f4">
<div style="display:flex;gap:20px;padding:20px">
  <div>
    <h2 style="margin:0 0 10px 0">🐭 __NAME__</h2>
    <canvas id="c" width="__W__" height="__H__" style="background:#ecf0f1;border-radius:6px"></canvas>
  </div>
  <div style="flex:1;min-width:300px">
    <h3>Telemetry</h3>
    <pre id="tel" style="background:#181825;padding:15px;border-radius:6px;font-size:13px">waiting...</pre>
    <h3>Controls</h3>
    <div style="display:flex;gap:8px;flex-wrap:wrap">
      <button id="start" style="padding:8px 16px;background:#40a02b;color:white;border:0;border-radius:4px;cursor:pointer">▶ Start</button>
      <button id="pause" style="padding:8px 16px;background:#fe640b;color:white;border:0;border-radius:4px;cursor:pointer" disabled>⏸ Pause</button>
      <button id="reset" style="padding:8px 16px;background:#d20f39;color:white;border:0;border-radius:4px;cursor:pointer">↺ Reset</button>
    </div>
    <p id="wsstatus" style="font-size:12px;color:#a6adc8;margin:8px 0 0">connecting...</p>
  </div>
</div>
<script>
const MAZE = __MAZE_JSON__;
const NAME = "__NAME__";
const CELL = __CELL__, W = 3;

const c = document.getElementById('c').getContext('2d');
const tel = document.getElementById('tel');
const statusEl = document.getElementById('wsstatus');
const startBtn = document.getElementById('start');
const pauseBtn = document.getElementById('pause');
const resetBtn = document.getElementById('reset');

let latest = null;
let collisionFlashes = [];
let wsReady = false;

function drawMaze() {
  c.fillStyle = '#ecf0f1';
  c.fillRect(0, 0, __WC__, __HC__);
  MAZE.cells.forEach((row, y) => row.forEach((cell, x) => {
    const px = x * CELL + W, py = y * CELL + W;
    if (cell.visited) { c.fillStyle = '#a6e3a1'; c.fillRect(px, py, CELL, CELL); }
  }));
  c.strokeStyle = '#1e1e2e'; c.lineWidth = W;
  MAZE.cells.forEach((row, y) => row.forEach((cell, x) => {
    const px = x * CELL + W, py = y * CELL + W;
    if (cell.walls.north) { c.beginPath(); c.moveTo(px, py); c.lineTo(px + CELL, py); c.stroke(); }
    if (cell.walls.south) { c.beginPath(); c.moveTo(px, py + CELL); c.lineTo(px + CELL, py + CELL); c.stroke(); }
    if (cell.walls.west)  { c.beginPath(); c.moveTo(px, py); c.lineTo(px, py + CELL); c.stroke(); }
    if (cell.walls.east)  { c.beginPath(); c.moveTo(px + CELL, py); c.lineTo(px + CELL, py + CELL); c.stroke(); }
  }));
  if (MAZE.start) {
    c.fillStyle = '#40a02b'; c.font = 'bold 18px Arial'; c.textAlign = 'center';
    c.fillText('S', MAZE.start.x * CELL + W + CELL/2, MAZE.start.y * CELL + W + CELL/2 + 6);
  }
  if (MAZE.goals) MAZE.goals.forEach(g => {
    c.fillStyle = '#d20f39'; c.font = 'bold 18px Arial';
    c.fillText('G', g.x * CELL + W + CELL/2, g.y * CELL + W + CELL/2 + 6);
  });
}

function drawMouse(pose) {
  const px = pose.x * CELL + W, py = pose.y * CELL + W;
  c.save(); c.translate(px, py); c.rotate(pose.theta);
  c.fillStyle = '#89b4fa';
  c.beginPath(); c.moveTo(10, 0); c.lineTo(-6, -6); c.lineTo(-6, 6); c.closePath(); c.fill();
  c.strokeStyle = '#1e1e2e'; c.lineWidth = 1; c.stroke();
  c.restore();
}

function drawCollisions() {
  const now = Date.now();
  collisionFlashes = collisionFlashes.filter(f => now - f.t < 800);
  collisionFlashes.forEach(f => {
    const age = (now - f.t) / 800;
    c.fillStyle = 'rgba(243, 139, 168, ' + (1 - age) + ')';
    c.beginPath();
    c.arc(f.x * CELL + W, f.y * CELL + W, 8 + age * 6, 0, Math.PI * 2);
    c.fill();
  });
}

function render() {
  drawMaze();
  drawCollisions();
  if (latest) drawMouse(latest.pose);
  requestAnimationFrame(render);
}
render();

function fmt(v) { return v < 0 ? '∞' : v.toFixed(2); }

function send(cmd) { if (wsReady) ws.send(JSON.stringify({cmd: cmd})); }

startBtn.onclick = () => { send('start'); startBtn.disabled = true; pauseBtn.disabled = false; };
pauseBtn.onclick = () => { send('pause'); startBtn.disabled = false; pauseBtn.disabled = true; };
resetBtn.onclick = () => { send('reset'); startBtn.disabled = false; pauseBtn.disabled = true; collisionFlashes = []; };

const ws = new WebSocket('ws://' + location.host + '/ws/sim/' + encodeURIComponent(NAME));
ws.onopen = () => { wsReady = true; statusEl.textContent = '● connected — press Start'; statusEl.style.color = '#a6e3a1'; };
ws.onclose = () => { wsReady = false; statusEl.textContent = '○ disconnected'; statusEl.style.color = '#f38ba8'; };
ws.onerror = (e) => { statusEl.textContent = '× error — see console'; console.error(e); };
ws.onmessage = (ev) => {
  const d = JSON.parse(ev.data);
  latest = d;
  if (d.collision && d.last_collision) {
    collisionFlashes.push({x: d.last_collision[0], y: d.last_collision[1], t: Date.now()});
  }
  const s = d.status;
  const metricsLines = s.metrics.map(m =>
    '  run ' + m.run + ' [' + m.phase + '] goal=' + (m.reached_goal?'✓':'✗') +
    ' dur=' + m.duration_s.toFixed(1) + 's coll=' + m.collisions + ' cells=' + m.cells_discovered
  ).join('\\n') || '  (none yet)';
  tel.textContent =
    '=== PHASE: ' + s.phase.toUpperCase() + '  RUN ' + s.run + '/6  ' + (s.going_home?'(returning)':'') + ' ===\\n' +
    'Pose    x=' + d.pose.x.toFixed(2) + ' y=' + d.pose.y.toFixed(2) + ' θ=' + (d.pose.theta*180/Math.PI).toFixed(0) + '°\\n' +
    'Sensors front=' + fmt(d.sensors.front) + '  left=' + fmt(d.sensors.left) + '  right=' + fmt(d.sensors.right) + '\\n' +
    'IMU     gyro_z=' + d.sensors.gyro_z.toFixed(3) + '\\n' +
    'Encoder L=' + d.sensors.enc_l.toFixed(2) + '  R=' + d.sensors.enc_r.toFixed(2) + '\\n' +
    'Plan    ' + s.plan_idx + '/' + s.plan_length + '   cells known: ' + s.cells_known + '\\n' +
    'Collisions ' + d.collision_count + '\\n\\n' +
    '=== Completed runs ===\\n' + metricsLines;
};
</script>
</body></html>"""

    return (template
        .replace("__NAME__", name)
        .replace("__W__", str(W))
        .replace("__H__", str(H))
        .replace("__WC__", str(W))
        .replace("__HC__", str(H))
        .replace("__CELL__", str(CELL))
        .replace("__MAZE_JSON__", maze_json))