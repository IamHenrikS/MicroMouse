"""
MicroMouse SLAM Server + Live Simulation

Run: uvicorn main:app --reload
"""
import asyncio
import json
from contextlib import asynccontextmanager
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse

from mazes.loaders.maze_loader import MazeLoader
from mazes.parsers.ascii_parser import parse_maze_file
from mazes.renderers.canvas_renderer import render_maze_html
from mazes.robot.mouse import MicroMouse
from mazes.robot.controller import WallFollower

loader = MazeLoader()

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
    <ul>{links}</ul>
    </body></html>
    """


@app.get("/maze/{maze_name}", response_class=HTMLResponse)
def view_maze(maze_name: str):
    available = loader.list_local()
    if maze_name not in available:
        raise HTTPException(404, "Maze not found")
    maze = parse_maze_file(available[maze_name])
    return render_maze_html(maze, maze_name)


@app.get("/sim/{maze_name}", response_class=HTMLResponse)
def sim_page(maze_name: str):
    """Serves the live simulation viewer."""
    available = loader.list_local()
    if maze_name not in available:
        raise HTTPException(404, "Maze not found")
    maze = parse_maze_file(available[maze_name])
    return _render_sim_html(maze, maze_name)


@app.websocket("/ws/sim/{maze_name}")
async def sim_ws(websocket: WebSocket, maze_name: str):
    """Streams simulation state at ~30fps."""
    await websocket.accept()
    available = loader.list_local()
    if maze_name not in available:
        await websocket.close(code=1008)
        return

    maze = parse_maze_file(available[maze_name])
    mouse = MicroMouse(maze)
    controller = WallFollower(mouse)

    dt = 1 / 60       # physics at 60Hz
    frame_skip = 2    # stream every 2nd frame → 30Hz

    try:
        tick = 0
        while True:
            reading = mouse.sense(dt)
            controller.update(reading, dt)
            collision = mouse.step(dt)

            if tick % frame_skip == 0:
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
                    "mode": controller.mode,
                }))
            tick += 1
            await asyncio.sleep(dt)
    except WebSocketDisconnect:
        pass


def _finite(v: float) -> float:
    return v if v != float("inf") else -1.0


def _render_sim_html(maze, name: str) -> str:
    """Simulation viewer with live telemetry."""
    maze_json = json.dumps(maze.to_dict(), separators=(",", ":"))
    CELL = 30
    W = maze.width * CELL + 6
    H = maze.height * CELL + 6

    return f"""<!DOCTYPE html>
<html><head><title>Sim: {name}</title></head>
<body style="margin:0;font-family:monospace;background:#1e1e2e;color:#cdd6f4">
<div style="display:flex;gap:20px;padding:20px">
  <div>
    <h2 style="margin:0 0 10px 0">🐭 {name}</h2>
    <canvas id="c" width="{W}" height="{H}" style="background:#ecf0f1;border-radius:6px"></canvas>
  </div>
  <div style="flex:1;min-width:300px">
    <h3>Telemetry</h3>
    <pre id="tel" style="background:#181825;padding:15px;border-radius:6px;font-size:13px">connecting...</pre>
    <h3>Controls</h3>
    <button id="pause" style="padding:8px 16px">⏸ Pause</button>
  </div>
</div>
<script>
const maze = {maze_json};
const CELL = {CELL}, W = 3;
const c = document.getElementById('c').getContext('2d');
const tel = document.getElementById('tel');
const btn = document.getElementById('pause');
let paused = false, latest = null;
let collisionFlashes = [];

btn.onclick = () => {{ paused = !paused; btn.textContent = paused ? '▶ Resume' : '⏸ Pause'; }};

function drawMaze() {{
  c.fillStyle = '#ecf0f1';
  c.fillRect(0, 0, {W}, {H});
  maze.cells.forEach((row, y) => row.forEach((cell, x) => {{
    const px = x * CELL + W, py = y * CELL + W;
    if (cell.visited) {{ c.fillStyle = '#a6e3a1'; c.fillRect(px, py, CELL, CELL); }}
  }}));
  c.strokeStyle = '#1e1e2e'; c.lineWidth = W;
  maze.cells.forEach((row, y) => row.forEach((cell, x) => {{
    const px = x * CELL + W, py = y * CELL + W;
    if (cell.walls.north) {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px+CELL, py); c.stroke(); }}
    if (cell.walls.south) {{ c.beginPath(); c.moveTo(px, py+CELL); c.lineTo(px+CELL, py+CELL); c.stroke(); }}
    if (cell.walls.west)  {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px, py+CELL); c.stroke(); }}
    if (cell.walls.east)  {{ c.beginPath(); c.moveTo(px+CELL, py); c.lineTo(px+CELL, py+CELL); c.stroke(); }}
  }}));
  if (maze.start) {{
    c.fillStyle = '#40a02b'; c.font = 'bold 18px Arial'; c.textAlign = 'center';
    c.fillText('S', maze.start.x*CELL+W+CELL/2, maze.start.y*CELL+W+CELL/2+6);
  }}
  if (maze.goals) maze.goals.forEach(g => {{
    c.fillStyle = '#d20f39'; c.font = 'bold 18px Arial';
    c.fillText('G', g.x*CELL+W+CELL/2, g.y*CELL+W+CELL/2+6);
  }});
}}

function drawMouse(pose) {{
  const px = pose.x * CELL + W, py = pose.y * CELL + W;
  c.save(); c.translate(px, py); c.rotate(pose.theta);
  c.fillStyle = '#89b4fa';
  c.beginPath(); c.moveTo(10, 0); c.lineTo(-6, -6); c.lineTo(-6, 6); c.closePath(); c.fill();
  c.strokeStyle = '#1e1e2e'; c.lineWidth = 1; c.stroke();
  c.restore();
}}

function drawCollisions() {{
  const now = Date.now();
  collisionFlashes = collisionFlashes.filter(f => now - f.t < 800);
  collisionFlashes.forEach(f => {{
    const age = (now - f.t) / 800;
    c.fillStyle = `rgba(243, 139, 168, ${{1 - age}})`;
    c.beginPath();
    c.arc(f.x * CELL + W, f.y * CELL + W, 8 + age * 6, 0, Math.PI * 2);
    c.fill();
  }});
}}

function render() {{
  drawMaze();
  drawCollisions();
  if (latest) drawMouse(latest.pose);
  requestAnimationFrame(render);
}}
render();

function fmt(v) {{ return v < 0 ? '∞' : v.toFixed(2); }}

const ws = new WebSocket(`ws://${{location.host}}/ws/sim/{name}`);
ws.onmessage = (ev) => {{
  if (paused) return;
  const d = JSON.parse(ev.data);
  latest = d;
  if (d.collision && d.last_collision) {{
    collisionFlashes.push({{x: d.last_collision[0], y: d.last_collision[1], t: Date.now()}});
  }}
  tel.textContent =
    `Pose    x=${{d.pose.x.toFixed(2)}} y=${{d.pose.y.toFixed(2)}} θ=${{(d.pose.theta*180/Math.PI).toFixed(0)}}°
Mode    ${{d.mode}}
Sensors front=${{fmt(d.sensors.front)}}  left=${{fmt(d.sensors.left)}}  right=${{fmt(d.sensors.right)}}
IMU     gyro_z=${{d.sensors.gyro_z.toFixed(3)}}
Encoder L=${{d.sensors.enc_l.toFixed(2)}}  R=${{d.sensors.enc_r.toFixed(2)}}
Collisions ${{d.collision_count}}`;
}};
ws.onclose = () => {{ tel.textContent += '\\n\\n[disconnected]'; }};
</script>
</body></html>"""