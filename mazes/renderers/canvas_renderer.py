"""Canvas Renderer — matches sim viewer design."""
import json
from mazes.parsers.ascii_parser import MazeStructure


class CanvasRenderer:
    def __init__(self, cell_size: int = 30, wall_thickness: int = 3):
        self.cell_size = cell_size
        self.wall_thickness = wall_thickness

    def render_to_html(self, maze: MazeStructure, title: str = "Maze") -> str:
        maze_json = json.dumps(maze.to_dict(), separators=(",", ":"))
        CELL = self.cell_size
        W = maze.width * CELL + 6
        H = maze.height * CELL + 6

        # Count walls for info panel
        wall_count = 0
        for row in maze.cells:
            for cell in row:
                wall_count += sum([cell.north_wall, cell.south_wall,
                                   cell.east_wall, cell.west_wall])

        return f"""<!DOCTYPE html>
<html><head><title>{title}</title></head>
<body style="margin:0;font-family:monospace;background:#1e1e2e;color:#cdd6f4">
<div style="display:flex;gap:20px;padding:20px">
  <div>
    <h2 style="margin:0 0 10px 0">📐 {title}</h2>
    <canvas id="c" width="{W}" height="{H}" style="background:#ecf0f1;border-radius:6px"></canvas>
  </div>
  <div style="flex:1;min-width:300px">
    <h3>Maze Info</h3>
    <pre style="background:#181825;padding:15px;border-radius:6px;font-size:13px">
Dimensions  {maze.width} × {maze.height}
Cells       {maze.width * maze.height}
Walls       {wall_count}
Start       {maze.start_pos if maze.start_pos else '(none)'}
Goals       {len(maze.goal_positions)} — {maze.goal_positions if maze.goal_positions else '(none)'}
</pre>
    <h3>Legend</h3>
    <pre style="background:#181825;padding:15px;border-radius:6px;font-size:13px">
<span style="color:#40a02b">S</span>  Start cell
<span style="color:#d20f39">G</span>  Goal cell
■  Wall
□  Open space</pre>
    <p><a href="/" style="color:#89b4fa">← Back to maze list</a></p>
  </div>
</div>
<script>
const maze = {maze_json};
const CELL = {CELL}, W = 3;
const c = document.getElementById('c').getContext('2d');

c.fillStyle = '#ecf0f1';
c.fillRect(0, 0, {W}, {H});

c.strokeStyle = '#1e1e2e';
c.lineWidth = W;
maze.cells.forEach((row, y) => row.forEach((cell, x) => {{
  const px = x * CELL + W, py = y * CELL + W;
  if (cell.walls.north) {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px + CELL, py); c.stroke(); }}
  if (cell.walls.south) {{ c.beginPath(); c.moveTo(px, py + CELL); c.lineTo(px + CELL, py + CELL); c.stroke(); }}
  if (cell.walls.west)  {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px, py + CELL); c.stroke(); }}
  if (cell.walls.east)  {{ c.beginPath(); c.moveTo(px + CELL, py); c.lineTo(px + CELL, py + CELL); c.stroke(); }}
}}));

if (maze.start) {{
  c.fillStyle = '#40a02b'; c.font = 'bold 18px Arial'; c.textAlign = 'center';
  c.fillText('S', maze.start.x * CELL + W + CELL/2, maze.start.y * CELL + W + CELL/2 + 6);
}}
if (maze.goals) maze.goals.forEach(g => {{
  c.fillStyle = '#d20f39'; c.font = 'bold 18px Arial'; c.textAlign = 'center';
  c.fillText('G', g.x * CELL + W + CELL/2, g.y * CELL + W + CELL/2 + 6);
}});
</script>
</body></html>"""


def render_maze_html(maze: MazeStructure, title: str = "Maze") -> str:
    return CanvasRenderer().render_to_html(maze, title)