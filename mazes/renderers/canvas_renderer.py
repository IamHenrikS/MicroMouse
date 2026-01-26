"""Canvas Renderer for MicroMouse Mazes"""

from mazes.parsers.ascii_parser import MazeStructure
import json

class CanvasRenderer:
    def __init__(self, cell_size=30, wall_thickness=3):
        self.cell_size = cell_size
        self.wall_thickness = wall_thickness
    
    def render_to_html(self, maze: MazeStructure, title: str = "Maze") -> str:
        maze_dict = maze.to_dict()
        width = maze.width * self.cell_size + 2 * self.wall_thickness
        height = maze.height * self.cell_size + 2 * self.wall_thickness
        
        return f"""<!DOCTYPE html>
<html><head><title>{title}</title></head>
<body style="margin:20px;font-family:Arial;background:#667eea">
<div style="background:white;padding:30px;border-radius:10px;display:inline-block">
<h1>{title}</h1>
<p>Size: {maze.width}×{maze.height}</p>
<canvas id="c" width="{width}" height="{height}" style="border:2px solid #333"></canvas>
</div>
<script>
const maze = {json.dumps(maze_dict, separators=(',', ':'))};
const c = document.getElementById('c').getContext('2d');
const s = {self.cell_size}, w = {self.wall_thickness};

c.fillStyle = '#ecf0f1';
c.fillRect(0, 0, {width}, {height});

maze.cells.forEach((row, y) => {{
  row.forEach((cell, x) => {{
    const px = x * s + w, py = y * s + w;
    c.fillStyle = cell.visited ? '#3498db' : '#ecf0f1';
    c.fillRect(px, py, s, s);
  }});
}});

c.strokeStyle = '#2c3e50';
c.lineWidth = w;
maze.cells.forEach((row, y) => {{
  row.forEach((cell, x) => {{
    const px = x * s + w, py = y * s + w;
    if (cell.walls.north) {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px + s, py); c.stroke(); }}
    if (cell.walls.south) {{ c.beginPath(); c.moveTo(px, py + s); c.lineTo(px + s, py + s); c.stroke(); }}
    if (cell.walls.west) {{ c.beginPath(); c.moveTo(px, py); c.lineTo(px, py + s); c.stroke(); }}
    if (cell.walls.east) {{ c.beginPath(); c.moveTo(px + s, py); c.lineTo(px + s, py + s); c.stroke(); }}
  }});
}});

if (maze.start) {{
  c.fillStyle = '#27ae60'; c.font = 'bold 20px Arial'; c.textAlign = 'center';
  c.fillText('S', maze.start.x * s + w + s/2, maze.start.y * s + w + s/2 + 7);
}}
if (maze.goals) maze.goals.forEach(g => {{
  c.fillStyle = '#e74c3c'; c.font = 'bold 20px Arial';
  c.fillText('G', g.x * s + w + s/2, g.y * s + w + s/2 + 7);
}});
</script>
</body></html>"""

def render_maze_html(maze: MazeStructure, title: str = "Maze") -> str:
    return CanvasRenderer().render_to_html(maze, title)