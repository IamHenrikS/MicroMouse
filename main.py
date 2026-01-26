"""
Docstring for main

Dependencys
.pip install fastapi uvicorn

Run:
uvicorn main:app --reload

# FastAPI docs
https://fastapi.tiangolo.com/

# Running in host:
"localhost"
http://127.0.0.1:8000/
"""
from fastapi import FastAPI, HTTPException
from fastapi.responses import HTMLResponse
from mazes.loaders.maze_loader import MazeLoader
from mazes.parsers.ascii_parser import parse_maze_file
from mazes.renderers.canvas_renderer import render_maze_html

app = FastAPI(title="MicroMouse SLAM")
loader = MazeLoader()

@app.on_event("startup")
async def startup_event():
    await loader.fetch()
    print("✓ Mazes loaded")

@app.get("/", response_class=HTMLResponse)
def root():
    available = loader.list_local()

    # Will update this to be more compatible with my solution and thinking
    links = "".join([f'<li><a href="/maze/{n}">{n}</a></li>' for n in available.keys()])
    return f"""
    <html><body style="font-family:Arial;max-width:600px;margin:50px auto">
    <h1> MicroMouse Mazes</h1>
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