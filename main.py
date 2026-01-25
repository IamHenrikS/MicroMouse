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
from fastapi import FastAPI
import asyncio
from contextlib import asynccontextmanager
from mazes.loaders.maze_loader import MazeLoader

app = FastAPI()

@app.on_event("startup")
async def startup_event():
    loader = MazeLoader()
    await loader.fetch()
    print("Mazes fetched successfully")

@app.get("/")
def root():
    return {"status": "UI localhost running"}
