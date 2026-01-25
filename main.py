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

app = FastAPI()

@app.get("/")
def root():
    return {"status": "UI localhost running"}
