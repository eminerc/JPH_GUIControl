# server.py
import asyncio
import json
from contextlib import asynccontextmanager
from dataclasses import dataclass, field
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from servo_bus import ServoBus, list_ports

SERVO_IDS = [1, 2, 3, 4, 5, 6]
POLL_HZ = 10


@dataclass
class AppState:
    _bus: Optional[ServoBus] = field(default=None, init=False)
    positions: dict[int, int] = field(default_factory=lambda: {i: 2048 for i in SERVO_IDS})
    clients: list[WebSocket] = field(default_factory=list)

    @property
    def bus(self) -> ServoBus:
        if self._bus is None:
            self._bus = ServoBus("", SERVO_IDS)
        return self._bus

    @bus.setter
    def bus(self, value: ServoBus):
        self._bus = value


state = AppState()


async def poll_loop():
    while True:
        await asyncio.sleep(1 / POLL_HZ)
        if state.bus.is_connected and state.clients:
            try:
                new_pos = state.bus.read_positions()
                state.positions.update(new_pos)
                msg = _state_message()
                dead = []
                for ws in state.clients:
                    try:
                        await ws.send_text(msg)
                    except Exception:
                        dead.append(ws)
                for ws in dead:
                    state.clients.remove(ws)
            except Exception:
                pass


@asynccontextmanager
async def lifespan(app: FastAPI):
    task = asyncio.create_task(poll_loop())
    yield
    task.cancel()


app = FastAPI(lifespan=lifespan)
app.mount("/static", StaticFiles(directory="static"), name="static")


def _state_message() -> str:
    return json.dumps({
        "type": "state",
        "connected": state.bus.is_connected,
        "motors": [
            {"id": sid, "pos": state.positions.get(sid, 2048)}
            for sid in SERVO_IDS
        ],
    })


# --- REST ---

@app.get("/")
async def index():
    return FileResponse("static/index.html")


@app.get("/api/ports")
async def get_ports():
    return {"ports": list_ports()}


class ConnectRequest(BaseModel):
    port: str


@app.post("/api/connect")
async def connect(req: ConnectRequest):
    try:
        state.bus = ServoBus(req.port, SERVO_IDS)
        state.bus.connect()
        return {"connected": state.bus.is_connected, "port": req.port}
    except Exception as e:
        return JSONResponse(status_code=400, content={"error": str(e)})


@app.post("/api/disconnect")
async def disconnect():
    state.bus.disconnect()
    return {"connected": False}


@app.post("/api/home")
async def home():
    if not state.bus.is_connected:
        raise HTTPException(status_code=409, detail="Not connected")
    for sid in SERVO_IDS:
        state.bus.set_position(sid, 2048)
        state.positions[sid] = 2048
    return {"ok": True}


# --- WebSocket ---

@app.websocket("/ws")
async def ws_endpoint(websocket: WebSocket):
    await websocket.accept()
    state.clients.append(websocket)
    await websocket.send_text(_state_message())
    try:
        while True:
            raw = await websocket.receive_text()
            msg = json.loads(raw)
            await _handle_ws(msg)
    except WebSocketDisconnect:
        pass
    finally:
        if websocket in state.clients:
            state.clients.remove(websocket)


async def _handle_ws(msg: dict):
    if msg["type"] == "move":
        motor_id = msg["motor_id"]
        delta = msg["delta"]
        if state.bus.is_connected:
            new_pos = max(0, min(4095, state.positions.get(motor_id, 2048) + delta))
            state.bus.set_position(motor_id, new_pos)
            state.positions[motor_id] = new_pos

    elif msg["type"] == "play_sequence":
        steps = msg["steps"]
        if not state.bus.is_connected:
            return
        for step in steps:
            state.bus.set_position(step["motor_id"], step["target"])
            state.positions[step["motor_id"]] = step["target"]
            await asyncio.sleep(0.6)
