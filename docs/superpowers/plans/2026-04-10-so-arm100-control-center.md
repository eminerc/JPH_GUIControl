# SO-ARM100 Control Center Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a minimal web UI to control 6 STS3215 servos on the SO-ARM100 arm — select a motor, nudge it with ←/→ arrow keys, add moves to a sequence, and play the sequence back.

**Architecture:** A Python FastAPI server talks to the servos over USB serial using the SCS/STS protocol (raw pyserial, no SDK). A WebSocket pushes live motor positions to the browser at 10 Hz. The browser is a single `index.html` file served by FastAPI — no build step. `python launch.py` starts everything and opens the browser.

**Tech Stack:** Python 3.11+, FastAPI, uvicorn, pyserial, asyncio — plain HTML/CSS/JS frontend.

---

## File Map

| File | Responsibility |
|---|---|
| `launch.py` | Parse CLI args, start uvicorn, open browser |
| `server.py` | FastAPI app: REST endpoints + WebSocket handler + background poll loop |
| `servo_bus.py` | STS3215 serial protocol: list ports, connect, read positions, write position |
| `static/index.html` | Single-file frontend: motor rows, arrow-key control, sequence builder |
| `requirements.txt` | Python dependencies |
| `tests/test_servo_bus.py` | Unit tests for servo_bus (mock serial) |
| `tests/test_server.py` | Integration tests for REST + WebSocket (mock servo_bus) |

---

## STS3215 Protocol Reference

Used throughout `servo_bus.py`. Do not look this up elsewhere — use exactly these values.

```
Packet format:  [0xFF][0xFF][ID][LEN][INST][P1..Pn][CSUM]
LEN           = (number of bytes after LEN, inclusive of INST and CSUM)
CSUM          = (~(ID + LEN + INST + sum(P1..Pn))) & 0xFF

WRITE (INST=0x03), write 2 bytes at address A:
  TX: [0xFF, 0xFF, ID, 5, 0x03, A, BYTE_LO, BYTE_HI, CSUM]
  No response expected (broadcast mode)

READ (INST=0x02), read N bytes from address A:
  TX: [0xFF, 0xFF, ID, 4, 0x02, A, N, CSUM]
  RX: [0xFF, 0xFF, ID, N+2, ERR, DATA0..DATAn-1, CSUM]

Key registers:
  ADDR_GOAL_POSITION    = 42   (2 bytes, little-endian)
  ADDR_MOVING_SPEED     = 46   (2 bytes, little-endian)
  ADDR_PRESENT_POSITION = 56   (2 bytes, little-endian)

Position range: 0–4095 (12-bit). Center = 2048. Full range ≈ 300°.
Degrees = position * 300.0 / 4095
STEP_UNITS_PER_5DEG = 68   (≈ 5 * 4095 / 300)

Default baud rate: 1,000,000
```

---

## Task 1: Scaffold

**Files:**
- Create: `requirements.txt`
- Create: `tests/__init__.py`
- Create: `.gitignore`

- [ ] **Step 1: Create project files**

```
# requirements.txt
fastapi>=0.104.0
uvicorn[standard]>=0.24.0
pyserial>=3.5
httpx>=0.25
pytest>=7.0
pytest-asyncio>=0.21
anyio>=4.0
```

```
# .gitignore
__pycache__/
*.pyc
.pytest_cache/
*.egg-info/
.venv/
venv/
dist/
.superpowers/
```

```python
# tests/__init__.py
# (empty)
```

- [ ] **Step 2: Create static directory**

```bash
mkdir -p static
```

- [ ] **Step 3: Install dependencies**

```bash
pip install -r requirements.txt
```

Expected: all packages install without error.

- [ ] **Step 4: Commit**

```bash
git init
git add requirements.txt .gitignore tests/__init__.py
git commit -m "chore: scaffold so-arm100 control center"
```

---

## Task 2: servo_bus.py

**Files:**
- Create: `servo_bus.py`
- Create: `tests/test_servo_bus.py`

### Step-by-step

- [ ] **Step 1: Write failing tests**

```python
# tests/test_servo_bus.py
import pytest
from unittest.mock import MagicMock, patch, call
from servo_bus import ServoBus, list_ports

# --- list_ports ---

def test_list_ports_returns_device_names():
    mock_port = MagicMock()
    mock_port.device = "/dev/tty.usbserial-0001"
    with patch("serial.tools.list_ports.comports", return_value=[mock_port]):
        result = list_ports()
    assert result == ["/dev/tty.usbserial-0001"]

def test_list_ports_empty():
    with patch("serial.tools.list_ports.comports", return_value=[]):
        result = list_ports()
    assert result == []

# --- ServoBus connect/disconnect ---

def test_connect_opens_serial():
    with patch("serial.Serial") as MockSerial:
        bus = ServoBus("/dev/ttyUSB0", [1, 2])
        bus.connect()
        MockSerial.assert_called_once_with(
            "/dev/ttyUSB0", 1_000_000,
            bytesize=8, parity="N", stopbits=1, timeout=0.1
        )
        assert bus.is_connected

def test_disconnect_closes_serial():
    with patch("serial.Serial") as MockSerial:
        mock_ser = MockSerial.return_value
        mock_ser.is_open = True
        bus = ServoBus("/dev/ttyUSB0", [1])
        bus.connect()
        bus.disconnect()
        mock_ser.close.assert_called_once()
        assert not bus.is_connected

def test_is_connected_false_before_connect():
    bus = ServoBus("/dev/ttyUSB0", [1])
    assert not bus.is_connected

# --- checksum ---

def test_checksum():
    bus = ServoBus("/dev/ttyUSB0", [1])
    # Example: ID=1, LEN=4, INST=0x02, ADDR=56, N=2
    # sum = 1+4+2+56+2 = 65, ~65 = 0xBE
    assert bus._checksum([1, 4, 0x02, 56, 2]) == 0xBE

# --- read_positions ---

def test_read_positions_returns_dict_for_all_servos():
    with patch("serial.Serial") as MockSerial:
        mock_ser = MockSerial.return_value
        mock_ser.is_open = True

        # Build valid response for position=2048 (0x0800)
        def make_response(servo_id):
            # [0xFF, 0xFF, ID, 4, 0, LO, HI, CSUM]
            lo, hi = 0x00, 0x08  # 2048 = 0x0800
            csum = (~(servo_id + 4 + 0 + lo + hi)) & 0xFF
            return bytes([0xFF, 0xFF, servo_id, 4, 0, lo, hi, csum])

        call_count = [0]
        def fake_read(n):
            # First call returns header (5 bytes), second returns data+csum
            if n == 5:
                sid = call_count[0] // 2 + 1
                resp = make_response(sid)
                call_count[0] += 1
                return resp[:5]
            else:
                call_count[0] += 1
                sid = (call_count[0] - 1) // 2 + 1
                resp = make_response(sid)
                return resp[5:]

        mock_ser.read.side_effect = fake_read

        bus = ServoBus("/dev/ttyUSB0", [1, 2])
        bus.connect()
        positions = bus.read_positions()

        assert positions[1] == 2048
        assert positions[2] == 2048

def test_read_positions_skips_bad_response():
    with patch("serial.Serial") as MockSerial:
        mock_ser = MockSerial.return_value
        mock_ser.is_open = True
        # Return garbage header
        mock_ser.read.return_value = bytes([0x00, 0x00, 0x00, 0x00, 0x00])

        bus = ServoBus("/dev/ttyUSB0", [1])
        bus.connect()
        positions = bus.read_positions()
        assert positions == {}

# --- set_position ---

def test_set_position_clamps_to_valid_range():
    with patch("serial.Serial") as MockSerial:
        mock_ser = MockSerial.return_value
        mock_ser.is_open = True
        bus = ServoBus("/dev/ttyUSB0", [1])
        bus.connect()
        # Should not raise even with out-of-range values
        bus.set_position(1, -100)
        bus.set_position(1, 9999)
        # write was called twice (speed + position) x 2 = 4 total
        assert mock_ser.write.call_count == 4

def test_set_position_sends_correct_packets():
    with patch("serial.Serial") as MockSerial:
        mock_ser = MockSerial.return_value
        mock_ser.is_open = True
        bus = ServoBus("/dev/ttyUSB0", [1])
        bus.connect()
        bus.set_position(1, 2048, speed=500)

        calls = mock_ser.write.call_args_list
        assert len(calls) == 2  # speed packet + position packet

        # Speed packet: ADDR=46, value=500 (0x01F4), ID=1
        speed_pkt = calls[0][0][0]
        assert speed_pkt[0] == 0xFF
        assert speed_pkt[1] == 0xFF
        assert speed_pkt[2] == 1      # ID
        assert speed_pkt[4] == 0x03   # WRITE
        assert speed_pkt[5] == 46     # ADDR_MOVING_SPEED

        # Position packet: ADDR=42, value=2048 (0x0800), ID=1
        pos_pkt = calls[1][0][0]
        assert pos_pkt[5] == 42       # ADDR_GOAL_POSITION
        assert pos_pkt[6] == 0x00     # 2048 lo byte
        assert pos_pkt[7] == 0x08     # 2048 hi byte
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
pytest tests/test_servo_bus.py -v
```

Expected: multiple `ImportError: cannot import name 'ServoBus' from 'servo_bus'` or `ModuleNotFoundError`.

- [ ] **Step 3: Implement servo_bus.py**

```python
# servo_bus.py
import serial
import serial.tools.list_ports
from typing import Optional

BAUD_RATE = 1_000_000
READ_TIMEOUT = 0.1

ADDR_GOAL_POSITION = 42
ADDR_MOVING_SPEED = 46
ADDR_PRESENT_POSITION = 56


def list_ports() -> list[str]:
    return [p.device for p in serial.tools.list_ports.comports()]


class ServoBus:
    def __init__(self, port: str, servo_ids: list[int]):
        self.port = port
        self.servo_ids = servo_ids
        self._serial: Optional[serial.Serial] = None

    def connect(self):
        self._serial = serial.Serial(
            self.port, BAUD_RATE,
            bytesize=8, parity="N", stopbits=1, timeout=READ_TIMEOUT,
        )

    def disconnect(self):
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._serial = None

    @property
    def is_connected(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def _checksum(self, data: list[int]) -> int:
        return (~sum(data)) & 0xFF

    def _write_packet(self, servo_id: int, address: int, value: int):
        lo = value & 0xFF
        hi = (value >> 8) & 0xFF
        params = [address, lo, hi]
        length = len(params) + 2  # params + INST + CSUM
        csum = self._checksum([servo_id, length, 0x03] + params)
        pkt = bytes([0xFF, 0xFF, servo_id, length, 0x03] + params + [csum])
        self._serial.write(pkt)

    def _read_packet(self, servo_id: int, address: int, n_bytes: int) -> Optional[int]:
        params = [address, n_bytes]
        length = len(params) + 2
        csum = self._checksum([servo_id, length, 0x02] + params)
        pkt = bytes([0xFF, 0xFF, servo_id, length, 0x02] + params + [csum])
        self._serial.reset_input_buffer()
        self._serial.write(pkt)
        header = self._serial.read(5)
        if len(header) < 5 or header[0] != 0xFF or header[1] != 0xFF:
            return None
        data_len = header[3] - 2  # strip ERR byte and CSUM byte
        data = self._serial.read(data_len + 1)  # data bytes + CSUM
        if len(data) < data_len:
            return None
        if data_len == 2:
            return data[0] | (data[1] << 8)
        return data[0]

    def read_positions(self) -> dict[int, int]:
        positions = {}
        for sid in self.servo_ids:
            val = self._read_packet(sid, ADDR_PRESENT_POSITION, 2)
            if val is not None:
                positions[sid] = val
        return positions

    def set_position(self, servo_id: int, position: int, speed: int = 500):
        position = max(0, min(4095, position))
        self._write_packet(servo_id, ADDR_MOVING_SPEED, speed)
        self._write_packet(servo_id, ADDR_GOAL_POSITION, position)
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
pytest tests/test_servo_bus.py -v
```

Expected: all tests PASS.

- [ ] **Step 5: Commit**

```bash
git add servo_bus.py tests/test_servo_bus.py
git commit -m "feat: add STS3215 servo bus with serial protocol"
```

---

## Task 3: server.py

**Files:**
- Create: `server.py`
- Create: `tests/test_server.py`

### Step-by-step

- [ ] **Step 1: Write failing tests**

```python
# tests/test_server.py
import pytest
import json
from unittest.mock import MagicMock, patch, AsyncMock
from fastapi.testclient import TestClient


# We patch ServoBus at import time so server.py uses our mock
@pytest.fixture
def mock_bus():
    with patch("server.ServoBus") as MockBus:
        instance = MockBus.return_value
        instance.is_connected = False
        instance.servo_ids = [1, 2, 3, 4, 5, 6]
        instance.read_positions.return_value = {i: 2048 for i in range(1, 7)}
        yield instance


@pytest.fixture
def mock_list_ports():
    with patch("server.list_ports", return_value=["/dev/ttyUSB0", "/dev/ttyUSB1"]):
        yield


@pytest.fixture
def client(mock_bus, mock_list_ports):
    from server import app
    return TestClient(app)


# --- GET /api/ports ---

def test_get_ports_returns_list(client):
    resp = client.get("/api/ports")
    assert resp.status_code == 200
    assert resp.json() == {"ports": ["/dev/ttyUSB0", "/dev/ttyUSB1"]}


# --- POST /api/connect ---

def test_connect_success(client, mock_bus):
    mock_bus.is_connected = False

    def do_connect():
        mock_bus.is_connected = True

    mock_bus.connect.side_effect = do_connect

    resp = client.post("/api/connect", json={"port": "/dev/ttyUSB0"})
    assert resp.status_code == 200
    assert resp.json()["connected"] is True
    mock_bus.connect.assert_called_once()


def test_connect_bad_port_returns_400(client, mock_bus):
    mock_bus.connect.side_effect = Exception("No such file")
    resp = client.post("/api/connect", json={"port": "/dev/bad"})
    assert resp.status_code == 400
    assert "error" in resp.json()


# --- POST /api/disconnect ---

def test_disconnect(client, mock_bus):
    mock_bus.is_connected = True
    resp = client.post("/api/disconnect")
    assert resp.status_code == 200
    mock_bus.disconnect.assert_called_once()


# --- POST /api/home ---

def test_home_sends_all_servos_to_2048(client, mock_bus):
    mock_bus.is_connected = True
    mock_bus.servo_ids = [1, 2, 3, 4, 5, 6]
    resp = client.post("/api/home")
    assert resp.status_code == 200
    assert mock_bus.set_position.call_count == 6
    for call_args in mock_bus.set_position.call_args_list:
        assert call_args[0][1] == 2048  # position arg


def test_home_returns_409_when_not_connected(client, mock_bus):
    mock_bus.is_connected = False
    resp = client.post("/api/home")
    assert resp.status_code == 409


# --- WebSocket /ws ---

def test_ws_receives_state_on_connect(mock_bus, mock_list_ports):
    mock_bus.is_connected = True
    mock_bus.read_positions.return_value = {1: 2048, 2: 1500}

    from server import app
    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            msg = json.loads(ws.receive_text())
            assert msg["type"] == "state"
            assert isinstance(msg["motors"], list)


def test_ws_move_command_calls_set_position(mock_bus, mock_list_ports):
    mock_bus.is_connected = True
    mock_bus.read_positions.return_value = {i: 2048 for i in range(1, 7)}

    from server import app, state
    state.positions = {i: 2048 for i in range(1, 7)}

    with TestClient(app) as client:
        with client.websocket_connect("/ws") as ws:
            ws.receive_text()  # consume initial state
            ws.send_text(json.dumps({"type": "move", "motor_id": 1, "delta": 68}))
            # Give server a tick to process
            import time; time.sleep(0.05)
            mock_bus.set_position.assert_called_with(1, 2048 + 68)
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
pytest tests/test_server.py -v
```

Expected: `ModuleNotFoundError: No module named 'server'`.

- [ ] **Step 3: Implement server.py**

```python
# server.py
import asyncio
import json
from contextlib import asynccontextmanager
from dataclasses import dataclass, field
from typing import Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from servo_bus import ServoBus, list_ports

SERVO_IDS = [1, 2, 3, 4, 5, 6]
POLL_HZ = 10


@dataclass
class AppState:
    bus: ServoBus = field(default_factory=lambda: ServoBus("", SERVO_IDS))
    positions: dict[int, int] = field(default_factory=lambda: {i: 2048 for i in SERVO_IDS})
    clients: list[WebSocket] = field(default_factory=list)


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
        raise HTTPException(status_code=400, detail={"error": str(e)})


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
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
pytest tests/test_server.py -v
```

Expected: all tests PASS.

- [ ] **Step 5: Commit**

```bash
git add server.py tests/test_server.py
git commit -m "feat: add FastAPI server with WebSocket and servo control endpoints"
```

---

## Task 4: static/index.html

**Files:**
- Create: `static/index.html`

No unit tests for the HTML — manual verification via browser in Task 6.

- [ ] **Step 1: Create static/index.html**

```html
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>SO-ARM100 Control Center</title>
<style>
  *, *::before, *::after { box-sizing: border-box; margin: 0; padding: 0; }

  body {
    font-family: -apple-system, BlinkMacSystemFont, 'Segoe UI', sans-serif;
    background: #0f1117;
    color: #e2e8f0;
    min-height: 100vh;
    padding: 24px;
  }

  h1 { font-size: 20px; font-weight: 700; color: #a78bfa; margin-bottom: 4px; }
  .subtitle { font-size: 13px; color: #475569; margin-bottom: 24px; }

  /* Connection bar */
  #conn-bar {
    display: flex; align-items: center; gap: 10px;
    background: #1a1d2e; border: 1px solid #2d3158;
    border-radius: 8px; padding: 10px 14px; margin-bottom: 24px;
  }
  #conn-bar select {
    background: #0f1117; color: #e2e8f0; border: 1px solid #334155;
    border-radius: 6px; padding: 5px 10px; font-size: 13px;
  }
  .btn {
    padding: 6px 16px; border-radius: 6px; border: none;
    font-size: 13px; font-weight: 600; cursor: pointer;
  }
  .btn-connect  { background: #7c3aed; color: #fff; }
  .btn-connect:hover  { background: #6d28d9; }
  .btn-home     { background: #1e3a5f; color: #7dd3fc; border: 1px solid #1d4ed8; }
  .btn-home:hover { background: #1e40af; }
  .btn-add      { background: #14532d; color: #4ade80; border: 1px solid #166534; }
  .btn-add:hover  { background: #166534; }
  .btn-play     { background: #22c55e; color: #0f1117; }
  .btn-play:hover { background: #16a34a; }
  .btn-clear    { background: #334155; color: #94a3b8; }
  .btn-clear:hover { background: #475569; }
  .btn-remove   {
    background: none; border: none; color: #475569;
    cursor: pointer; font-size: 16px; padding: 0 4px; line-height: 1;
  }
  .btn-remove:hover { color: #ef4444; }
  #status-dot {
    width: 9px; height: 9px; border-radius: 50%;
    background: #ef4444; flex-shrink: 0;
    transition: background 0.3s;
  }
  #status-dot.connected { background: #22c55e; box-shadow: 0 0 6px #22c55e; }
  #status-text { font-size: 12px; color: #64748b; }

  /* Layout */
  .layout { display: grid; grid-template-columns: 1fr 1fr; gap: 20px; }

  /* Motor panel */
  .panel {
    background: #1a1d2e; border: 1px solid #2d3158;
    border-radius: 10px; padding: 16px;
  }
  .panel-title {
    font-size: 11px; font-weight: 600; letter-spacing: 0.1em;
    text-transform: uppercase; color: #64748b; margin-bottom: 14px;
  }

  /* Motor rows */
  .motor-row {
    display: flex; align-items: center; gap: 12px;
    padding: 10px 12px; border-radius: 8px; cursor: pointer;
    border: 2px solid transparent; margin-bottom: 6px;
    transition: border-color 0.15s, background 0.15s;
    user-select: none;
  }
  .motor-row:hover { background: #232640; }
  .motor-row.selected {
    border-color: #7c3aed;
    background: #1e1b40;
  }
  .motor-id {
    width: 26px; height: 26px; border-radius: 50%;
    background: #2d3158; display: flex; align-items: center;
    justify-content: center; font-size: 12px; font-weight: 700;
    color: #94a3b8; flex-shrink: 0;
  }
  .motor-row.selected .motor-id { background: #7c3aed; color: #fff; }
  .motor-name { flex: 1; font-size: 13px; color: #cbd5e1; }
  .motor-pos {
    font-family: monospace; font-size: 13px; color: #a78bfa;
    width: 46px; text-align: right;
  }
  .motor-deg { font-size: 11px; color: #475569; width: 52px; text-align: right; }

  .hint {
    font-size: 11px; color: #334155; margin-top: 10px;
    text-align: center; letter-spacing: 0.03em;
  }
  .hint span { color: #475569; }

  /* Sequence panel */
  #seq-controls { display: flex; gap: 8px; margin-bottom: 12px; }
  #seq-list { list-style: none; }
  #seq-list li {
    display: flex; align-items: center; gap: 8px;
    padding: 8px 10px; border-radius: 6px;
    background: #0f1117; margin-bottom: 4px;
    font-size: 13px; color: #94a3b8;
  }
  #seq-list li .step-num {
    font-size: 10px; color: #334155; width: 22px;
    font-family: monospace;
  }
  #seq-list li .step-label { flex: 1; }
  #seq-empty {
    font-size: 13px; color: #334155; text-align: center;
    padding: 20px 0;
  }
</style>
</head>
<body>

<h1>SO-ARM100 Control Center</h1>
<p class="subtitle">Click a motor to select it, then use ← → to move it.</p>

<!-- Connection bar -->
<div id="conn-bar">
  <div id="status-dot"></div>
  <select id="port-select"><option value="">Select port…</option></select>
  <button class="btn btn-connect" id="btn-connect" onclick="toggleConnect()">Connect</button>
  <button class="btn btn-home" onclick="sendHome()">Home All</button>
  <span id="status-text">Not connected</span>
</div>

<div class="layout">

  <!-- Motors -->
  <div class="panel">
    <div class="panel-title">Motors</div>
    <div id="motors"></div>
    <p class="hint">← / → to move &nbsp;·&nbsp; <span>step = 5°</span></p>
  </div>

  <!-- Sequence -->
  <div class="panel">
    <div class="panel-title">Sequence</div>
    <div id="seq-controls">
      <button class="btn btn-add" onclick="addStep()">+ Add Step</button>
      <button class="btn btn-play" onclick="playSequence()">▶ Play</button>
      <button class="btn btn-clear" onclick="clearSequence()">Clear</button>
    </div>
    <ul id="seq-list"></ul>
    <p id="seq-empty">No steps yet. Move a motor and click + Add Step.</p>
  </div>

</div>

<script>
const MOTOR_NAMES = {
  1: "Base Rotation",
  2: "Shoulder Pitch",
  3: "Elbow Pitch",
  4: "Wrist Pitch",
  5: "Wrist Roll",
  6: "Gripper",
};
const STEP_DELTA = 68; // ~5 degrees in servo units (5 * 4095 / 300)

let ws = null;
let selectedMotor = null;
let positions = { 1: 2048, 2: 2048, 3: 2048, 4: 2048, 5: 2048, 6: 2048 };
let sequence = [];
let connected = false;

// --- Init ---

window.onload = async () => {
  buildMotorRows();
  await loadPorts();
  connectWs();
};

function buildMotorRows() {
  const container = document.getElementById("motors");
  [1, 2, 3, 4, 5, 6].forEach(id => {
    const row = document.createElement("div");
    row.className = "motor-row";
    row.id = `motor-row-${id}`;
    row.onclick = () => selectMotor(id);
    row.innerHTML = `
      <div class="motor-id">${id}</div>
      <div class="motor-name">${MOTOR_NAMES[id]}</div>
      <div class="motor-pos" id="pos-${id}">2048</div>
      <div class="motor-deg" id="deg-${id}">0.0°</div>
    `;
    container.appendChild(row);
  });
}

async function loadPorts() {
  const sel = document.getElementById("port-select");
  try {
    const res = await fetch("/api/ports");
    const { ports } = await res.json();
    sel.innerHTML = '<option value="">Select port…</option>';
    ports.forEach(p => {
      const opt = document.createElement("option");
      opt.value = p;
      opt.textContent = p;
      sel.appendChild(opt);
    });
  } catch (e) {
    console.error("Could not load ports", e);
  }
}

// --- WebSocket ---

function connectWs() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (e) => {
    const msg = JSON.parse(e.data);
    if (msg.type === "state") {
      connected = msg.connected;
      updateConnectionUI(connected);
      msg.motors.forEach(m => {
        positions[m.id] = m.pos;
        updateMotorDisplay(m.id, m.pos);
      });
    }
  };
  ws.onclose = () => setTimeout(connectWs, 2000);
}

function wsSend(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) {
    ws.send(JSON.stringify(obj));
  }
}

// --- Motor selection & movement ---

function selectMotor(id) {
  selectedMotor = id;
  document.querySelectorAll(".motor-row").forEach(r => r.classList.remove("selected"));
  document.getElementById(`motor-row-${id}`).classList.add("selected");
}

document.addEventListener("keydown", (e) => {
  if (!selectedMotor) return;
  let delta = 0;
  if (e.key === "ArrowLeft")  { delta = -STEP_DELTA; e.preventDefault(); }
  if (e.key === "ArrowRight") { delta =  STEP_DELTA; e.preventDefault(); }
  if (delta === 0) return;
  if (!connected) { flashStatus("Not connected"); return; }
  wsSend({ type: "move", motor_id: selectedMotor, delta });
  // Optimistic update
  positions[selectedMotor] = Math.max(0, Math.min(4095, positions[selectedMotor] + delta));
  updateMotorDisplay(selectedMotor, positions[selectedMotor]);
});

function updateMotorDisplay(id, pos) {
  const deg = (pos * 300 / 4095 - 150).toFixed(1);
  const posEl = document.getElementById(`pos-${id}`);
  const degEl = document.getElementById(`deg-${id}`);
  if (posEl) posEl.textContent = pos;
  if (degEl) degEl.textContent = `${deg}°`;
}

// --- Connection ---

async function toggleConnect() {
  const port = document.getElementById("port-select").value;
  if (connected) {
    await fetch("/api/disconnect", { method: "POST" });
    return;
  }
  if (!port) { flashStatus("Select a port first"); return; }
  const res = await fetch("/api/connect", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ port }),
  });
  if (!res.ok) {
    const err = await res.json();
    flashStatus(err.detail?.error || "Connection failed");
  }
}

function updateConnectionUI(isConnected) {
  document.getElementById("status-dot").className = isConnected ? "connected" : "";
  document.getElementById("status-text").textContent = isConnected ? "Connected" : "Not connected";
  document.getElementById("btn-connect").textContent = isConnected ? "Disconnect" : "Connect";
}

async function sendHome() {
  const res = await fetch("/api/home", { method: "POST" });
  if (!res.ok) flashStatus("Not connected");
}

function flashStatus(msg) {
  const el = document.getElementById("status-text");
  const prev = el.textContent;
  el.textContent = msg;
  el.style.color = "#f87171";
  setTimeout(() => { el.textContent = prev; el.style.color = ""; }, 2000);
}

// --- Sequence ---

function addStep() {
  if (!selectedMotor) { flashStatus("Select a motor first"); return; }
  const pos = positions[selectedMotor];
  const deg = (pos * 300 / 4095 - 150).toFixed(1);
  sequence.push({
    motor_id: selectedMotor,
    target: pos,
    label: `Motor ${selectedMotor} · ${MOTOR_NAMES[selectedMotor]} → ${deg}°`,
  });
  renderSequence();
}

function removeStep(index) {
  sequence.splice(index, 1);
  renderSequence();
}

function clearSequence() {
  sequence = [];
  renderSequence();
}

function playSequence() {
  if (!connected) { flashStatus("Not connected"); return; }
  if (sequence.length === 0) { flashStatus("No steps in sequence"); return; }
  wsSend({
    type: "play_sequence",
    steps: sequence.map(s => ({ motor_id: s.motor_id, target: s.target })),
  });
}

function renderSequence() {
  const list = document.getElementById("seq-list");
  const empty = document.getElementById("seq-empty");
  list.innerHTML = "";
  if (sequence.length === 0) {
    empty.style.display = "";
    return;
  }
  empty.style.display = "none";
  sequence.forEach((step, i) => {
    const li = document.createElement("li");
    li.innerHTML = `
      <span class="step-num">${i + 1}.</span>
      <span class="step-label">${step.label}</span>
      <button class="btn-remove" onclick="removeStep(${i})" title="Remove">×</button>
    `;
    list.appendChild(li);
  });
}
</script>
</body>
</html>
```

- [ ] **Step 2: Commit**

```bash
git add static/index.html
git commit -m "feat: add single-file frontend with motor control and sequence builder"
```

---

## Task 5: launch.py

**Files:**
- Create: `launch.py`

- [ ] **Step 1: Create launch.py**

```python
# launch.py
import argparse
import threading
import time
import webbrowser

import uvicorn


def main():
    parser = argparse.ArgumentParser(description="SO-ARM100 Control Center")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}"
    print(f"\n  SO-ARM100 Control Center → {url}\n")

    if not args.no_browser:
        threading.Timer(1.0, lambda: webbrowser.open(url)).start()

    uvicorn.run("server:app", host=args.host, port=args.port, reload=False)


if __name__ == "__main__":
    main()
```

- [ ] **Step 2: Commit**

```bash
git add launch.py
git commit -m "feat: add launch.py entry point"
```

---

## Task 6: Manual Integration Verification

No servo hardware? Use the mock path — the UI still works, moves just won't reach a real arm.

- [ ] **Step 1: Run the full test suite**

```bash
pytest -v
```

Expected: all tests PASS.

- [ ] **Step 2: Start the server**

```bash
python launch.py
```

Expected output:
```
  SO-ARM100 Control Center → http://127.0.0.1:8000
```
Browser opens automatically to the control center.

- [ ] **Step 3: Verify the UI**

1. Page loads showing 6 motor rows and an empty sequence panel.
2. "Not connected" status dot is red.
3. Click **Select port** dropdown — ports on your machine appear.
4. Select your Waveshare board port (e.g. `/dev/tty.usbserial-...`) and click **Connect**.
5. Status dot turns green, shows "Connected".
6. Click any motor row — it highlights purple.
7. Press **→** — the position value updates by 68 units (~5°) and the servo moves.
8. Press **←** — position decreases and servo moves back.
9. Click **+ Add Step** — step appears in the sequence list with motor name and degree value.
10. Add 2–3 more steps.
11. Click **▶ Play** — arm replays each step in order with ~0.6s between moves.
12. Click **×** next to a step to remove it.
13. Click **Clear** — sequence empties.
14. Click **Home All** — all servos return to 2048.

- [ ] **Step 4: Final commit**

```bash
git add -A
git commit -m "chore: verify integration and finalize so-arm100 control center"
```
