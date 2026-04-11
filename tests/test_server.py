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
