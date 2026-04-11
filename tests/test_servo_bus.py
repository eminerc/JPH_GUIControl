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
