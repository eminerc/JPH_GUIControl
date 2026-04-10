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
        servo_id = header[2]
        data_len = header[3] - 2  # strip ERR byte and CSUM byte
        data = self._serial.read(data_len + 1)  # data bytes + CSUM
        if len(data) < data_len + 1:
            return None
        response_csum = self._checksum([servo_id, header[3], header[4]] + list(data[:data_len]))
        if data[data_len] != response_csum:
            return None
        if data_len == 2:
            return data[0] | (data[1] << 8)
        return data[0]

    def read_positions(self) -> dict[int, int]:
        if not self.is_connected:
            return {}
        positions = {}
        for sid in self.servo_ids:
            val = self._read_packet(sid, ADDR_PRESENT_POSITION, 2)
            if val is not None:
                positions[sid] = val
        return positions

    def set_position(self, servo_id: int, position: int, speed: int = 500):
        if not self.is_connected:
            raise RuntimeError("ServoBus is not connected")
        position = max(0, min(4095, position))
        speed = max(0, min(4095, speed))
        self._write_packet(servo_id, ADDR_MOVING_SPEED, speed)
        self._write_packet(servo_id, ADDR_GOAL_POSITION, position)
