"""Radio transports for the gateway.

The gateway only needs ``RadioFrame`` objects (a 33-byte beacon frame plus
optional link metrics). Where they come from - a serial radio or the
simulated RF mesh - is hidden behind ``Transport``.

Wire format on the serial line (hardware spec not yet provided, so kept
minimal and configurable): raw 33-byte beacon frames back to back. If the
radio module appends link metrics, enable ``rssi_trailer`` and each frame is
followed by two signed bytes: RSSI (dBm) and SNR (dB). Nothing here assumes a
specific modem, port or baud rate.
"""
from __future__ import annotations

import logging
import struct
import time
from abc import ABC, abstractmethod
from collections import deque
from dataclasses import dataclass
from typing import Callable, Optional

from living_map_beacons.protocol import FRAME_SIZE, PROTOCOL_VERSION, validate_crc

log = logging.getLogger(__name__)


@dataclass(frozen=True)
class RadioFrame:
    data: bytes
    rssi_dbm: Optional[float] = None
    snr_db: Optional[float] = None
    received_at: float = 0.0

    @property
    def link_quality(self) -> Optional[float]:
        """0..1 estimate from RSSI (-120 dBm -> 0, -30 dBm -> 1); None if unknown."""
        if self.rssi_dbm is None:
            return None
        return max(0.0, min(1.0, (self.rssi_dbm + 120.0) / 90.0))


class FrameParser:
    """Resynchronising stream parser for fixed-size beacon frames.

    Feed arbitrary byte chunks; complete frames with a valid CRC are returned.
    Garbage, truncated and corrupted frames are skipped one byte at a time
    until the stream realigns. Counters are kept for diagnostics.
    """

    def __init__(self, rssi_trailer: bool = False, max_buffer: int = 4096):
        self.trailer = 2 if rssi_trailer else 0
        self.size = FRAME_SIZE + self.trailer
        self.max_buffer = max_buffer
        self._buf = bytearray()
        self.frames_ok = 0
        self.bytes_discarded = 0
        self.crc_errors = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, chunk: bytes, now: float = 0.0) -> list[RadioFrame]:
        self._buf += chunk
        out: list[RadioFrame] = []
        buf = self._buf
        while len(buf) >= self.size:
            if buf[0] != PROTOCOL_VERSION:
                del buf[0]
                self.bytes_discarded += 1
                continue
            frame = bytes(buf[:FRAME_SIZE])
            if not validate_crc(frame):
                self.crc_errors += 1
                del buf[0]  # maybe a false start: resync on the next byte
                self.bytes_discarded += 1
                continue
            rssi = snr = None
            if self.trailer:
                rssi, snr = struct.unpack("!bb", bytes(buf[FRAME_SIZE:self.size]))
                rssi, snr = float(rssi), float(snr)
            del buf[:self.size]
            self.frames_ok += 1
            out.append(RadioFrame(frame, rssi, snr, now))
        if len(buf) > self.max_buffer:  # never grow without bound
            drop = len(buf) - self.size
            del buf[:drop]
            self.bytes_discarded += drop
        return out


class Transport(ABC):
    """Source of beacon frames for the gateway."""

    @abstractmethod
    def poll(self) -> list[RadioFrame]:
        """Return frames received since the last call (never blocks long)."""

    @property
    @abstractmethod
    def connected(self) -> bool: ...

    def close(self) -> None:
        pass


class SimTransport(Transport):
    """In-memory transport used by the simulated RF path and by tests."""

    def __init__(self):
        self._q: deque[RadioFrame] = deque()

    def push(self, data: bytes, rssi_dbm: Optional[float] = None,
             snr_db: Optional[float] = None, now: Optional[float] = None) -> None:
        self._q.append(RadioFrame(bytes(data), rssi_dbm, snr_db,
                                  time.time() if now is None else now))

    def poll(self) -> list[RadioFrame]:
        out = list(self._q)
        self._q.clear()
        return out

    @property
    def connected(self) -> bool:
        return True


class SerialTransport(Transport):
    """pyserial radio. Port, baud and timeout are configuration, not constants.

    On a serial error the port is closed and re-opened no more often than
    every ``reconnect_s`` seconds; the parser buffer is cleared on reconnect so
    a half frame from before the outage cannot corrupt the next one.
    """

    def __init__(self, port: str, baud: int = 115200, timeout: float = 0.05,
                 rssi_trailer: bool = False, reconnect_s: float = 2.0,
                 serial_factory: Optional[Callable] = None,
                 clock: Callable[[], float] = time.monotonic):
        if serial_factory is None:
            import serial  # imported lazily: not needed for the simulated path
            serial_factory = serial.Serial
        self._factory = serial_factory
        self.port, self.baud, self.timeout = port, baud, timeout
        self.reconnect_s = reconnect_s
        self._clock = clock
        self.parser = FrameParser(rssi_trailer)
        self._ser = None
        self._next_try = 0.0
        self.disconnects = 0

    @property
    def connected(self) -> bool:
        return self._ser is not None

    def _open(self) -> None:
        now = self._clock()
        if now < self._next_try:
            return
        try:
            self._ser = self._factory(self.port, self.baud, timeout=self.timeout)
            self.parser.reset()
            log.info("serial radio opened: %s @ %d", self.port, self.baud)
        except Exception as exc:  # SerialException, OSError, ...
            self._ser = None
            self._next_try = now + self.reconnect_s
            log.warning("serial radio unavailable (%s): %s", self.port, exc)

    def poll(self) -> list[RadioFrame]:
        if self._ser is None:
            self._open()
            if self._ser is None:
                return []
        try:
            waiting = getattr(self._ser, "in_waiting", 0)
            chunk = self._ser.read(waiting or 1)
        except Exception as exc:
            log.warning("serial radio lost: %s", exc)
            self.close()
            self.disconnects += 1
            self._next_try = self._clock() + self.reconnect_s
            return []
        return self.parser.feed(chunk, time.time()) if chunk else []

    def close(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None
