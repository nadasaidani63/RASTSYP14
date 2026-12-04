"""Gateway <-> command post long-distance link over TCP (replaces living_map_link_sim).

Store and forward with acknowledgements, a retry every few seconds and atomic JSON
storage with a backup, applied to the two message streams of the system:

* gateway -> command post : snapshots (String JSON). Only the NEWEST matters: during an
  outage older unacknowledged snapshots are replaced: only the newest state is sent
  when the link returns.
* command post -> gateway : commands (missions, E-STOP, demo controls). EVERY command is
  kept on disk until acknowledged and re-sent with the same id; the gateway already
  ignores a repeated ``request_id`` so a retry is never executed twice.

Wire format: one JSON object per line.
  {"t":"msg","id":17,"kind":"snapshot"|"command","data":"..."}   a message
  {"t":"ack","id":17}                                            receipt
  {"t":"ping"}                                                   keep-alive
Pure Python: sockets and threads only, no ROS (tested on any PC).
"""
from __future__ import annotations

import json
import os
import secrets
from pathlib import Path
import socket
import threading
import time
from typing import Callable, Optional


def encode_line(obj: dict) -> bytes:
    return (json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8")


def decode_line(raw: bytes) -> Optional[dict]:
    try:
        obj = json.loads(raw.decode("utf-8"))
    except (UnicodeDecodeError, ValueError):
        return None
    return obj if isinstance(obj, dict) and isinstance(obj.get("t"), str) else None


def _atomic_write(path: Path, data: str) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


class Outbox:
    """Messages waiting for an ACK. ``newest_only`` kinds keep a single (latest) entry."""

    def __init__(self, persist_path: Optional[str] = None, newest_only: tuple = ("snapshot",)):
        self.newest_only = set(newest_only)
        self.path = Path(persist_path) if persist_path else None
        self.lock = threading.Lock()
        self.items: dict[int, dict] = {}
        self.next_id = 1
        # Distinguishes this sender's id sequence from a previous run's (receiver dedup key).
        self.epoch = secrets.token_hex(4)
        if self.path is not None:
            self._load()

    def _load(self) -> None:
        for candidate in (self.path, self.path.with_suffix(self.path.suffix + ".bak")):
            try:
                data = json.loads(candidate.read_text(encoding="utf-8"))
                self.items = {int(k): v for k, v in data.get("items", {}).items()}
                self.next_id = max(int(data.get("next_id", 1)), max(self.items, default=0) + 1)
                self.epoch = str(data.get("epoch") or self.epoch)
                return
            except (OSError, ValueError, TypeError, AttributeError):
                continue

    def _save(self) -> None:
        if self.path is None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        text = json.dumps({"epoch": self.epoch, "next_id": self.next_id, "items": {str(k): v for k, v in self.items.items()
                                                              if v["kind"] not in self.newest_only}})
        _atomic_write(self.path, text)
        _atomic_write(self.path.with_suffix(self.path.suffix + ".bak"), text)

    def add(self, kind: str, data: str) -> int:
        with self.lock:
            if kind in self.newest_only:
                for key in [k for k, v in self.items.items() if v["kind"] == kind]:
                    del self.items[key]
            msg_id = self.next_id
            self.next_id += 1
            self.items[msg_id] = {"kind": kind, "data": data, "sent_at": 0.0}
            if kind not in self.newest_only:
                self._save()
            return msg_id

    def ack(self, msg_id: int) -> bool:
        with self.lock:
            item = self.items.pop(int(msg_id), None)
            if item is not None and item["kind"] not in self.newest_only:
                self._save()
            return item is not None

    def due(self, now: float, retry_s: float) -> list[tuple[int, dict]]:
        with self.lock:
            out = []
            for msg_id in sorted(self.items):
                item = self.items[msg_id]
                if now - item["sent_at"] >= retry_s:
                    item["sent_at"] = now
                    out.append((msg_id, dict(item)))
            return out

    def reset_timers(self) -> None:
        """After a reconnect everything pending goes out at once."""
        with self.lock:
            for item in self.items.values():
                item["sent_at"] = 0.0

    def __len__(self) -> int:
        return len(self.items)


class Endpoint:
    """One side of the link: ``server`` (command post) or ``client`` (gateway).

    ``on_message(kind, data)`` is called from the link thread for each new message.
    ``on_status(up)`` is called when the connection comes up or goes down.
    """

    def __init__(self, mode: str, host: str, port: int, outbox: Outbox,
                 on_message: Callable[[str, str], None], on_status: Callable[[bool], None] = lambda up: None,
                 retry_s: float = 3.0, ping_s: float = 2.0, dead_after_s: float = 8.0, log=print):
        if mode not in {"server", "client"}:
            raise ValueError("mode must be server or client")
        self.mode, self.host, self.port = mode, host, port
        self.outbox = outbox
        self.on_message, self.on_status = on_message, on_status
        self.retry_s, self.ping_s, self.dead_after_s = retry_s, ping_s, dead_after_s
        self.log = log
        self.enabled = True
        self.up = False
        self._sock: Optional[socket.socket] = None
        self._server: Optional[socket.socket] = None
        self._stop = threading.Event()
        self._seen: dict[tuple, float] = {}   # received (epoch, id) pairs (dedup of retries)
        self._thread = threading.Thread(target=self._run, daemon=True)

    # -- public ------------------------------------------------------------
    def start(self) -> "Endpoint":
        self._thread.start()
        return self

    def stop(self) -> None:
        self._stop.set()
        self._close()
        if self._server is not None:
            try:
                self._server.close()
            except OSError:
                pass
        self._thread.join(timeout=2.0)

    def set_enabled(self, enabled: bool) -> None:
        """Rehearsal switch: a disabled link behaves exactly like an outage."""
        self.enabled = enabled
        if not enabled:
            self._close()

    @property
    def bound_port(self) -> int:
        return self._server.getsockname()[1] if self._server is not None else self.port

    # -- internals ---------------------------------------------------------
    def _set_up(self, up: bool) -> None:
        if up != self.up:
            self.up = up
            if up:
                self.outbox.reset_timers()
            self.on_status(up)

    def _close(self) -> None:
        sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self._set_up(False)

    def _connect(self) -> Optional[socket.socket]:
        if self.mode == "client":
            try:
                return socket.create_connection((self.host, self.port), timeout=3.0)
            except OSError:
                return None
        if self._server is None:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind((self.host, self.port))
            srv.listen(1)
            srv.settimeout(0.5)
            self._server = srv
        try:
            conn, addr = self._server.accept()
            self.log(f"uplink: gateway connected from {addr[0]}")
            return conn
        except (socket.timeout, OSError):
            return None

    def _run(self) -> None:
        while not self._stop.is_set():
            if not self.enabled:
                time.sleep(0.2)
                continue
            sock = self._connect()
            if sock is None:
                time.sleep(0.5 if self.mode == "server" else 2.0)
                continue
            sock.settimeout(0.2)
            self._sock = sock
            self._set_up(True)
            self._session(sock)
            self._close()

    def _session(self, sock: socket.socket) -> None:
        buf = b""
        last_rx = last_ping = time.monotonic()
        while not self._stop.is_set() and self.enabled and self._sock is sock:
            now = time.monotonic()
            try:
                for msg_id, item in self.outbox.due(now, self.retry_s):
                    sock.sendall(encode_line({"t": "msg", "e": self.outbox.epoch, "id": msg_id, "kind": item["kind"], "data": item["data"]}))
                if now - last_ping >= self.ping_s:
                    sock.sendall(encode_line({"t": "ping"}))
                    last_ping = now
                chunk = sock.recv(65536)
                if not chunk:
                    return
                buf += chunk
                last_rx = now
            except socket.timeout:
                if now - last_rx > self.dead_after_s:
                    self.log("uplink: no traffic, connection considered lost")
                    return
                continue
            except OSError:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self._handle(sock, decode_line(raw))

    def _handle(self, sock: socket.socket, obj: Optional[dict]) -> None:
        if obj is None:
            return
        kind = obj.get("t")
        if kind == "ack":
            self.outbox.ack(int(obj.get("id", 0)))
        elif kind == "msg":
            msg_id = int(obj.get("id", 0))
            try:
                sock.sendall(encode_line({"t": "ack", "id": msg_id}))
            except OSError:
                return
            now = time.monotonic()
            key = (str(obj.get("e", "")), msg_id)
            if key in self._seen:
                return
            self._seen[key] = now
            if len(self._seen) > 2048:
                for old in sorted(self._seen, key=self._seen.get)[:1024]:
                    del self._seen[old]
            self.on_message(str(obj.get("kind", "")), str(obj.get("data", "")))
