"""Append-only SQLite frame recording and indexed replay without loading a run."""

from __future__ import annotations

import csv
from pathlib import Path
import sqlite3
import time

try:
    from .protocol import Frame, decode_packet
except ImportError:
    from protocol import Frame, decode_packet


FORMAT_VERSION = "1"


class RecordingWriter:
    """Create a new recording, with one durable transaction per received frame.

    Construct, append and close on the same receiver thread. Readers open their
    own connections. Existing recordings are never overwritten by this class.
    """

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).resolve()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # Exclusive creation keeps an accidental filename reuse from destroying
        # a previous drive. SQLite itself subsequently owns this empty file.
        with self.path.open("xb"):
            pass
        self._connection = sqlite3.connect(str(self.path), timeout=10)
        self._closed = False
        self.count = 0
        try:
            # DELETE journaling keeps the completed recording a single file;
            # committed frames survive an interrupted receiver process.
            self._connection.execute("PRAGMA journal_mode=DELETE")
            self._connection.execute("PRAGMA synchronous=FULL")
            self._connection.executescript("""
                CREATE TABLE metadata (key TEXT PRIMARY KEY, value TEXT NOT NULL);
                CREATE TABLE frames (
                    id INTEGER PRIMARY KEY,
                    received_ns INTEGER NOT NULL,
                    sequence INTEGER NOT NULL,
                    timestamp_ms INTEGER NOT NULL,
                    packet BLOB NOT NULL
                );
            """)
            self._connection.executemany("INSERT INTO metadata VALUES (?, ?)",
                                         [("format", "SCFRAME"),
                                          ("version", FORMAT_VERSION),
                                          ("created_ns", str(time.time_ns()))])
            self._connection.commit()
        except Exception:
            self._connection.close()
            self._closed = True
            raise

    def append(self, frame: Frame, received_ns: int | None = None) -> None:
        if self._closed:
            raise ValueError("recording is closed")
        if received_ns is None:
            received_ns = frame.received_ns if frame.received_ns is not None else time.time_ns()
        # Store the original checked packet so replay uses exactly the same
        # image, row coordinates and control outputs as live reception.
        try:
            self._connection.execute(
                "INSERT INTO frames(id, received_ns, sequence, timestamp_ms, packet) VALUES (?, ?, ?, ?, ?)",
                (self.count + 1, received_ns, frame.sequence, frame.timestamp_ms, frame.raw_packet))
            self._connection.commit()
        except sqlite3.Error:
            self._connection.rollback()
            raise
        self.count += 1

    def close(self) -> None:
        if not self._closed:
            try:
                self._connection.commit()
            finally:
                self._connection.close()
                self._closed = True

    def __enter__(self) -> "RecordingWriter":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


class RecordingReader:
    """Read frames by zero-based index from a separate read-only connection."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path).resolve()
        uri = self.path.as_uri() + "?mode=ro"
        self._connection = sqlite3.connect(uri, uri=True, timeout=10)
        self._closed = False
        try:
            metadata = dict(self._connection.execute("SELECT key, value FROM metadata"))
            if metadata.get("format") != "SCFRAME" or metadata.get("version") != FORMAT_VERSION:
                raise ValueError("unsupported frame recording format")
            self.metadata = metadata
            self.refresh()
        except Exception:
            self._connection.close()
            self._closed = True
            raise

    def refresh(self) -> int:
        """Refresh count if replaying a recording still being appended."""
        if self._closed:
            raise ValueError("recording is closed")
        self.count = self._connection.execute("SELECT COUNT(*) FROM frames").fetchone()[0]
        return self.count

    def get(self, index: int) -> Frame:
        if self._closed:
            raise ValueError("recording is closed")
        if not isinstance(index, int) or not 0 <= index < self.count:
            raise IndexError("frame index outside recording")
        # IDs are contiguous and append-only, allowing an indexed primary-key
        # lookup even for a run containing many thousands of frames.
        record = self._connection.execute(
            "SELECT received_ns, packet FROM frames WHERE id=?", (index + 1,)).fetchone()
        if record is None:
            raise ValueError("recording contains a missing frame")
        return decode_packet(record[1], received_ns=record[0])

    def export_csv(self, path: str | Path) -> None:
        """Export one row per frame; full images remain in the .scframe file."""
        if Path(path).resolve() == self.path:
            raise ValueError("CSV output cannot overwrite the frame recording")
        if Path(path).resolve() == self.path:
            raise ValueError("CSV output must not overwrite the frame recording")
        fields = ("index", "received_ns", "sequence", "timestamp_ms", "state",
                  "state_name", "flags", "width", "height", "deviation",
                  "raw_deviation", "bias", "servo_pwm", "pd_output", "left_pwm",
                  "right_pwm", "wheel_diff", "look_row", "image_encoding")
        with Path(path).open("w", newline="", encoding="utf-8-sig") as output:
            writer = csv.writer(output)
            writer.writerow(fields)
            for index in range(self.count):
                frame = self.get(index)
                writer.writerow((index, *(getattr(frame, field) for field in fields[1:])))

    def close(self) -> None:
        if not self._closed:
            self._connection.close()
            self._closed = True

    def __enter__(self) -> "RecordingReader":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
