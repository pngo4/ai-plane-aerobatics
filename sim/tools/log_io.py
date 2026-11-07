"""Shared, offline-only flight-log message reader.

    from log_io import iter_log_messages
    for message in iter_log_messages("flight.BIN", ["ATT"]): ...
"""

from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from pathlib import Path
from typing import Any


@contextmanager
def open_flight_log(path: str | Path) -> Iterator[Any]:
    """Open a local flight log, closing it even if decoding fails."""
    path = Path(path)
    if not path.is_file():
        raise ValueError(f"Flight log does not exist: {path}")
    if path.suffix.lower() not in {".bin", ".log", ".tlog"}:
        raise ValueError("Expected a .BIN, .log or .tlog flight log")
    from pymavlink import mavutil

    connection = mavutil.mavlink_connection(str(path), robust_parsing=True)
    try:
        yield connection
    finally:
        connection.close()


def iter_log_messages(path: str | Path, types: Sequence[str]) -> Iterator[Any]:
    """Yield selected messages using the shared local log opener."""
    with open_flight_log(path) as connection:
        while True:
            message = connection.recv_match(type=list(types))
            if message is None:
                break
            yield message
