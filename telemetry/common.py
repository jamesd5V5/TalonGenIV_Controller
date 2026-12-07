"""Shared bits for the telemetry tools."""

from pathlib import Path

# Logs live in <project>/logs, next to cli.py.
LOG_DIR = Path(__file__).resolve().parent.parent / "logs"


def hexs(data: bytes) -> str:
    """Bytes as spaced hex, e.g. "24 32 30"."""
    return " ".join(f"{b:02X}" for b in data)
