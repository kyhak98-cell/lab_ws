"""Resolve the bundled hospital asset used with this package's Nav2 map."""
from pathlib import Path


def hospital_usd():
    return Path(__file__).resolve().parents[1] / "assets" / "hospital_lobby_shared_reach.usda"
