"""Collision Manager – deconfliction rule tests."""
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import asyncio
import pytest

from broker.broker import MessageBroker
from services.collision_manager.manager import CollisionManager, haversine_m
from protocol.messages import AltitudeBand


def make_collision():
    broker = MessageBroker()
    config = {
        "collision": {
            "altitude_bands": {
                "LOW":  {"min_m": 30, "max_m": 50},
                "MID":  {"min_m": 60, "max_m": 80},
                "HIGH": {"min_m": 90, "max_m": 110},
            },
            "min_horizontal_separation_m": 15.0,
            "launch_spacing_s": 5.0,
        }
    }
    cm = CollisionManager(broker, config)
    return broker, cm


def test_haversine_zero():
    assert haversine_m(28.614, 77.209, 28.614, 77.209) == 0.0


def test_haversine_known():
    # ~111m per 0.001 deg latitude at this location
    d = haversine_m(28.614, 77.209, 28.615, 77.209)
    assert 100 < d < 120


def test_altitude_band_assignment_unique():
    _, cm = make_collision()
    bands = set()
    for did in ["DRONE-001", "DRONE-002", "DRONE-003"]:
        from services.collision_manager.manager import DroneSnapshot
        cm._snapshots[did] = DroneSnapshot(did)
        band = cm._assign_altitude_band(did)
        cm._snapshots[did].altitude_band = band
        bands.add(band)
    assert len(bands) == 3   # all different bands


def test_launch_queue_ordering():
    _, cm = make_collision()
    can1, pos1 = cm.request_launch("DRONE-001")
    can2, pos2 = cm.request_launch("DRONE-002")
    can3, pos3 = cm.request_launch("DRONE-003")

    # First drone should be able to launch immediately
    assert can1 is True
    assert can2 is False
    assert can3 is False
    assert pos2 == 2
    assert pos3 == 3


def test_launch_queue_confirm():
    import time
    _, cm = make_collision()
    cm.request_launch("DRONE-001")
    cm.confirm_launched("DRONE-001")
    # After confirm, DRONE-001 removed from queue
    assert "DRONE-001" not in cm.get_launch_queue()


def test_sector_ownership():
    _, cm = make_collision()
    assert cm.assign_sector("DRONE-001", "A") is True
    # DRONE-002 cannot take same sector
    assert cm.assign_sector("DRONE-002", "A") is False
    # DRONE-001 can re-claim its own sector
    assert cm.assign_sector("DRONE-001", "A") is True


def test_sector_map():
    _, cm = make_collision()
    cm.assign_sector("DRONE-001", "A")
    cm.assign_sector("DRONE-002", "B")
    m = cm.get_sector_map()
    assert m["A"] == "DRONE-001"
    assert m["B"] == "DRONE-002"
