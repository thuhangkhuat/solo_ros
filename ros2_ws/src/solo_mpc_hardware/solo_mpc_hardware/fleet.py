"""Logical UAV names are independent of the physical SOLO_NAME bridge."""
from pathlib import Path

import yaml


def fleet_names(path):
    fleet = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    names = [u["name"] for u in fleet["uavs"]]
    if not names or len(names) != len(set(names)):
        raise ValueError("expected unique fleet names")
    return names


def select_uav(names, requested):
    if not requested and len(names) == 1:
        return names[0]
    if requested not in names:
        raise ValueError(f"uav_name (--uav) must select a fleet member from {names}")
    return requested


def mpc_prefix(names, name):
    return f"/{name}/mpc" if len(names) > 1 else "/mpc"


def vehicle_status(record, name):
    """Keep fleet context, even before the selected UAV has reported a pose."""
    vehicles = record["vehicles"]
    local = {name: vehicles[name]} if name in vehicles else {}
    return {**record, "vehicles": local}
