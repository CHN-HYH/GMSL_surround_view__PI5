"""Resolve confirmed camera directions against the current Pi media topology."""

import os
import re
import subprocess
from pathlib import Path
from tempfile import NamedTemporaryFile

import yaml

SIDES = ("front", "back", "left", "right")
BUSES = ("1f00128000.csi", "1f00110000.csi")
PORTS = tuple((bus, channel) for bus in BUSES for channel in (0, 2))
ROUTES_FILE = Path(__file__).resolve().parents[1] / "yaml" / "camera_routes.yaml"


def discover():
    devices = {}
    for media in Path("/dev").glob("media[0-9]*"):
        cmd = ["media-ctl", "-d", str(media)]
        info = subprocess.run(cmd + ["-p"], capture_output=True, text=True).stdout
        sensor = re.search(r"entity \d+: (yh_max96716 [\w-]+) \((\d+) pads?", info)
        bus = next((i for i, name in enumerate(BUSES) if "platform:" + name in info), None)
        if not sensor or bus is None:
            continue
        channels = (0, 2) if int(sensor[2]) >= 3 else (0,)
        fmt = "[fmt:UYVY8_1X16/1280x960 field:none colorspace:smpte170m]"
        for ch in channels:
            entity = f"rp1-cfe-csi2_ch{ch}"
            subprocess.run(cmd + ["-l", f"'csi2':{ch+4} -> '{entity}':0 [1]"], check=True)
            for name, pad in ((sensor[1], ch), ("csi2", ch), ("csi2", ch+4)):
                subprocess.run(cmd + ["-V", f"'{name}':{pad} {fmt}"], check=True)
            devices[(BUSES[bus], ch)] = subprocess.check_output(cmd + ["-e", entity], text=True).strip()
    if not any(devices):
        raise OSError("No Pi GMSL cameras detected. For configured cameras use --devices.")
    return devices


def validate(routes):
    if set(routes) != set(SIDES) or set(routes.values()) != set(PORTS):
        raise ValueError("Expected one distinct CSI route for each of the four directions.")


def load_routes(path=None):
    path = ROUTES_FILE if path is None else Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding="ascii"))
    except FileNotFoundError:
        return None
    try:
        routes = {side: (item["bus"], item["channel"]) for side, item in data.items()}
        validate(routes)
    except (TypeError, KeyError, AttributeError, ValueError) as exc:
        raise ValueError(f"Invalid camera mapping in {path}") from exc
    return routes


def save_routes(routes, path=None):
    validate(routes)
    path = ROUTES_FILE if path is None else Path(path)
    data = {side: dict(zip(("bus", "channel"), routes[side])) for side in SIDES}
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        temp_path = Path(tmp.name)
    try:
        temp_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="ascii")
        os.replace(temp_path, path)
    finally:
        temp_path.unlink(missing_ok=True)


def resolve_devices(routes, ports):
    """Return direction-to-device bindings for a confirmed four-camera setup."""
    validate(routes)
    if set(ports) != set(PORTS):
        raise ValueError("Four registered GMSL routes are required to resolve the saved mapping.")
    return {side: ports[routes[side]] for side in SIDES}
