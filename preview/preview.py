#!/usr/bin/env python3
"""Preview four GMSL cameras in a single window."""

import argparse
import os
import subprocess
import sys
from collections import deque
from threading import Event, Thread
from time import monotonic

import cv2
import numpy as np

import yaml

from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preview.camera_routes import PORTS, ROUTES_FILE, SIDES, discover, load_routes, resolve_devices, save_routes
WINDOW = "GMSL preview"


def capture(device, fourcc, latest, stop):
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    stamps = deque(maxlen=31)
    try:
        if not cap.isOpened():
            raise RuntimeError("Could not open camera")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 960)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 2)
        while not stop.is_set():
            ok, frame = cap.read()
            if not ok or frame is None:
                raise RuntimeError("Frame read failed")
            if frame.shape[2:] == (2,) and fourcc == "UYVY":
                frame = cv2.cvtColor(frame, cv2.COLOR_YUV2BGR_UYVY)
            if frame.shape[2:] != (3,):
                raise RuntimeError(f"Unsupported frame shape: {frame.shape}")
            stamps.append(monotonic())
            fps = (len(stamps) - 1) / max(stamps[-1] - stamps[0], 1e-6)
            latest[device] = frame, stamps[-1], fps
    except (RuntimeError, cv2.error) as exc:
        latest[device] = None, 0, 0.0
        print(f"{device}: {exc}", file=sys.stderr, flush=True)
    finally:
        cap.release()


def load_preview_map(side, output_size=(480, 360)):
    path = ROUTES_FILE.with_name(f"{side}.yaml")
    fs = cv2.FileStorage(str(path), cv2.FILE_STORAGE_READ)
    try:
        if not fs.isOpened():
            raise OSError(f"Cannot open {path}")
        model = fs.getNode("model").string()
        k = fs.getNode("camera_matrix").mat()
        d = fs.getNode("dist_coeffs").mat()
        size = fs.getNode("resolution").mat()
        if size is None or tuple(size.ravel()) != (1280, 960) or k is None or d is None:
            raise ValueError(f"Invalid calibration in {path}")
        # Project directly into the preview tile with the same field of view.
        output_k = k.copy()
        output_k[0] *= output_size[0] / 1280
        output_k[1] *= output_size[1] / 960
        if model == "pinhole":
            return cv2.initUndistortRectifyMap(k, d, None, output_k, output_size, cv2.CV_16SC2)
        if model == "fisheye":
            return cv2.fisheye.initUndistortRectifyMap(k, d, np.eye(3), output_k, output_size, cv2.CV_16SC2)
        raise ValueError(f"Unknown calibration model in {path}: {model}")
    finally:
        fs.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--undistorted", action="store_true", help="Preview using the saved per-camera calibration")
    modes.add_argument("--projected", action="store_true", help="Show separate ground views at 1 mm per pixel")
    parser.add_argument("--devices", nargs=4, metavar=SIDES, help="Configured capture devices in front, back, left, right order")
    args = parser.parse_args()
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        parser.exit(1, "Run from a terminal on the Raspberry Pi desktop.\n")
    ports = {} if args.devices else discover()
    devices = args.devices or [ports.get(port) for port in PORTS]
    routes = None
    message = ""
    if not args.devices:
        try:
            routes = load_routes()
        except (ValueError, yaml.YAMLError) as exc:
            print(exc, file=sys.stderr)
            message = "Invalid mapping. Press M to assign cameras."
    def order_for_preview():
        if routes and set(ports) == set(PORTS):
            by_side = resolve_devices(routes, ports)
            return [devices.index(by_side[side]) for side in SIDES]
        return list(range(4))

    order = order_for_preview()
    if (args.undistorted or args.projected) and not args.devices and (not routes or set(ports) != set(PORTS)):
        parser.error("Calibrated preview needs four registered cameras and confirmed directions.")
    maps = {side: load_preview_map(side) for side in SIDES} if args.undistorted else {}
    if args.projected:
        from preview.align_birdview import ground_view_map

        maps = {side: ground_view_map(side) for side in SIDES}
    selected = None
    active = [d for d in devices if d]
    if len({os.path.realpath(d) for d in active}) != len(active):
        parser.error("Specify a different capture device for each view.")
    print("Capture devices:", devices, flush=True)
    latest, stop = {}, Event()
    canvas = np.zeros((756, 960, 3), np.uint8)

    def online(slot):
        frame, stamp, _ = latest.get(devices[slot], (None, 0, 0))
        return frame is not None and monotonic() - stamp < 1

    def click(event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN or selected is None or not (0 <= x < 960 and 0 <= y < 720):
            return
        slot = (y // 360) * 2 + x // 480
        if slot not in selected and online(slot):
            selected.append(slot)

    threads = []
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW, click)
        for device in active:
            thread = Thread(target=capture, args=(device, "UYVY", latest, stop), daemon=True)
            thread.start()
            threads.append(thread)
        while True:
            for i, slot in enumerate(order):
                device = devices[slot]
                name = f"Port {slot + 1}"
                if selected is not None:
                    if slot in selected:
                        name += f" -> {SIDES[selected.index(slot)]}"
                elif args.devices or (routes and set(ports) == set(PORTS)):
                    name = SIDES[i]
                row, col = divmod(i, 2)
                tile = canvas[row*360:(row+1)*360, col*480:(col+1)*480]
                frame, stamp, fps = latest.get(device, (None, 0, 0))
                if frame is not None and monotonic() - stamp < 1:
                    if maps:
                        if frame.shape[:2] != (960, 1280):
                            raise ValueError(f"{name}: expected a 1280 x 960 frame.")
                        cv2.remap(frame, *maps[name], cv2.INTER_LINEAR, dst=tile)
                    else:
                        cv2.resize(frame, (480, 360), dst=tile, interpolation=cv2.INTER_AREA)
                    label = f"{name}  {fps:.1f} FPS"
                else:
                    tile.fill(0)
                    label = f"{name}  0 FPS  No signal"
                cv2.putText(tile, label, (8, 23), cv2.FONT_HERSHEY_SIMPLEX,
                            0.62, (255, 255, 255), 1, cv2.LINE_AA)
            if selected is not None:
                if len(selected) < 4:
                    hint = f"Click the {SIDES[len(selected)].upper()} camera   |   Esc: cancel"
                else:
                    hint = "Enter: save   |   Esc: cancel"
                    if not all(online(slot) for slot in selected):
                        hint = "Waiting for four live cameras   |   Esc: cancel"
            elif args.projected:
                hint = "Ground views   |   1 mm/pixel   |   Forward is up   |   Q: quit"
            elif maps:
                hint = "Undistorted   |   Q: quit"
            elif args.devices:
                hint = "Manual device order   |   Q: quit"
            else:
                hint = message or "M: assign camera directions   |   Q: quit"
            canvas[720:].fill(30)
            cv2.putText(canvas, hint, (8, 744), cv2.FONT_HERSHEY_SIMPLEX,
                        0.62, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, canvas)
            key = cv2.waitKey(20) & 255
            if key in (ord("m"), ord("M")) and not args.devices and not maps:
                if all(online(slot) for slot in range(4)):
                    selected = []
                    order = list(range(4))
                    message = ""
                else:
                    message = "Four live cameras required. Press M to retry."
            elif selected is not None and key == 27:
                selected = None
                order = order_for_preview()
                message = ""
            elif selected is not None and key in (10, 13) and len(selected) == 4:
                if all(online(slot) for slot in selected):
                    confirmed = dict(zip(SIDES, (PORTS[slot] for slot in selected)))
                    try:
                        save_routes(confirmed)
                    except OSError as exc:
                        print(f"Failed to save mapping: {exc}", file=sys.stderr)
                    else:
                        routes = confirmed
                        selected = None
                        order = order_for_preview()
                        message = "Mapping saved   |   M: reassign   |   Q: quit"
            elif key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError, cv2.error) as exc:
        sys.exit(str(exc))
