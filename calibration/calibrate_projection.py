#!/usr/bin/env python3
"""Estimate a local ground-plane homography from a centered, horizontal chessboard."""

import os
import subprocess
import sys
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Event, Thread
from time import monotonic

import cv2
import numpy as np
import yaml

from calibrate_camera import GRID, SIZE
from preview.align_birdview import ground_view_map
from preview.camera_routes import ROUTES_FILE, SIDES, discover, load_routes, resolve_devices
from preview.preview import capture, load_preview_map

WINDOW = "Ground projection"
LABELS = ("Near Left", "Near Right", "Far Left", "Far Right")
SCALE = 0.75
VIEW_SIZE = (960, 720)
PANEL_WIDTH = 220
OFFSET_LIMIT = 40
STEP_BUTTONS = ((30, -1), (150, 1))
BUTTON_WIDTH = 40
OFFSET_ROWS = (190, 275)
START = b"# BEGIN ground projection\n"
END = b"# END ground projection\n"


def ground_points(board):
    if tuple(board["inner_corners"]) != GRID:
        raise ValueError("Expected a 9 x 6 inner-corner grid.")
    cell, gap = float(board["square_mm"]), float(board["near_edge_mm"])
    if not np.isfinite([cell, gap]).all() or cell <= 0 or gap < 0:
        raise ValueError("Invalid board dimensions.")
    half = (GRID[0] - 1) * cell / 2
    near, far = gap + cell, gap + GRID[1] * cell
    return np.float32([[-half, near], [half, near], [-half, far], [half, far]])


def solve(points, ground):
    nl, nr, fl, fr = points
    outline = points[[0, 1, 3, 2]]
    if (nl[0] >= nr[0] or fl[0] >= fr[0] or nl[1] <= fl[1] or nr[1] <= fr[1]
            or not cv2.isContourConvex(outline) or cv2.contourArea(outline) < 16):
        raise ValueError("Invalid point order. Adjust or retake the four corners.")
    return cv2.getPerspectiveTransform(points, ground)


def draw_corners(image, points, selected=None):
    for i, point in enumerate(points):
        center = tuple(np.rint(point).astype(int))
        color = (0, 210, 255) if i == selected else (0, 255, 0)
        cv2.drawMarker(image, center, (0, 0, 0), cv2.MARKER_CROSS, 15, 4)
        cv2.drawMarker(image, center, color, cv2.MARKER_CROSS, 15, 2)
        x, y = center
        origin = (max(1, min(x + 7, image.shape[1] - 15)), max(16, y - 6))
        cv2.putText(image, str(i + 1), origin, cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 0, 0), 3)
        cv2.putText(image, str(i + 1), origin, cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1)


def save(path, original, h):
    if path.read_bytes() != original:
        raise ValueError("Camera YAML changed. Restart before saving.")
    prefix, sep, tail = original.partition(START)
    if sep:
        old, end, suffix = tail.partition(END)
        if not end:
            raise ValueError("Incomplete projection section in YAML.")
    else:
        suffix = b""
        if b"project_matrix:" in prefix:
            raise ValueError("Unrecognized projection section in YAML.")
    fs = cv2.FileStorage("projection.yaml", cv2.FILE_STORAGE_WRITE | cv2.FILE_STORAGE_MEMORY)
    fs.write("project_matrix", h)
    fs.write("projection_frame", "undistorted_pixels_to_camera_ground_mm_right_forward")
    fs.write("projection_method", "manual_four_inner_corners")
    block = fs.releaseAndGetString().split("---\n", 1)[1].encode("ascii")
    data = prefix.rstrip(b"\n") + b"\n" + START + block + END + suffix
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = tmp.name
    try:
        Path(name).write_bytes(data)
        os.chmod(name, path.stat().st_mode)
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)
    return data


def main():
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        sys.exit("Run from the Raspberry Pi desktop.")
    routes = load_routes()
    if not routes:
        sys.exit("Assign camera directions in preview.py first.")
    ground = ground_points(yaml.safe_load(ROUTES_FILE.with_name("birdview_layout.yaml").read_text())["board"])
    devices = resolve_devices(routes, discover())
    paths = {s: ROUTES_FILE.with_name(s + ".yaml") for s in SIDES}
    originals = {s: p.read_bytes() for s, p in paths.items()}
    maps = {s: load_preview_map(s, SIZE) for s in SIDES}
    latest, stop, threads = {}, Event(), []
    index = 0
    frozen = thumbnail = projection = None
    points = []

    offsets = np.zeros((4, 2), dtype=int)
    selected = 0
    last_settings = None
    save_requested = False

    def settings():
        return tuple(points), tuple(offsets.flat)

    def click(event, x, y, flags, param):
        nonlocal selected
        if event == cv2.EVENT_LBUTTONDOWN:
            if frozen is not None and len(points) < 4 and 0 <= x < VIEW_SIZE[0] and 0 <= y < VIEW_SIZE[1]:
                points.append((x, y))
                return
            if len(points) != 4:
                return
            panel_x = x - VIEW_SIZE[0]
            button = (panel_x - 30) // 42
            if 55 <= y <= 95 and 0 <= button < 4:
                selected = button
                return
            for axis, row in enumerate(OFFSET_ROWS):
                if abs(y - row) <= 18:
                    for left, step in STEP_BUTTONS:
                        if left <= panel_x < left + BUTTON_WIDTH:
                            offsets[selected, axis] = np.clip(offsets[selected, axis] + step, -OFFSET_LIMIT, OFFSET_LIMIT)
                            return

    message = ""
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW, click)
        for device in devices.values():
            t = Thread(target=capture, args=(device, "UYVY", latest, stop), daemon=True)
            t.start()
            threads.append(t)
        while True:
            side = SIDES[index]
            frame, stamp, _ = latest.get(devices[side], (None, 0, 0))
            live = frame is not None and monotonic() - stamp < 1
            if live and frame.shape[:2] != SIZE[::-1]:
                raise ValueError(f"{side}: expected a 1280 x 960 frame.")
            tuning = len(points) == 4
            if tuning and settings() != last_settings:
                last_settings = settings()
                try:
                    adjusted = np.asarray(points) + offsets * SCALE
                    source = (np.float32(adjusted) + 0.5) / SCALE - 0.5
                    if np.any(source < 0) or np.any(source > np.array(SIZE) - 1):
                        raise ValueError("Corner outside image. Adjust its offset.")
                    h = solve(source, ground)
                    projection = h, ground_view_map(side, VIEW_SIZE, h)
                    message = ""
                except (ValueError, cv2.error, np.linalg.LinAlgError) as exc:
                    projection = None
                    message = str(exc)
            if save_requested:
                save_requested = False
                if projection is not None:
                    try:
                        originals[side] = save(paths[side], originals[side], projection[0])
                        message = f"Saved {side}.yaml"
                    except (ValueError, OSError) as exc:
                        message = str(exc)
            if tuning:
                status = "Live ground view" if live else "Waiting for video"
                view = cv2.remap(frame, *projection[1], cv2.INTER_LINEAR) if live and projection else None
                if projection is None:
                    status = "Invalid corners"
                    view = cv2.resize(frozen, VIEW_SIZE, interpolation=cv2.INTER_AREA)
                    draw_corners(view, adjusted, selected)
                hint = "1-4: corner   S: save   Space: retake   R: next   Q: quit"
            else:
                image = frozen
                status = "Frozen"
                hint = f"Click {LABELS[len(points)]}   Space: retake   R: next   Q: quit"
                if frozen is None:
                    status = "Live" if live else "Waiting for video"
                    image = cv2.remap(frame, *maps[side], cv2.INTER_LINEAR) if live else None
                    hint = "Space: freeze   R: next   Q: quit"
                view = cv2.resize(image, VIEW_SIZE, interpolation=cv2.INTER_AREA) if image is not None else None
            if view is None:
                view = np.zeros((*VIEW_SIZE[::-1], 3), np.uint8)
            for line, y in ((f"{side} | {status} | {len(points)}/4 points", 25), (message, 655), (hint, 697)):
                cv2.putText(view, line, (8, y), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 2)
            panel = np.full((VIEW_SIZE[1], PANEL_WIDTH, 3), 36, np.uint8)
            if not tuning:
                draw_corners(view, points)
            if tuning:
                preview = thumbnail.copy()
                draw_corners(preview, adjusted * (preview.shape[1] / VIEW_SIZE[0]), selected)
                cv2.putText(panel, "Frozen corners", (12, 340), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 1)
                panel[350:350 + preview.shape[0]] = preview
                for i in range(4):
                    x = 30 + i * 42
                    cv2.rectangle(panel, (x, 55), (x + 39, 95), (100, 95, 50) if i == selected else (68, 68, 68), -1)
                    cv2.putText(panel, str(i + 1), (x + 12, 82), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 2)
                cv2.putText(panel, LABELS[selected], (30, 128), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1)
                for axis, row in enumerate(OFFSET_ROWS):
                    value = offsets[selected, axis]
                    cv2.putText(panel, "XY"[axis], (30, row - 25), cv2.FONT_HERSHEY_SIMPLEX, .65, (255, 255, 255), 1)
                    label = f"{value:+d} px"
                    width = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .55, 1)[0][0]
                    cv2.putText(panel, label, ((PANEL_WIDTH - width) // 2, row + 6), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
                    for left, step in STEP_BUTTONS:
                        color = (45, 45, 45) if value == step * OFFSET_LIMIT else (68, 68, 68)
                        cv2.rectangle(panel, (left, row - 18), (left + BUTTON_WIDTH - 1, row + 18), color, -1)
                        cv2.putText(panel, "-" if step < 0 else "+", (left + 11, row + 7), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2)
            cv2.imshow(WINDOW, cv2.hconcat([view, panel]))
            key = cv2.waitKey(10) & 255
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key == 32:
                if live:
                    frozen = cv2.remap(frame, *maps[side], cv2.INTER_LINEAR)
                    thumbnail = cv2.resize(frozen, (PANEL_WIDTH, PANEL_WIDTH * 3 // 4), interpolation=cv2.INTER_AREA)
                    points.clear()
                    offsets.fill(0)
                    selected, last_settings, projection = 0, None, None
                    message = "Click the outermost inner corners, one grid cell in from the pattern edges."
                else:
                    message = "Waiting for a live frame."
            elif ord("1") <= key <= ord("4") and tuning:
                selected = key - ord("1")
            elif chr(key).lower() == "s" and len(points) == 4:
                save_requested = True
            elif chr(key).lower() == "r":
                offsets.fill(0)
                selected, last_settings = 0, None
                index = (index + 1) % len(SIDES)
                frozen = projection = None
                points.clear()
                message = ""
    finally:
        stop.set()
        for t in threads:
            t.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError, cv2.error, yaml.YAMLError) as exc:
        sys.exit(str(exc))
