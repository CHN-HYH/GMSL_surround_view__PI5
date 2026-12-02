#!/usr/bin/env python3
"""Calibrate one GMSL camera at a time using a 9 x 6 inner-corner board."""

import os
import subprocess
import sys
from dataclasses import dataclass, field
from tempfile import NamedTemporaryFile
from threading import Event, Thread
from time import monotonic

import cv2
import numpy as np
import yaml

from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preview.preview import capture
from preview.camera_routes import ROUTES_FILE, SIDES, discover, load_routes, resolve_devices

SIZE = (1280, 960)
GRID = (9, 6)
BOARD = np.zeros((54, 3), np.float32)
BOARD[:, :2] = np.mgrid[:9, :6].T.reshape(-1, 2) * 20
WINDOW = "GMSL calibration"
AUTO_COUNT = 12
CRITERIA = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)


@dataclass
class Session:
    samples: list = field(default_factory=list)
    results: dict = field(default_factory=dict)
    model: str = ""
    saved: bool = False
    anchor: object = None
    since: float = 0

    def auto_sample(self, corners, stamp):
        if corners is None:
            self.anchor = None
            return "Show all 54 corners."
        if self.anchor is None or np.linalg.norm(corners - self.anchor, axis=2).max() > 4:
            self.anchor, self.since = corners.copy(), stamp
        if stamp - self.since < 0.5:
            return "Hold the board steady."
        for previous in self.samples:
            if any(np.linalg.norm(corners - pose, axis=2).mean() < 22
                   for pose in (previous, previous[::-1])):
                return "Move or tilt the board to a new pose."
        self.samples.append(corners.copy())
        self.anchor = None
        return "Sample added. Move or tilt the board."


def find_corners(frame):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    small = cv2.resize(gray, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
    found, corners = cv2.findChessboardCorners(small, GRID, flags)
    if not found:
        return None
    return cv2.cornerSubPix(gray, corners * 2, (5, 5), (-1, -1), CRITERIA)


def calculate(samples):
    results = {}
    for model in ("pinhole", "fisheye"):
        try:
            if model == "pinhole":
                rms, k, d, _, _ = cv2.calibrateCamera([BOARD] * len(samples), samples, SIZE, None, None)
                maps = cv2.initUndistortRectifyMap(k, d, None, k, SIZE, cv2.CV_16SC2)
            else:
                flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_CHECK_COND | cv2.fisheye.CALIB_FIX_SKEW
                rms, k, d, _, _ = cv2.fisheye.calibrate(
                    [BOARD.reshape(-1, 1, 3)] * len(samples), samples, SIZE, None, None, flags=flags)
                maps = cv2.fisheye.initUndistortRectifyMap(k, d, np.eye(3), k, SIZE, cv2.CV_16SC2)
            if np.isfinite(rms) and np.isfinite(k).all() and np.isfinite(d).all() and min(k[0, 0], k[1, 1]) > 0:
                results[model] = rms, k, d, maps
        except cv2.error as exc:
            print(f"{model} calibration failed: {exc}", file=sys.stderr)
    return results


def save(side, state):
    path = ROUTES_FILE.parent / f"{side}.yaml"
    rms, k, d, _ = state.results[state.model]
    with NamedTemporaryFile(dir=path.parent, suffix=".yaml", delete=False) as temp:
        name = temp.name
    try:
        fs = cv2.FileStorage(name, cv2.FILE_STORAGE_WRITE)
        try:
            if not fs.isOpened():
                raise OSError(f"Cannot write {name}")
            for key, value in (("model", state.model), ("resolution", np.int32(SIZE)),
                               ("camera_matrix", k), ("dist_coeffs", d), ("rms", rms)):
                fs.write(key, value)
        finally:
            fs.release()
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)
    return path


def main():
    routes = load_routes()
    if not routes:
        sys.exit("Assign directions in preview.py first.")
    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        sys.exit("Run from a Raspberry Pi desktop terminal.")
    devices = resolve_devices(routes, discover())
    sessions = {side: Session() for side in SIDES}
    index = 0
    latest, stop, threads = {}, Event(), []
    last_frame = {}
    message = "Move the board between samples."
    confirm_exit = False
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        for device in devices.values():
            thread = Thread(target=capture, args=(device, "UYVY", latest, stop), daemon=True)
            thread.start()
            threads.append(thread)
        while True:
            side = SIDES[index]
            state = sessions[side]
            frame, stamp, _ = latest.get(devices[side], (None, 0, 0))
            live = frame is not None and monotonic() - stamp < 1
            corners = None
            auto_complete = False
            if not live:
                state.anchor = None
                image = np.zeros((720, 960, 3), np.uint8)
                mode = "Waiting for video"
                keys = "Check camera signal   R: next   Esc: exit"
            elif frame.shape[:2] != SIZE[::-1]:
                raise OSError(f"{side}: expected 1280 x 960, got {frame.shape[:2][::-1]}.")
            elif state.model:
                rms, _, _, maps = state.results[state.model]
                image = cv2.remap(frame, *maps, cv2.INTER_LINEAR)
                mode = f"Undistorted: {state.model} | RMS {rms:.2f} px"
                keys = "Space: return to sampling   M: model   S: save   R: next   Esc: exit"
            else:
                if last_frame.get(side, (None,))[0] != stamp:
                    last_frame[side] = stamp, find_corners(frame)
                    if len(state.samples) < AUTO_COUNT:
                        message = state.auto_sample(last_frame[side][1], stamp)
                        auto_complete = len(state.samples) == AUTO_COUNT
                corners = last_frame[side][1]
                if corners is not None:
                    frame = frame.copy()
                    cv2.drawChessboardCorners(frame, GRID, corners, True)
                image = frame
                mode = "Original"
                keys = "Space: sample   C: calculate   R: next   Esc: exit"
                if len(state.samples) < AUTO_COUNT:
                    keys = f"Auto capture: {len(state.samples)}/{AUTO_COUNT}   R: next   Esc: exit"
                elif auto_complete:
                    message = "12 samples collected. Calculating..."
            view = cv2.resize(image, (960, 720), interpolation=cv2.INTER_AREA)
            status = "saved" if state.saved else "unsaved"
            for line, y in ((f"{side} | {mode} | {len(state.samples)} samples | {status}", 26),
                            (message, 660), (keys, 696)):
                cv2.putText(view, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, view)
            key = cv2.waitKey(1) & 255
            if cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if auto_complete:
                key = ord("c")
            if key == 255:
                continue
            if key == 27:
                if confirm_exit or not any(s.samples and not s.saved for s in sessions.values()):
                    break
                confirm_exit = True
                message = "Unsaved progress. Press Esc again to exit."
                continue
            confirm_exit = False
            if key == 32:
                if state.model:
                    state.model = ""
                    message = "Sampling resumed. Move the board, then press Space."
                elif len(state.samples) < AUTO_COUNT:
                    message = "Auto capture is active. Hold a new pose steady."
                elif corners is None:
                    message = "All 54 corners must be visible."
                else:
                    state.samples.append(corners.copy())
                    state.results.clear()
                    state.saved = False
                    message = "Sample added. Move or tilt the board."
            elif chr(key).lower() == "c" and not state.model:
                if len(state.samples) < AUTO_COUNT:
                    message = "Collect at least 12 samples before calculating."
                else:
                    state.results = calculate(state.samples)
                    state.model = next(iter(state.results), "")
                    state.saved = False
                    message = "Check straight edges before saving." if state.model else "Calibration failed. Add varied poses."
            elif chr(key).lower() == "m" and state.model and len(state.results) == 2:
                state.model = "fisheye" if state.model == "pinhole" else "pinhole"
                state.saved = False
            elif chr(key).lower() == "s" and state.model:
                try:
                    message = f"Saved {save(side, state).name}"
                    state.saved = True
                except (OSError, cv2.error) as exc:
                    message = "Save failed. See terminal and retry."
                    print(exc, file=sys.stderr)
            elif chr(key).lower() == "r":
                state.anchor = None
                index = (index + 1) % len(SIDES)
                message = ""
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.CalledProcessError, cv2.error, yaml.YAMLError) as exc:
        sys.exit(str(exc))
