#!/usr/bin/env python3
"""Align four ground views on the rig plane. Heading is CCW from rig +X."""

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

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from preview.camera_routes import ROUTES_FILE, SIDES, discover, load_routes, resolve_devices

WINDOW = "Bird view alignment"
LAYOUT = ROUTES_FILE.with_name("birdview_layout.yaml")
WIDTH, HEIGHT = 800, 640
SIZE = (1280, 960)
DEFAULTS = ((0, 75, 90), (0, -75, -90), (-70, 3.5, 180), (70, -3.5, 0))
FIELDS = ("x_mm", "y_mm", "heading_deg")


def read_camera(side, project_matrix=None):
    fs = cv2.FileStorage(str(ROUTES_FILE.with_name(f"{side}.yaml")), cv2.FILE_STORAGE_READ)
    try:
        if project_matrix is None:
            frame = fs.getNode("projection_frame").string()
            project_matrix = fs.getNode("project_matrix").mat()
            if frame != "undistorted_pixels_to_camera_ground_mm_right_forward" or project_matrix is None:
                raise ValueError(f"{side}: save the local projection matrix first.")
        h = project_matrix
        inverse = np.linalg.inv(h)
        if not np.isfinite(inverse).all():
            raise ValueError(f"{side}: invalid projection matrix.")
        k = fs.getNode("camera_matrix").mat()
        d = fs.getNode("dist_coeffs").mat().ravel()
        model = fs.getNode("model").string()
        if tuple(fs.getNode("resolution").mat().ravel()) != SIZE:
            raise ValueError(f"{side}: unexpected calibration resolution.")
        if model == "pinhole" and len(d) == 5:
            radial = [7*d[4], 5*d[1], 3*d[0], 1]
        elif model == "fisheye" and len(d) == 4:
            radial = [9*d[3], 7*d[2], 5*d[1], 3*d[0], 1]
        else:
            raise ValueError(f"{side}: unsupported distortion model.")
        # Stop at the first turning point: extrapolation beyond it folds back into the sensor.
        limit = min((r.real for r in np.roots(radial) if abs(r.imag) < 1e-8 and r.real > 0), default=np.inf)
    finally:
        fs.release()
    # Positive homogeneous depth on the measured calibration board.
    depth = inverse[2] @ [0., 160., 1.]
    if abs(depth) <= np.finfo(float).eps:
        raise ValueError(f"{side}: invalid projection depth.")
    return inverse / depth, k, d, model, limit


def sampling_map(camera, pose, ground):
    inverse, k, d, model, limit = camera
    dx, dy = ground[0] - pose[0], ground[1] - pose[1]
    angle = np.deg2rad(pose[2])
    c, s = np.cos(angle), np.sin(angle)
    right = s * dx - c * dy
    forward = c * dx + s * dy
    local = np.stack((right, forward), axis=-1).astype(np.float32)
    uv = cv2.perspectiveTransform(local, inverse)
    u, v = cv2.split(uv)
    nx = (u-k[0, 2])/k[0, 0]
    ny = (v-k[1, 2])/k[1, 1]
    # Bound rays by the lens specifications, not by the rectified display rectangle.
    valid = ((forward > 0) & (inverse[2, 0]*right + inverse[2, 1]*forward + inverse[2, 2] > 1e-6)
             & (np.abs(nx) <= np.tan(np.deg2rad(129.6/2)))
             & (np.abs(ny) <= np.tan(np.deg2rad(95.6/2))))
    nx = np.where(valid, nx, 0)
    ny = np.where(valid, ny, 0)
    rr = nx*nx + ny*ny
    if model == "pinhole":
        valid &= rr < limit
        k1, k2, p1, p2, k3 = d
        gain = 1 + rr*(k1 + rr*(k2 + rr*k3))
        xd = nx*gain + 2*p1*nx*ny + p2*(rr + 2*nx*nx)
        yd = ny*gain + p1*(rr + 2*ny*ny) + 2*p2*nx*ny
    else:
        theta = np.arctan(np.sqrt(rr))
        valid &= theta*theta < limit
        gain = np.divide(theta*np.polynomial.polynomial.polyval(theta*theta, [1, *d]),
                         np.sqrt(rr), out=np.ones_like(theta), where=rr > 0)
        xd, yd = nx*gain, ny*gain
    x = (k[0, 0]*xd + k[0, 2]).astype(np.float32)
    y = (k[1, 1]*yd + k[1, 2]).astype(np.float32)
    valid &= (x >= 0) & (x < SIZE[0]-1) & (y >= 0) & (y < SIZE[1]-1)
    x[~valid] = -1
    y[~valid] = -1
    return cv2.convertMaps(x, y, cv2.CV_16SC2), valid


def ground_view_map(side, size=(480, 360), project_matrix=None):
    """Build a local preview of the same ground area at either display size."""
    width, height = size
    scale = 480 / width
    ground = np.meshgrid((np.arange(width) - width / 2) * scale, 340 - np.arange(height) * scale)
    return sampling_map(read_camera(side, project_matrix), (0, 0, 90), ground)[0]


def build_blend_weights(valid_masks, power=1.0):
    distances = {}
    total = np.zeros(next(iter(valid_masks.values())).shape, dtype=np.float32)
    for side in SIDES:
        distance = cv2.distanceTransform(valid_masks[side].astype(np.uint8), cv2.DIST_L2, 3)
        distance = np.power(distance, power)
        distances[side] = distance
        total += distance
    return {
        side: np.divide(distance, total, out=np.zeros_like(distance), where=total > 0)
        for side, distance in distances.items()
    }


def build_overlap_samples(valid_masks):
    kernel = np.ones((3, 3), dtype=np.uint8)
    samples = {}
    for index, side in enumerate(SIDES):
        for other in SIDES[index + 1:]:
            overlap = np.logical_and(valid_masks[side], valid_masks[other]).astype(np.uint8)
            overlap = cv2.morphologyEx(overlap, cv2.MORPH_CLOSE, kernel)
            overlap = cv2.erode(overlap, kernel, iterations=1)
            pixels = np.flatnonzero(overlap)
            if pixels.size >= 256:
                samples[side, other] = pixels, np.sqrt(min(pixels.size, 50000) / 50000)
    return samples


def estimate_brightness_gains(layers, overlap_samples, previous):
    equations = []
    targets = []
    gray = {side: cv2.cvtColor(layers[side], cv2.COLOR_BGR2GRAY).ravel() for side in SIDES}
    for (side, other), (pixels, weight) in overlap_samples.items():
        mean_side = float(gray[side][pixels].mean())
        mean_other = float(gray[other][pixels].mean())
        if min(mean_side, mean_other) < 5:
            continue
        equation = np.zeros(len(SIDES), dtype=np.float64)
        equation[SIDES.index(side)] = weight
        equation[SIDES.index(other)] = -weight
        equations.append(equation)
        targets.append(np.log(mean_other / mean_side) * weight)
    if not equations:
        return previous
    equations.append(np.ones(len(SIDES), dtype=np.float64))
    targets.append(0.0)
    log_gains = np.linalg.lstsq(np.asarray(equations), np.asarray(targets), rcond=None)[0]
    target_gains = np.exp(log_gains - log_gains.mean())
    target_gains = np.clip(target_gains, 0.7, 1.4)
    return {
        side: 0.85 * previous[side] + 0.15 * float(target_gains[index])
        for index, side in enumerate(SIDES)
    }


def save_layout(path, poses, scale):
    layout = yaml.safe_load(path.read_text())
    layout["cameras"] = {side: dict(zip(FIELDS, map(float, poses[side]))) for side in SIDES}
    layout["birdview"]["mm_per_pixel"] = float(scale)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        temp = Path(tmp.name)
    try:
        temp.write_text(yaml.safe_dump(layout, sort_keys=False), encoding="ascii")
        os.chmod(temp, path.stat().st_mode)
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def main():
    from preview.preview import capture

    if not (os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")):
        sys.exit("Run from the Raspberry Pi desktop.")
    routes = load_routes()
    if not routes:
        sys.exit("Assign camera directions first.")
    layout = yaml.safe_load(LAYOUT.read_text())
    scale = layout["birdview"]["mm_per_pixel"]
    scale = 1.0 if scale is None else float(scale)
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Invalid mm_per_pixel.")
    poses = {}
    for side, initial in zip(SIDES, DEFAULTS):
        values = [layout["cameras"][side][field] for field in FIELDS]
        if all(v is None for v in values):
            values = initial
        poses[side] = np.asarray(values, dtype=float)
        if not np.isfinite(poses[side]).all():
            raise ValueError(f"{side}: incomplete layout.")
    grid_x, grid_y = np.meshgrid(np.arange(WIDTH)-WIDTH/2, HEIGHT/2-np.arange(HEIGHT))
    ground = grid_x*scale, grid_y*scale
    cameras = {s: read_camera(s) for s in SIDES}
    devices = resolve_devices(routes, discover())
    latest, stop, threads = {}, Event(), []
    maps, layers, versions = {}, {}, {}
    blend_weights = None
    blend_power = 2.0
    overlap_samples = None
    brightness_gains = {side: 1.0 for side in SIDES}
    selected, drag = "left", None
    message = ""

    def mouse(event, x, y, flags, param):
        nonlocal drag
        if event == cv2.EVENT_LBUTTONDOWN and y < HEIGHT:
            drag = (x, y, poses[selected][:2].copy())
        elif event == cv2.EVENT_MOUSEMOVE and drag is not None:
            poses[selected][:2] = drag[2] + np.array([x-drag[0], drag[1]-y])*scale
        elif event == cv2.EVENT_LBUTTONUP:
            drag = None

    canvas = np.zeros((HEIGHT+74, WIDTH, 3), np.uint8)
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(WINDOW, mouse)
        for device in devices.values():
            t = Thread(target=capture, args=(device, "UYVY", latest, stop), daemon=True)
            t.start()
            threads.append(t)
        while True:
            frames = {s: latest.get(devices[s], (None, 0, 0)) for s in SIDES}
            ready = all(f is not None and monotonic()-stamp < 1 for f, stamp, _ in frames.values())
            changed = False
            layout_changed = False
            for side in SIDES:
                pose = tuple(poses[side])
                if side not in maps or maps[side][0] != pose:
                    mapping, valid = sampling_map(cameras[side], pose, ground)
                    maps[side] = pose, mapping, valid
                    layout_changed = True
                if ready:
                    f, stamp, _ = frames[side]
                    if f.shape[:2] != SIZE[::-1]:
                        raise ValueError(f"{side}: expected a 1280 x 960 frame.")
                    if versions.get(side) != (pose, stamp):
                        layers[side] = cv2.remap(f, *maps[side][1], cv2.INTER_LINEAR)
                        versions[side] = pose, stamp
                        changed = True
            update_blend = layout_changed or blend_weights is None
            if update_blend:
                blend_weights = build_blend_weights({side: maps[side][2] for side in SIDES}, blend_power)
            if layout_changed:
                overlap_samples = build_overlap_samples({side: maps[side][2] for side in SIDES})
            if changed:
                brightness_gains = estimate_brightness_gains(layers, overlap_samples, brightness_gains)
            if not ready:
                canvas[:HEIGHT].fill(0)
                versions.clear()
            elif changed or update_blend:
                blended = np.zeros((HEIGHT, WIDTH, 3), dtype=np.float32)
                for side in SIDES:
                    weight = blend_weights[side] * brightness_gains[side]
                    blended += layers[side].astype(np.float32) * weight[:, :, None]
                canvas[:HEIGHT] = np.clip(blended, 0, 255).astype(np.uint8)
            canvas[HEIGHT:].fill(26)
            x, y, heading = poses[selected]
            mode = "Live" if ready else "Waiting for four live frames"
            lines = (f"{mode} | blend x{blend_power:g} | {selected}: X {x:.1f} mm  Y {y:.1f} mm  heading {heading:.1f} deg   {message}",
                     "1 front  2 back  3 left  4 right | Drag/arrows: move  [ / ]: rotate  B: blend",
                     f"-: wider   +: closer   {WIDTH*scale/1000:.2f} x {HEIGHT*scale/1000:.2f} m   S: save   Q: quit")
            for i, line in enumerate(lines):
                cv2.putText(canvas, line, (8, HEIGHT+20+i*24), cv2.FONT_HERSHEY_SIMPLEX, .52, (245,245,245), 1, cv2.LINE_AA)
            cv2.imshow(WINDOW, canvas)
            key = cv2.waitKeyEx(20)
            arrows = {65361:(-1,0), 65362:(0,1), 65363:(1,0), 65364:(0,-1),
                      0x1000012:(-1,0), 0x1000013:(0,1), 0x1000014:(1,0), 0x1000015:(0,-1)}
            if key in (27, ord("q"), ord("Q")) or cv2.getWindowProperty(WINDOW, cv2.WND_PROP_VISIBLE) < 1:
                break
            if key in range(ord("1"), ord("5")):
                selected, drag = SIDES[key-ord("1")], None
            elif key in (ord("["), ord("]")):
                poses[selected][2] += .5 if key == ord("]") else -.5
                message = ""
            elif key in (ord("s"), ord("S")) and ready:
                save_layout(LAYOUT, poses, scale)
                message = "Saved"
            elif key in arrows:
                poses[selected][:2] += np.array(arrows[key])*scale
                message = ""
            elif key in (ord("-"), ord("+"), ord("=")):
                scale = float(np.clip(scale * (1.25 if key == ord("-") else 0.8), 0.1, 20))
                ground = grid_x*scale, grid_y*scale
                maps.clear()
                versions.clear()
                blend_weights = None
                drag, message = None, ""
            elif key in (ord("b"), ord("B")) and maps:
                blend_power = 1.0 if blend_power == 2.0 else 2.0
                blend_weights = None
                message = "Narrower blend" if blend_power == 2.0 else "Wider blend"
    finally:
        stop.set()
        for thread in threads:
            thread.join(timeout=1)
        cv2.destroyAllWindows()


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, np.linalg.LinAlgError, subprocess.CalledProcessError, cv2.error, yaml.YAMLError) as exc:
        sys.exit(str(exc))
