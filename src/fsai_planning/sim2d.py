"""Live 2D simulation of the real planner + controller (flat top-down view).

Same code path the ROS nodes wrap: planner.Planner decides the path, and the
kinematic bicycle Car + Pure Pursuit + PID + delay compensator drive it.
What you see:
  * lap 1  -> centreline through the visible cones (cones map up as they are seen)
  * lap 2+ -> optimised racing line, then brake to a stop past the finish
  * the car's camera field of view and which cones are inside it right now
  * steering angle and throttle/brake command live
  * runs at real-time speed (drawn with Pillow, not matplotlib)

Usage (inside the ROS container, or on any machine with numpy/scipy/Pillow):
  python3 sim2d.py                                   # trackdrive, 2 laps, small_track
  python3 sim2d.py /tracks/small_track.csv --laps 3
  python3 sim2d.py --mission autocross --track /tracks/comp_2021.csv
  python3 sim2d.py --range 30 --fov 120              # camera reach (m) and total angle (deg)
  python3 sim2d.py --no-window                       # just run and print the result
  python3 sim2d.py --no-window --video out.mp4       # record an MP4 (needs ffmpeg, or gives .rgba)
"""
import argparse
import math
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.spatial import cKDTree

from centerline import load_track
from control import (MAX_ACCEL, MAX_BRAKE, MAX_STEER, DelayCompensator, SpeedPID,
                     lookahead, pure_pursuit)
from follow import Car
from geometry import rotation, unit
from planner import REAR_AXLE, Planner

DT = 0.02           # s per physics step (same as stress_test.py)
CAMERA_EVERY = 5    # planner runs at 10 Hz
FRAME_EVERY = 2     # video: one frame every 0.04 s -> 25 fps
WINDOW_EVERY = 3    # window: one frame every 0.06 s -> ~16.7 fps (keeps up with real time)
FPS = 25
DEFAULT_RANGE = 30.0   # m the camera sees (stress_test.py uses the stricter 15 m)
DEFAULT_FOV = 120.0    # degrees total (stress_test.py uses the stricter 110 deg)

W, H = 1280, 760
BG = (13, 17, 23)
GRID = (33, 38, 45)
AXIS = (48, 54, 61)
MUTED = (139, 148, 158)
TEXT = (240, 246, 252)
GREEN = (34, 197, 94)
MAGENTA = (217, 70, 239)
RED = (239, 68, 68)
YELLOW = (250, 204, 21)
SKY = (56, 189, 248)
COLOURS = {"blue": (59, 130, 246), "yellow": (250, 204, 21), "orange": (249, 115, 22)}

PX0, PY0, PX1, PY1 = 64, 70, 866, 708   # plot rectangle (pixels)
TX = 902                                # telemetry panel left edge
TX1 = 1240                              # telemetry panel right edge

# fonts (DejaVu ships with matplotlib/Pillow on most Linux boxes)
def _font(names, size):
    for d in ("/usr/share/fonts/truetype/dejavu/", "/usr/share/fonts/dejavu/",
              "/usr/share/fonts/TTF/"):
        for name in names:
            try:
                return ImageFont.truetype(d + name, size)
            except OSError:
                pass
    return ImageFont.load_default()


F_TITLE = _font(("DejaVuSans-Bold.ttf",), 21)
F_H = _font(("DejaVuSans-Bold.ttf",), 16)
F_LABEL = _font(("DejaVuSans.ttf",), 13)
F_BIG = _font(("DejaVuSans-Bold.ttf",), 30)
F_MID = _font(("DejaVuSans-Bold.ttf",), 19)
F_MODE = _font(("DejaVuSans-Bold.ttf",), 17)
F_STATUS = _font(("DejaVuSans.ttf",), 15)
F_AXIS = _font(("DejaVuSans.ttf",), 12)
F_LEG = _font(("DejaVuSans.ttf",), 13)


# ---------------------------------------------------------------- simulation

def visible_from(points, position, heading, view_range, half_angle):
    """Which cones the camera can see from here (distance + angle limit)."""
    if len(points) == 0:
        return np.zeros(0, dtype=bool)
    offsets = points - position
    distances = np.linalg.norm(offsets, axis=1)
    angles = np.arctan2(offsets[:, 1], offsets[:, 0]) - heading
    angles = np.mod(angles + math.pi, 2 * math.pi) - math.pi
    return (distances < view_range) & (np.abs(angles) < half_angle)


def camera(cones, position, heading, view_range, half_angle):
    """Perfect camera: every real cone in range and inside the field of view."""
    found = []
    for colour, points in cones.items():
        for point in points[visible_from(points, position, heading, view_range, half_angle)]:
            local = (point - position) @ rotation(heading)
            found.append((local, colour))
    return found


def drive_commands(path, speeds, car, pid, delay):
    """Returns (steer, accel, target speed) — what the controller asks for."""
    if path is None:
        return 0.0, -3.0, 0.0
    position, heading = delay.predict(REAR_AXLE, 0.0, car.speed)
    steer = pure_pursuit(position, heading, path, lookahead(car.speed))
    nearest = np.linalg.norm(path - REAR_AXLE, axis=1).argmin()
    target = float(speeds[nearest])
    accel = pid(target, car.speed, DT) if target >= 0.1 else -3.0
    return steer, accel, target


def advance(path, forward, turn):
    """Move a car-relative path to account for the car having moved."""
    return (path - REAR_AXLE - [forward, 0.0]) @ rotation(turn) + REAR_AXLE


# ---------------------------------------------------------------- rendering

class Canvas:
    """Everything that does not change between frames is drawn once here."""

    def __init__(self, cones, range_m, fov_deg):
        self.cones = cones
        self.range_m = range_m
        self.half_angle = math.radians(fov_deg) / 2.0
        self.fov_deg = fov_deg
        allc = np.vstack([v for v in cones.values() if len(v)])
        pad = 1.6
        xmin, ymin = allc.min(0) - pad
        xmax, ymax = allc.max(0) + pad
        self.scale = min((PX1 - PX0) / (xmax - xmin), (PY1 - PY0) / (ymax - ymin))
        self.cx, self.cy = (xmin + xmax) / 2, (ymin + ymax) / 2
        self.wx_min = self.cx - ((PX0 + PX1) / 2 - PX0) / self.scale
        self.wx_max = self.cx + (PX1 - (PX0 + PX1) / 2) / self.scale
        self.wy_min = self.cy - ((PY0 + PY1) / 2 - PY0) / self.scale
        self.wy_max = self.cy + (PY1 - (PY0 + PY1) / 2) / self.scale
        self.base = self._make_base()

    def to_px(self, pts):
        pts = np.atleast_2d(pts)
        x = (PX0 + PX1) / 2 + (pts[:, 0] - self.cx) * self.scale
        y = (PY0 + PY1) / 2 - (pts[:, 1] - self.cy) * self.scale
        return np.column_stack([x, y])

    def _make_base(self):
        img = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(img)
        d.text((34, 20), "FSAI 2D Simulator  —  real planner + controller", font=F_TITLE, fill=TEXT)
        d.line([(34, 56), (W - 34, 56)], fill=GRID, width=1)
        d.rectangle([PX0 - 1, PY0 - 1, PX1 + 1, PY1 + 1], outline=AXIS, width=1)
        gx = np.arange(math.ceil(self.wx_min / 5) * 5, self.wx_max, 5)
        gy = np.arange(math.ceil(self.wy_min / 5) * 5, self.wy_max, 5)
        for x in gx:
            px = self.to_px([[x, 0]])[0, 0]
            d.line([(px, PY0), (px, PY1)], fill=GRID, width=1)
            if px - PX0 > 14 and PX1 - px > 14:
                d.text((px, PY1 + 4), f"{x:.0f}", font=F_AXIS, fill=MUTED, anchor="mt")
        for y in gy:
            py = self.to_px([[0, y]])[0, 1]
            d.line([(PX0, py), (PX1, py)], fill=GRID, width=1)
            if py - PY0 > 10 and PY1 - py > 10:
                d.text((PX0 - 6, py), f"{y:.0f}", font=F_AXIS, fill=MUTED, anchor="rm")
        d.text(((PX0 + PX1) / 2, PY1 + 24), "x (m)", font=F_AXIS, fill=MUTED, anchor="mm")
        d.text((18, (PY0 + PY1) / 2), "y (m)", font=F_AXIS, fill=MUTED, anchor="mm")

        # all real cones, dim outline (so the track shape is visible from the start)
        for colour, pts in self.cones.items():
            col = COLOURS[colour]
            dim = tuple(int(c * 0.40 + b * 0.60) for c, b in zip(col, BG))
            for px, py in self.to_px(pts):
                d.rectangle([px - 4, py - 4, px + 4, py + 4], outline=dim, width=1)

        # telemetry static labels
        d.text((TX, 70), "TELEMETRY", font=F_H, fill=TEXT)
        d.text((TX, 108), "LAP", font=F_LABEL, fill=MUTED)
        d.text((TX1, 108), "MODE", font=F_LABEL, fill=MUTED, anchor="ra")
        d.text((TX, 200), "SPEED", font=F_LABEL, fill=MUTED)
        d.text((TX1, 200), "TARGET", font=F_LABEL, fill=MUTED, anchor="ra")
        d.text((TX, 262), "TIME", font=F_LABEL, fill=MUTED)
        d.text((TX1, 262), "CONES IN FOV", font=F_LABEL, fill=MUTED, anchor="ra")
        d.text((TX, 320), "STEERING", font=F_LABEL, fill=MUTED)
        d.text((TX, 420), "THROTTLE / BRAKE", font=F_LABEL, fill=MUTED)
        d.text((TX + 2, 528), f"camera: {self.fov_deg:.0f}° total · {self.range_m:.0f} m range",
               font=F_STATUS, fill=SKY)
        d.text((TX + 2, 552), "wheelbase 1.58 m · delay 0.20 s", font=F_LABEL, fill=MUTED)
        d.text((TX + 2, 574), "car follows real planner + Pure Pursuit/PID", font=F_LABEL, fill=MUTED)
        return img

    def _draw_legend(self, d):
        items = [("camera FOV", SKY), ("cone in view", (120, 170, 255)),
                 ("mapped cone", None), ("planned path", GREEN),
                 ("racing line", MAGENTA), ("driven", RED)]
        lx0, ly0 = PX1 - 150, PY0 + 8
        lx1, ly1 = PX1 - 8, ly0 + 22 * len(items) + 8
        d.rounded_rectangle([lx0, ly0, lx1, ly1], radius=5, fill=(18, 22, 29), outline=AXIS)
        for i, (name, col) in enumerate(items):
            yy = ly0 + 15 + i * 22
            if name == "mapped cone":
                d.ellipse([lx0 + 18, yy - 4, lx0 + 28, yy + 4], outline=(255, 255, 255), width=1)
                d.rectangle([lx0 + 20, yy - 2, lx0 + 26, yy + 2], fill=COLOURS["blue"])
            elif name == "cone in view":
                d.rectangle([lx0 + 18, yy - 4, lx0 + 28, yy + 4], fill=col, outline=(255, 255, 255))
            else:
                d.line([(lx0 + 10, yy), (lx0 + 34, yy)], fill=col, width=3)
            d.text((lx0 + 44, yy), name, font=F_LEG, fill=(201, 209, 217), anchor="lm")

    # ---------------------------------------------------------------- frame
    def render(self, s):
        img = self.base.copy()
        d = ImageDraw.Draw(img, "RGBA")
        centre, heading, speed = s["centre"], s["heading"], s["speed"]

        # --- camera field of view (clipped to the plot rectangle) ---
        angles = np.linspace(-self.half_angle, self.half_angle, 48)
        pts = centre + self.range_m * np.column_stack(
            [np.cos(heading + angles), np.sin(heading + angles)])
        fan = self.to_px(np.vstack([centre, pts]))
        layer = Image.new("RGBA", (PX1 - PX0, PY1 - PY0), (0, 0, 0, 0))
        ld = ImageDraw.Draw(layer)
        ld.polygon([(x - PX0, y - PY0) for x, y in fan], fill=(56, 189, 248, 22),
                   outline=(56, 189, 248, 110))
        img.paste(layer, (PX0, PY0), layer)
        d = ImageDraw.Draw(img, "RGBA")

        # --- cones the camera sees right now vs the rest ---
        for colour, shade in COLOURS.items():
            pts_w = self.cones[colour]
            if not len(pts_w):
                continue
            vis = visible_from(pts_w, centre, heading, self.range_m, self.half_angle)
            for px, py in self.to_px(pts_w[~vis]):
                d.rectangle([px - 4, py - 4, px + 4, py + 4], outline=shade + (70,), width=1)
            for px, py in self.to_px(pts_w[vis]):
                d.rectangle([px - 5, py - 5, px + 5, py + 5], fill=shade, outline=(255, 255, 255, 230))

        # --- mapped cones (confirmed, remembered by the planner) ---
        seen = s["seen"]
        for colour, shade in COLOURS.items():
            for px, py in self.to_px(seen[colour]):
                d.ellipse([px - 8, py - 8, px + 8, py + 8], outline=(255, 255, 255, 220), width=1)

        # --- racing line, driven trail, planned path ---
        if s["race"] is not None:
            r = np.vstack([s["race"], s["race"][:1]])
            d.line([tuple(p) for p in self.to_px(r)], fill=MAGENTA + (235,), width=2, joint="curve")
        dp = self.to_px(np.array(s["driven"]))
        if len(dp) > 1:
            d.line([tuple(p) for p in dp], fill=RED + (210,), width=2, joint="curve")
        if s["path"] is not None and len(s["path"]) > 1:
            d.line([tuple(p) for p in self.to_px(s["path"])], fill=GREEN + (255,), width=3,
                   joint="curve")

        # --- car: body, steered front wheels, nose ---
        def car_pt(fwd, left):
            return centre + rotation(heading) @ np.array([fwd, left])

        body = np.array([car_pt(0.85, 0.42), car_pt(0.85, -0.42),
                         car_pt(-0.85, -0.42), car_pt(-0.85, 0.42)])
        d.polygon([tuple(p) for p in self.to_px(body)], fill=(248, 250, 252))
        for side in (-0.36, 0.36):
            wc = car_pt(0.55, side)
            rolling = heading + s["steer"]
            across = 0.14 * np.array([-math.sin(rolling), math.cos(rolling)])
            w = self.to_px(np.array([wc - across, wc + across]))
            d.line([tuple(w[0]), tuple(w[1])], fill=(13, 17, 23), width=4)
        nose = self.to_px(np.array([centre, car_pt(1.40, 0.0)]))
        d.line([tuple(nose[0]), tuple(nose[1])], fill=RED, width=3)
        cpx = self.to_px(centre)[0]
        d.ellipse([cpx[0] - 3, cpx[1] - 3, cpx[0] + 3, cpx[1] + 3], fill=RED)

        # --- telemetry values ---
        finished, racing = s["finished"], s["race"] is not None
        if finished:
            lap_txt = f"{s['laps']} / {s['laps']}"
        else:
            lap_txt = f"{min(s['lap'] + 1, s['laps'])} / {s['laps']}"
        d.text((TX, 126), lap_txt, font=F_BIG, fill=TEXT)
        mode_txt = "RACING LINE" if racing else "CENTRELINE"
        d.text((TX1, 126), mode_txt, font=F_MODE, fill=MAGENTA if racing else GREEN, anchor="ra")
        if finished:
            status, scol = "FINISHED — braking to a stop", YELLOW
        elif racing:
            status, scol = "Lap 2+: following racing line", (201, 209, 217)
        else:
            status, scol = "Lap 1: centreline via visible cones", (201, 209, 217)
        d.text((TX, 170), status, font=F_STATUS, fill=scol)

        d.text((TX, 218), f"{speed:4.1f} m/s", font=F_BIG, fill=TEXT)
        d.text((TX1, 222), f"{s['target']:4.1f} m/s", font=F_MID, fill=(201, 209, 217), anchor="ra")
        d.text((TX, 282), f"{s['time']:5.1f} s", font=F_MID, fill=(201, 209, 217))
        n_in = int(s["in_view"])
        n_map = sum(len(v) for v in seen.values())
        d.text((TX1, 282), f"{n_in:2d}   mapped {n_map:2d}", font=F_MID, fill=(201, 209, 217),
               anchor="ra")

        # steering bar
        steer_deg = math.degrees(s["steer"])
        d.text((TX, 338), f"{steer_deg:+5.1f}°", font=F_MID, fill=TEXT)
        bx0, bx1, by0, by1 = TX, TX1, 366, 384
        d.rounded_rectangle([bx0, by0, bx1, by1], radius=4, fill=(33, 38, 45), outline=AXIS)
        mid = (bx0 + bx1) / 2
        half = (bx1 - bx0) / 2
        frac = max(-1.0, min(1.0, s["steer"] / MAX_STEER))
        if abs(frac) > 0.01:
            x0 = mid - half * max(frac, 0.0)       # positive = left
            x1 = mid - half * min(frac, 0.0)
            d.rounded_rectangle([x0, by0, max(x1, x0 + 4), by1], radius=4, fill=SKY)
        d.line([(mid, by0), (mid, by1)], fill=MUTED, width=1)
        d.text((bx0, by1 + 4), "◀ left", font=F_LEG, fill=(110, 118, 129))
        d.text((bx1, by1 + 4), "right ▶", font=F_LEG, fill=(110, 118, 129), anchor="ra")

        # throttle / brake bar
        accel = s["accel"]
        if accel > 0.05:
            atxt, acol = f"THROTTLE +{accel:4.1f} m/s²", GREEN
        elif accel < -0.05:
            atxt, acol = f"BRAKE    {accel:5.1f} m/s²", RED
        else:
            atxt, acol = "COAST      0.0 m/s²", (201, 209, 217)
        d.text((TX, 438), atxt, font=F_MID, fill=acol)
        by0, by1 = 464, 482
        d.rounded_rectangle([bx0, by0, bx1, by1], radius=4, fill=(33, 38, 45), outline=AXIS)
        limit = MAX_ACCEL if accel >= 0 else MAX_BRAKE
        frac = max(-1.0, min(1.0, accel / limit))
        if abs(frac) > 0.01:
            x0 = mid + half * min(frac, 0.0)
            x1 = mid + half * max(frac, 0.0)
            d.rounded_rectangle([x0, by0, max(x1, x0 + 4), by1], radius=4,
                                fill=GREEN if accel > 0 else RED)
        d.line([(mid, by0), (mid, by1)], fill=MUTED, width=1)
        d.text((bx0, by1 + 5), "brake ◀   (full = -10 m/s²)", font=F_LEG, fill=(110, 118, 129))
        d.text((bx1, by1 + 5), "throttle ▶  (+3 m/s²)", font=F_LEG, fill=(110, 118, 129), anchor="ra")
        self._draw_legend(d)
        return img


# ---------------------------------------------------------------- main

def main():
    parser = argparse.ArgumentParser(description="Live 2D sim of the planner + controller")
    parser.add_argument("track", nargs="?", default=None)
    parser.add_argument("--mission", default="trackdrive")
    parser.add_argument("--laps", type=int, default=2)
    parser.add_argument("--range", type=float, default=DEFAULT_RANGE,
                        help="how far the camera sees, metres (default 30; stress_test uses 15)")
    parser.add_argument("--fov", type=float, default=DEFAULT_FOV,
                        help="camera total field of view, degrees (default 120; stress_test 110)")
    parser.add_argument("--no-window", action="store_true", help="do not open the window")
    parser.add_argument("--video", default=None, metavar="MP4",
                        help="also record every frame to an MP4 file")
    args = parser.parse_args()

    track = args.track
    if track is None:
        for candidate in ("/tracks/small_track.csv", "../tracks/small_track.csv"):
            if Path(candidate).exists():
                track = candidate
                break
        else:
            raise SystemExit("no track given and small_track.csv not found")

    cones, start, heading = load_track(track)
    tree = cKDTree(np.vstack(list(cones.values())))
    all_cones = np.vstack(list(cones.values()))
    half_angle = math.radians(args.fov) / 2.0
    planner = Planner(args.mission, args.laps)
    pid, delay = SpeedPID(), DelayCompensator(DT)
    car = Car(start + rotation(heading) @ REAR_AXLE, heading, DT)
    path, speeds, target = None, None, 0.0
    steer_cmd, accel_cmd = 0.0, 0.0
    driven = []
    shown_messages = 0
    closest = np.inf
    sim_time = 0.0
    finished = False

    want_window = not args.no_window
    need_render = want_window or args.video is not None
    canvas = Canvas(cones, args.range, args.fov) if need_render else None

    root = label = photo = None
    if want_window:
        import tkinter as tk
        from PIL import ImageTk
        root = tk.Tk()
        root.title("FSAI 2D Simulator — lap 1 centreline · lap 2 racing line")
        root.configure(bg="#0d1117")
        root.resizable(False, False)
        photo = ImageTk.PhotoImage(Image.new("RGB", (W, H), BG))
        label = tk.Label(root, image=photo, bd=0, highlightthickness=0, bg="#0d1117")
        label.pack()
        root.geometry(f"{W}x{H}+40+40")
        try:
            root.attributes("-topmost", True)
            root.lift()
            root.focus_force()
        except Exception:
            pass
        root.update()

    video = None
    if args.video is not None:
        if shutil.which("ffmpeg"):
            video = subprocess.Popen(
                ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-vcodec", "rawvideo",
                 "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an",
                 "-vcodec", "libx264", "-pix_fmt", "yuv420p", "-preset", "medium",
                 "-crf", "20", "-movflags", "+faststart", args.video],
                stdin=subprocess.PIPE)
        else:
            # No ffmpeg inside the ROS container: save raw frames, convert on the host.
            class RawSink:
                def __init__(self, p):
                    self.stdin = open(p, "wb")

                def wait(self):
                    return 0

            video = RawSink(args.video + ".rgb")
            print(f"ffmpeg not found: writing raw frames to {args.video}.rgb", flush=True)

    def show(img):
        nonlocal photo
        if root is not None:
            photo.paste(img)
            try:
                root.update_idletasks()
                root.update()
            except Exception:          # window was closed by the user
                return False
        if video is not None:
            video.stdin.write(img.tobytes())
        return True

    wall_start = time.monotonic()
    last_frame_time = 0.0
    last_img = None

    for step in range(int(600 / DT)):
        centre = car.position - rotation(car.heading) @ REAR_AXLE
        if step % CAMERA_EVERY == 0:
            seen_now = camera(cones, centre, car.heading, args.range, half_angle)
            planner.see(centre, car.heading, seen_now)
            path, speeds = planner.plan(centre, car.heading)

        steer_cmd, accel_cmd, target = drive_commands(path, speeds, car, pid, delay)
        before, moved = car.heading, car.speed * DT
        car.step(steer_cmd, accel_cmd)
        delay.sent(steer_cmd)
        if path is not None:
            path = advance(path, moved, car.heading - before)
        sim_time += DT

        centre = car.position - rotation(car.heading) @ REAR_AXLE
        driven.append(centre.copy())
        closest = min(closest, tree.query(car.position)[0])

        while shown_messages < len(planner.messages):
            print(f"[{sim_time:6.1f} s] {planner.messages[shown_messages]}", flush=True)
            shown_messages += 1

        finished = planner.finished_at is not None
        stopped = finished and car.speed < 0.05
        left = tree.query(car.position)[0] > 8

        frame_every = FRAME_EVERY if video is not None else WINDOW_EVERY
        frame_due = step % frame_every == 0 or stopped or left
        if need_render and frame_due:
            world_path = centre + path @ rotation(car.heading).T if path is not None else None
            last_img = canvas.render({
                "centre": centre, "heading": car.heading, "speed": car.speed,
                "steer": car.steer, "accel": accel_cmd, "target": target,
                "time": sim_time, "lap": planner.laps, "laps": args.laps,
                "finished": finished, "path": world_path,
                "race": planner.race.copy() if planner.race is not None else None,
                "driven": list(driven), "seen": planner.map.confirmed(),
                "in_view": int(visible_from(all_cones, centre, car.heading, args.range,
                                            half_angle).sum()),
            })
            if not show(last_img):
                print("window closed", flush=True)
                break
            # keep the animation at real-time speed (sim seconds == wall seconds)
            wait = wall_start + sim_time - time.monotonic()
            if want_window and wait > 0.001:
                time.sleep(min(wait, 0.2))

        if stopped or left:
            if left:
                print("left the track")
            break

    print(f"{'STOPPED' if finished and car.speed < 0.05 else 'DID NOT FINISH'}: "
          f"{planner.laps} laps in {sim_time:.1f} s, closest cone {closest:.2f} m, "
          f"racing line {'built' if planner.race is not None else 'not built'}", flush=True)

    if video is not None:
        for _ in range(FPS * 2):
            video.stdin.write(last_img.tobytes())
        video.stdin.close()
        if video.wait() != 0:
            print("ffmpeg failed while writing the video")
        print(f"saved {args.video}")

    if root is not None:
        print("Simulation finished — close the window to exit.", flush=True)
        try:
            root.mainloop()
        except Exception:
            pass


if __name__ == "__main__":
    main()
