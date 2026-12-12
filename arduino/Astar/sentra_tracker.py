# EEE309 SENTRA - closed-loop navigation with the overhead phone camera + ArUco marker
# The camera finds the robot (marker ID 0) -> builds the obstacle map -> A* route ->
# drives leg by leg, re-measuring the real position after every move and correcting.
# Needs: sentra_planner.py + astar_planner.py in the same folder, laptop + phone + robot on SENTRA Wi-Fi.
# Run:   py sentra_tracker.py                 (click the GOAL on the map)
#        py sentra_tracker.py --sim           (simulated robot + camera, no hardware)
import argparse, csv, math, time, urllib.request
import cv2
import numpy as np
import sentra_planner as sp          # map, A*, smoothing, robot HTTP helpers
import sentra_server as app          # web API for the phone app (port 5000)
from astar_planner import plan

# ---------------- settings ----------------
CAMERA          = "auto"   # "auto" = find the phone on SENTRA by itself, or e.g. "http://192.168.4.10:8080/shot.jpg"
MARKER_ID       = 0
MARKER_SIZE_M   = 0.080     # black square side (measure: 80 mm)
MARKER_OFFSET_M = 0.0       # marker centre is this far IN FRONT of the wheel axle (0 = on the corner marks)
ROBOT_MASK_M    = 0.15      # area around the robot ignored when building the obstacle map
REACHED_M       = 0.06      # waypoint counts as reached within 6 cm
TURN_TOL_DEG    = 8         # only correct heading if it is off by more than this
MAX_LEG_M       = 0.25      # drive at most 25 cm before checking position again (shorter = straighter path)
MAX_TRIES       = 8         # correction attempts per waypoint
LOST_FRAMES     = 6         # camera frames without the marker before the run is stopped (safety)
LOG_FILE        = "sentra_run_log.csv"
TURN_SIGN       = -1        # from --calibrate (-1 = turns come out reversed)
TURN_GAIN_POS   = 1.57      # from --calibrate: gain for '+' turn commands (one wheel)
TURN_GAIN_NEG   = 0.97      # from --calibrate: gain for '-' turn commands (other wheel)
HEADING_OFFSET  = 0         # from --calibrate: 180 if the robot drives towards the marker's BACK

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
DETECTOR = cv2.aruco.ArucoDetector(DICT)
wrap = lambda a: (a + 180) % 360 - 180

# ---------------- camera + marker ----------------
def find_camera():
    """Find IP Webcam on SENTRA: quick port check on each address, then confirm with a photo."""
    import socket
    print("Looking for the phone camera on SENTRA...")
    for last in range(2, 51):
        ip = f"192.168.4.{last}"
        try:
            socket.create_connection((ip, 8080), timeout=0.4).close()
        except OSError:
            continue
        url = f"http://{ip}:8080/shot.jpg"
        try:
            urllib.request.urlopen(url, timeout=6).read(1)
            print("Camera found at", url)
            return url
        except Exception as e:
            print(f"  {ip}:8080 is open but shot.jpg failed ({e})")
    raise SystemExit("Camera not found. Check: IP Webcam 'Start server' is running, phone screen on, "
                     "phone on SENTRA. Or set CAMERA to the address shown in the app.")

def grab():
    global CAMERA
    if CAMERA == "auto":
        CAMERA = find_camera()
    data = urllib.request.urlopen(CAMERA, timeout=5).read()
    return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

def detect(img):
    """Return robot pose in pixels: (x, y, heading_deg, marker_side_px, corners) or None.
    Heading: 0 = right, 90 = up in the image (same as the planner). Marker top edge = robot front."""
    corners, ids, _ = DETECTOR.detectMarkers(img)
    if ids is None or MARKER_ID not in ids.ravel():
        return None
    c = corners[list(ids.ravel()).index(MARKER_ID)][0]          # TL, TR, BR, BL of the marker
    centre = c.mean(axis=0)
    front = (c[0] + c[1]) / 2 - centre
    heading = wrap(math.degrees(math.atan2(-front[1], front[0])) + HEADING_OFFSET)
    side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
    return centre[0], centre[1], heading, side, c

# ---------------- main ----------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--goal", help="x,y in pixels (skip clicking)")
    ap.add_argument("--sim", action="store_true", help="simulated camera + robot")
    ap.add_argument("--calibrate", action="store_true", help="test driving + turns and print HEADING_OFFSET, TURN_SIGN, TURN_GAIN_POS/NEG")
    ap.add_argument("--no-app", action="store_true", help="do not start the web API for the phone app")
    a = ap.parse_args()
    global grab
    if a.sim:
        sim = Sim(); grab = sim.grab; sp.get = sim.get; sp.send_cmd = sim.send_cmd

    if a.calibrate:
        if a.sim:
            sim = Sim(); globals()['grab'] = sim.grab; sp.get = sim.get; sp.send_cmd = sim.send_cmd
        calibrate(); return

    if not a.no_app:
        app.start()

    # 1. find the robot and the scale
    img = grab()
    det = detect(img)
    if det is None:
        raise SystemExit("Marker not found - is the robot in view, the marker flat and well lit?")
    px_per_m = det[3] / MARKER_SIZE_M
    sp.ARENA_WIDTH_M = img.shape[1] / px_per_m
    print(f"Marker found. Scale {px_per_m:.0f} px/m -> camera sees {sp.ARENA_WIDTH_M:.2f} m wide")

    def pose_from(det):
        x, y, h = det[0], det[1], det[2]
        x -= MARKER_OFFSET_M * px_per_m * math.cos(math.radians(h))      # marker -> axle centre
        y += MARKER_OFFSET_M * px_per_m * math.sin(math.radians(h))
        return x, y, h

    # 2. obstacle map without the robot itself
    masked = img.copy()
    floor = 255 if sp.DARK_OBSTACLES else 0
    cv2.circle(masked, (int(det[0]), int(det[1])), int(ROBOT_MASK_M * px_per_m), (floor,) * 3, -1)
    grid, safe, cell_px = sp.image_to_grid(masked)
    to_cell = lambda x, y: (min(int(y) // cell_px, grid.shape[0] - 1), min(int(x) // cell_px, grid.shape[1] - 1))
    cell_c = lambda rc: (rc[1] * cell_px + cell_px / 2, rc[0] * cell_px + cell_px / 2)

    view = np.full(grid.shape, 255, np.uint8); view[safe == 1] = 170; view[grid == 1] = 0
    view = cv2.cvtColor(cv2.resize(view, (grid.shape[1] * cell_px, grid.shape[0] * cell_px),
                                   interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    view = cv2.resize(view, (img.shape[1], img.shape[0]), interpolation=cv2.INTER_NEAREST)

    # map for the app (metres, origin top-left, y down)
    m = lambda p: [round(float(p[0]) / px_per_m, 3), round(float(p[1]) / px_per_m, 3)]
    app.set_map({"width_m": round(img.shape[1] / px_per_m, 3), "height_m": round(img.shape[0] / px_per_m, 3),
                 "cell_m": round(cell_px / px_per_m, 4), "rows": int(grid.shape[0]), "cols": int(grid.shape[1]),
                 "grid": ["".join("1" if v else "0" for v in row) for row in grid],
                 "safe": ["".join("1" if v else "0" for v in row) for row in safe]},
                cv2.imencode(".png", view)[1].tobytes())

    state = {"pose": pose_from(det), "cam": img, "det": det, "seen": True}
    trail, wp_i = [], 0
    def pub_robot(goal_px=None):
        x, y, h = map(float, state["pose"])
        d = None if goal_px is None else round(math.dist((x, y), goal_px) / px_per_m, 3)
        app.update(robot={"x": round(x / px_per_m, 3), "y": round(y / px_per_m, 3), "heading": round(h, 1)},
                   trail=[m(p) for p in trail[-400:]], distance_to_goal_m=d)

    def refresh(goal_px=None, planned=None):
        """Grab a frame, update the measured pose, redraw. Returns True if the marker was seen."""
        frame = grab(); d = detect(frame)
        state["seen"] = d is not None
        if d is not None:
            state["pose"], state["det"] = pose_from(d), d
            if planned is not None: trail.append(state["pose"][:2])
        state["cam"] = frame
        if planned is not None:
            show(view, frame, state, planned, trail, px_per_m, wp_i)
        cv2.waitKey(1)
        pub_robot(goal_px)
        return d is not None

    run = 0
    while True:
        # 3. goal: click on the laptop map OR tap in the phone app
        run += 1
        goal_px = None
        if a.goal and run == 1:
            goal_px = tuple(map(int, a.goal.split(",")))
        else:
            clicked = []
            def click(e, x, y, *_):
                if e == cv2.EVENT_LBUTTONDOWN and not clicked: clicked.append((x, y))
            cv2.namedWindow("SENTRA live", cv2.WINDOW_NORMAL); cv2.setMouseCallback("SENTRA live", click)
            app.update(status="waiting_goal", run=run, goal=None, path=[], waypoint=0, waypoints=0,
                       message="Tap the map in the app (or click on the laptop) to set a goal. ESC = quit.")
            print("Click the GOAL on the map, or tap it in the phone app. (ESC to quit)")
            last = 0
            while goal_px is None:
                if time.time() - last > 0.5:                       # keep the app's robot position live
                    last = time.time(); refresh()
                f = view.copy(); draw_robot(f, *state["pose"], px_per_m)
                cv2.imshow("SENTRA live", f)
                if cv2.waitKey(30) == 27:
                    app.update(status="stopped", message="Laptop program closed."); return
                g = app.take_goal()
                if g: goal_px = (g[0] * px_per_m, g[1] * px_per_m)
                elif clicked: goal_px = clicked[0]
        refresh()
        x0, y0, h0 = state["pose"]

        # 4. A* from the real robot position
        start, goal = to_cell(x0, y0), to_cell(*goal_px)
        work = safe.copy()
        r = int(math.ceil(sp.ROBOT_R_M / sp.CELL_M))
        work[max(0, start[0] - r):start[0] + r + 1, max(0, start[1] - r):start[1] + r + 1] = 0   # robot stands here
        path, expanded = (None, 0) if work[goal] else plan(work, start, goal)
        if path is None:
            msg = "Goal is inside/too close to an obstacle." if work[goal] else "No route found."
            print(msg + " Pick another goal."); app.update(status="error", message=msg)
            time.sleep(1.5)
            if a.goal or a.sim: return
            continue
        corners = sp.smooth(path, work)
        wps = [cell_c(c) for c in corners[1:]]
        wps[-1] = goal_px
        planned = [(x0, y0)] + wps
        length = sum(math.dist(p, q) for p, q in zip(planned, planned[1:])) / px_per_m
        print(f"Run {run} - A*: {length:.2f} m, {len(wps)} waypoints, {expanded} cells expanded")
        trail.clear(); trail.append((x0, y0))
        app.update(status="driving", goal={"x": m(goal_px)[0], "y": m(goal_px)[1]}, path=[m(p) for p in planned],
                   waypoints=len(wps), waypoint=1, path_length_m=round(length, 3), final_error_cm=None,
                   message=f"Driving to goal ({length:.2f} m route)")

        # 5. drive with feedback
        log, t_start = [], time.time()
        def wait_done():
            time.sleep(0.15)
            while sp.get("/status") == "busy":
                refresh(goal_px, planned)
            for _ in range(5):                       # settle + get a good fix
                if refresh(goal_px, planned): break

        def record(kind, val, wp):
            x, y, h = state["pose"]
            log.append([round(time.time() - t_start, 2), round(x / px_per_m, 3), round(y / px_per_m, 3),
                        round(h, 1), round(wp[0] / px_per_m, 3), round(wp[1] / px_per_m, 3), kind, val])

        print("Robot status:", sp.get("/status"))
        lost = False
        for wp_i, wp in enumerate(wps):
            app.update(waypoint=wp_i + 1)
            for _ in range(MAX_TRIES):
                # never move on an old position: need a fresh sighting of the marker first
                if not any(refresh(goal_px, planned) for _ in range(LOST_FRAMES)):
                    lost = True
                    break
                x, y, h = state["pose"]
                d_m = math.dist((x, y), wp) / px_per_m
                if d_m < REACHED_M:
                    break
                err = wrap(math.degrees(math.atan2(-(wp[1] - y), wp[0] - x)) - h)
                if abs(err) > TURN_TOL_DEG:
                    cmd = err * TURN_SIGN
                    cmd = round(cmd * (TURN_GAIN_POS if cmd > 0 else TURN_GAIN_NEG))
                    sp.send_cmd(f"/turn?deg={cmd}"); record("turn", cmd, wp)
                    print(f"  wp {wp_i + 1}: turn {err:+.0f} deg"); wait_done(); continue
                cm = round(min(d_m, MAX_LEG_M) * 100)
                sp.send_cmd(f"/go?ms={int(cm / sp.CM_PER_SEC * 1000)}"); record("go", cm, wp)
                print(f"  wp {wp_i + 1}: go {cm} cm  (was {d_m * 100:.0f} cm away)"); wait_done()
            if lost:
                break
            record("reached", 0, wp)

        if lost:
            sp.send_cmd("/cmd?c=x")                       # make sure the robot is stopped
            msg = "Robot lost - it left the camera view (or the marker is hidden). Run stopped."
            print(msg); app.update(status="error", message=msg)
            time.sleep(2)
            if a.goal or a.sim: return
            continue

        refresh(goal_px, planned)
        x, y, _ = state["pose"]
        err_cm = math.dist((x, y), goal_px) / px_per_m * 100
        print(f"Run {run} finished. Final distance to goal: {err_cm:.1f} cm, time {time.time() - t_start:.0f} s")

        # 6. save log + result picture (numbered per run)
        log_file, pic_file = f"sentra_run{run}_log.csv", f"sentra_run{run}_result.png"
        with open(log_file, "w", newline="") as f:
            w = csv.writer(f); w.writerow(["t_s", "x_m", "y_m", "heading_deg", "target_x_m", "target_y_m", "cmd", "value"])
            w.writerows(log)
        final = show(view, state["cam"], state, planned, trail, px_per_m, len(wps) - 1, final_err=err_cm)
        cv2.imwrite(pic_file, final)
        print(f"Saved {log_file} and {pic_file}")
        app.update(status="done", final_error_cm=round(err_cm, 1),
                   message=f"Arrived {err_cm:.1f} cm from the goal. Tap a new goal to go again.")
        if a.goal or a.sim:
            return

# ---------------- turn calibration ----------------
def fresh_pose():
    """Wait for the camera to catch up, then return the marker (x, y, heading)."""
    time.sleep(1.0)
    for _ in range(3): grab()                      # flush old frames
    for _ in range(10):
        d = detect(grab())
        if d: return d[0], d[1], d[2]
    raise SystemExit("Marker not visible - check the camera view.")

def wait_idle():
    time.sleep(0.3)
    while sp.get("/status") == "busy": time.sleep(0.1)

def calibrate():
    print("Calibration: robot on the floor, about 50 cm of free space in front of it.")
    # 1) drive test: which way does the robot really go compared with the marker's FRONT?
    x0, y0, h0 = fresh_pose()
    sp.send_cmd("/go?ms=1000"); wait_idle()
    x1, y1, _ = fresh_pose()
    moved = math.hypot(x1 - x0, y1 - y0)
    if moved < 5:
        print("The robot hardly moved forward. Check batteries / wheels on the floor."); return
    drive_dir = math.degrees(math.atan2(-(y1 - y0), x1 - x0))
    _, _, h1 = fresh_pose()
    curve = wrap(h1 - h0)
    diff = wrap(drive_dir - h0)
    offset = HEADING_OFFSET + (180 if abs(diff) > 90 else 0)
    print(f"  drive test: robot drove {diff:+.0f} deg from the marker's FRONT direction")
    print(f"  straight-line test: heading changed {curve:+.0f} deg during a 1 s drive "
          f"({'drifts LEFT' if curve > 3 else 'drifts RIGHT' if curve < -3 else 'straight - good'})")
    # 2) turn test - each command direction is measured separately (they can differ)
    ratios = {1: [], -1: []}
    for cmd in (45, -45, 45, -45):           # 45 deg: even a 2x over-turn stays < 180, so the sign can't flip
        _, _, ha = fresh_pose()
        sp.send_cmd(f"/turn?deg={cmd}"); wait_idle()
        _, _, hb = fresh_pose()
        seen = wrap(hb - ha)
        ratios[1 if cmd > 0 else -1].append(seen / cmd)
        print(f"  asked {cmd:+d} deg -> camera saw {seen:+.0f} deg")
    rp, rn = (sum(ratios[k]) / len(ratios[k]) for k in (1, -1))
    sign = 1 if (rp + rn) > 0 else -1
    print()
    print("Put these lines at the top of sentra_tracker.py:")
    print(f"HEADING_OFFSET  = {offset % 360}")
    print(f"TURN_SIGN       = {sign}")
    for name, r in (("TURN_GAIN_POS", rp), ("TURN_GAIN_NEG", rn)):
        if abs(r) < 0.3:
            print(f"{name:15} = ?    # this direction hardly turned (saw {abs(r)*100:.0f}% of the command):"
                  " check the ESP32 cable is not pulling, the wheel/caster, and the battery")
        else:
            print(f"{name:15} = {1 / abs(r):.2f}")
    if abs(curve) > 3:
        print(f"Straight driving drifts {curve:+.0f} deg/s: try http://192.168.4.1/trim?v=15 (or -15) and run")
        print("--calibrate again; keep the TRIM value that makes the straight-line test closest to 0.")
    if abs(abs(rp) - abs(rn)) > 0.3 and min(abs(rp), abs(rn)) >= 0.3:
        print("Note: the two turn directions are very different - check for a dragging cable or a weak wheel.")

# ---------------- drawing ----------------
def draw_robot(f, x, y, h, px_per_m, col=(0, 200, 255)):
    r = int(0.08 * px_per_m)
    cv2.circle(f, (int(x), int(y)), r, col, -1); cv2.circle(f, (int(x), int(y)), r, (0, 0, 0), 2)
    tip = (int(x + 1.7 * r * math.cos(math.radians(h))), int(y - 1.7 * r * math.sin(math.radians(h))))
    cv2.arrowedLine(f, (int(x), int(y)), tip, (0, 0, 0), 3, tipLength=0.35)

def show(view, cam, state, planned, trail, px_per_m, wp_i, final_err=None):
    m = view.copy()
    cv2.polylines(m, [np.array(planned, np.int32)], False, (0, 90, 230), 3)
    for p in planned[1:]: cv2.circle(m, (int(p[0]), int(p[1])), 6, (0, 90, 230), -1)
    if len(trail) > 1: cv2.polylines(m, [np.array(trail, np.int32)], False, (40, 170, 40), 3)
    cv2.circle(m, (int(planned[-1][0]), int(planned[-1][1])), 10, (200, 0, 0), -1)
    draw_robot(m, *state["pose"], px_per_m)
    txt = f"Waypoint {wp_i + 1}/{len(planned) - 1}" if final_err is None else f"Done - {final_err:.1f} cm from goal"
    cv2.rectangle(m, (0, 0), (20 + 14 * len(txt), 40), (255, 255, 255), -1)
    cv2.putText(m, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
    c = cam.copy()
    if state.get("seen", True) and state["det"] is not None:
        cv2.polylines(c, [state["det"][4].astype(np.int32)], True, (0, 255, 0), 3)
    else:
        cv2.rectangle(c, (0, 0), (c.shape[1], 46), (0, 0, 200), -1)
        cv2.putText(c, "ROBOT NOT VISIBLE", (10, 33), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    out = np.hstack([c, m])
    cv2.imshow("SENTRA live", out)
    return out

# ---------------- simulator (for testing without hardware) ----------------
class Sim:
    """Fake overhead camera + robot with realistic errors (speed and turn errors, drift)."""
    def __init__(self):
        self.base = cv2.resize(sp.make_test_image(), (1600, 1200), interpolation=cv2.INTER_NEAREST)
        self.ppm = 1600 / 2.0                       # 2 m wide arena
        self.x, self.y, self.h = 0.15 * self.ppm, 0.15 * self.ppm, -90.0   # top-left, facing down
        m = DICT.generateImageMarker(MARKER_ID, 240)
        self.mk = cv2.copyMakeBorder(m, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)
        self.rng = np.random.default_rng(7)
    def grab(self):
        img = self.base.copy()
        cv2.circle(img, (int(self.x), int(self.y)), int(0.11 * self.ppm), (120, 120, 235), -1)   # pink shell
        s = MARKER_SIZE_M * self.ppm * 300 / 240                                                  # incl. white border
        h = math.radians(self.h); f = np.array([math.cos(h), -math.sin(h)]); l = np.array([-math.sin(h), -math.cos(h)])
        c = np.array([self.x, self.y])
        dst = np.float32([c + f * s / 2 + l * s / 2, c + f * s / 2 - l * s / 2, c - f * s / 2 - l * s / 2, c - f * s / 2 + l * s / 2])
        src = np.float32([[0, 0], [299, 0], [299, 299], [0, 299]])
        M = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(cv2.cvtColor(self.mk, cv2.COLOR_GRAY2BGR), M, (img.shape[1], img.shape[0]))
        mask = cv2.warpPerspective(np.full((300, 300), 255, np.uint8), M, (img.shape[1], img.shape[0]))
        img[mask > 0] = warped[mask > 0]
        return img
    def send_cmd(self, path):
        if path.startswith("/turn"):
            deg = float(path.split("=")[1]); self.h += deg * self.rng.normal(1.12, 0.05)    # over-turns ~12%
        elif path.startswith("/go"):
            ms = float(path.split("=")[1]); dist = ms / 1000 * sp.CM_PER_SEC / 100 * self.rng.normal(0.85, 0.05)  # 15% short
            self.h += self.rng.normal(0, 3)                                                  # drift
            self.x += dist * self.ppm * math.cos(math.radians(self.h))
            self.y -= dist * self.ppm * math.sin(math.radians(self.h))
    def get(self, path, tries=4):
        return "idle"

if __name__ == "__main__":
    main()
