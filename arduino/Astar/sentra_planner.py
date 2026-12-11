# EEE309 SENTRA - camera image -> occupancy grid -> A* route -> robot commands
# Install once:  py -m pip install numpy opencv-python matplotlib
# Run:           py sentra_planner.py                (uses SOURCE below, click start + goal)
#                py sentra_planner.py --source test   (built-in test image, no camera needed)
import argparse, math, time, urllib.request
import cv2
import numpy as np
from astar_planner import plan          # our A* (same folder)

# ---------------- settings ----------------
SOURCE        = "http://192.168.4.2:8080/shot.jpg"  # IP Webcam address, or 0 for laptop webcam, or "photo.jpg"
ESP32         = "http://192.168.4.1"                # robot address (SENTRA Wi-Fi)
ARENA_WIDTH_M = 2.0     # real width of what the camera sees (measure it!)
CELL_M        = 0.05    # grid cell size: 5 cm
ROBOT_R_M     = 0.10    # robot radius: obstacles are grown by this
DARK_OBSTACLES = True   # True = dark objects on light floor
BLOCK_FRAC    = 0.30    # a cell is blocked if >30% of its pixels are obstacle
CONTRAST      = 0.35    # obstacle = at least 35% darker (or lighter) than the floor around it
START_HEADING = 90      # robot facing direction at start (deg): 90 = towards top of image
CM_PER_SEC    = 25.0    # measured robot speed (calibrate: drive 2 s, measure cm, divide by 2)
MS_PER_DEG    = 5.0     # same value as MS_PER_DEG in sentra_robot.ino (for the animation)

# ---------------- 1. get image ----------------
def get_image(src):
    if src == "test":
        return make_test_image()
    if isinstance(src, str) and src.startswith("http"):
        data = urllib.request.urlopen(src, timeout=5).read()
        return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if isinstance(src, str) and not src.isdigit():
        return cv2.imread(src)
    cam = cv2.VideoCapture(int(src)); ok, img = cam.read(); cam.release()
    return img

def make_test_image(w=800, h=600):
    """Fake top-down photo: light floor with dark boxes (for testing without a camera)."""
    img = np.full((h, w, 3), 215, np.uint8)
    for (x, y, bw, bh) in [(180, 0, 40, 380), (450, 230, 40, 370), (600, 80, 120, 90),
                           (600, 420, 80, 70)]:
        cv2.rectangle(img, (x, y), (x + bw, y + bh), (45, 45, 45), -1)
    noise = np.random.default_rng(1).normal(0, 6, img.shape)
    return np.clip(img + noise, 0, 255).astype(np.uint8)

# ---------------- 2. image -> grid ----------------
def obstacle_mask(img):
    """Obstacle pixels = clearly darker (or lighter) than the LOCAL floor.
    The floor brightness is estimated with a large morphological filter, so uneven
    lighting, sunlight patches and shadows gradients are not mistaken for obstacles."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    small_w = 320
    k = small_w / gray.shape[1]
    small = cv2.resize(gray, (small_w, max(1, int(gray.shape[0] * k))), interpolation=cv2.INTER_AREA)
    ksz = int(small_w / 4) | 1                                        # objects smaller than 1/4 of the view
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksz, ksz))
    op = cv2.MORPH_CLOSE if DARK_OBSTACLES else cv2.MORPH_OPEN
    floor = cv2.morphologyEx(small, op, kernel)
    floor = cv2.GaussianBlur(floor, (0, 0), ksz / 3)
    floor = cv2.resize(floor, (gray.shape[1], gray.shape[0]), interpolation=cv2.INTER_LINEAR)
    ratio = cv2.GaussianBlur(gray, (5, 5), 0) / np.maximum(floor, 1)
    mask = (ratio < 1 - CONTRAST) if DARK_OBSTACLES else (ratio > 1 + CONTRAST)
    mask = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))  # remove specks
    return mask

def image_to_grid(img):
    mask = obstacle_mask(img)                                          # 1 = obstacle pixel
    px_per_m = img.shape[1] / ARENA_WIDTH_M
    cell_px = max(1, int(round(CELL_M * px_per_m)))
    ny, nx = img.shape[0] // cell_px, img.shape[1] // cell_px
    m = mask[:ny * cell_px, :nx * cell_px].reshape(ny, cell_px, nx, cell_px).mean(axis=(1, 3))
    grid = (m > BLOCK_FRAC).astype(np.uint8)
    r = int(math.ceil(ROBOT_R_M / CELL_M))
    safe = cv2.dilate(grid, np.ones((2 * r + 1, 2 * r + 1), np.uint8))
    return grid, safe, cell_px

# ---------------- 3. path -> straight legs -> commands ----------------
def line_is_free(safe, a, b):
    """True if the straight line between cells a and b touches no blocked cell."""
    n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    for t in np.linspace(0, 1, n + 1):
        r, c = int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t))
        if safe[r, c]:
            return False
    return True

def smooth(path, safe):
    """Keep only the corner points: jump to the farthest point we can reach in a straight line."""
    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not line_is_free(safe, path[i], path[j]):
            j -= 1
        out.append(path[j]); i = j
    return out

def path_to_commands(points, heading=START_HEADING):
    """Turn the corner points into turn/go commands.
    Angles: 0 = right, 90 = up in the image; positive turn = left (same as the robot)."""
    cmds = []
    for p, q in zip(points, points[1:]):
        dy, dx = q[0] - p[0], q[1] - p[1]
        seg_heading = math.degrees(math.atan2(-dy, dx))
        turn = (seg_heading - heading + 180) % 360 - 180
        if abs(turn) > 2:
            cmds.append(("turn", round(turn)))
        cmds.append(("go", round(math.hypot(dy, dx) * CELL_M * 100)))
        heading = seg_heading
    return cmds

# ---------------- 4. send to robot ----------------
def get(path, tries=4):
    """HTTP request to the robot, retried because the Wi-Fi link can be weak."""
    for k in range(tries):
        try:
            return urllib.request.urlopen(ESP32 + path, timeout=8).read().decode()
        except Exception as e:
            print(f"  (no reply to {path}, retry {k + 1}/{tries})")
            time.sleep(0.5)
    raise SystemExit("Robot not answering. Is the laptop on SENTRA Wi-Fi and close to the ESP32?")

def send_cmd(path):
    """Send one move. If the reply was lost but the robot already started (busy), don't send it twice."""
    try:
        urllib.request.urlopen(ESP32 + path, timeout=8).read()
    except Exception:
        if get("/status") != "busy":
            get(path)

def send(cmds, draw=None):
    """Send the moves one by one. draw(step, fraction) animates the map if a window is open."""
    def pause(sec):
        if draw: cv2.waitKey(max(1, int(sec * 1000)))   # keeps the window alive
        else: time.sleep(sec)

    print("Robot status:", get("/status"))
    for i, (kind, val) in enumerate(cmds):
        if kind == "turn":
            send_cmd(f"/turn?deg={val}"); expected = abs(val) * MS_PER_DEG / 1000
        else:
            ms = int(val / CM_PER_SEC * 1000)
            send_cmd(f"/go?ms={ms}"); expected = ms / 1000
        print("sent", kind, val)
        t0 = time.time()
        pause(0.2)
        while get("/status") == "busy":
            if draw: draw(i, min(1.0, (time.time() - t0) / max(expected, 0.1)))
            pause(0.1)
        if draw: draw(i, 1.0)
    print("Route finished")

# ---------------- main ----------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--source", default=SOURCE)
    ap.add_argument("--start", help="x,y in pixels (skip clicking)")
    ap.add_argument("--goal", help="x,y in pixels (skip clicking)")
    ap.add_argument("--send", action="store_true", help="send the commands to the robot")
    ap.add_argument("--save", default="sentra_route.png")
    a = ap.parse_args()

    img = get_image(a.source)
    grid, safe, cell_px = image_to_grid(img)
    print(f"Grid {grid.shape[1]} x {grid.shape[0]} cells ({cell_px} px per {CELL_M*100:.0f} cm cell)")

    # picture of the map: white = free, black = obstacle, grey = too close for the robot
    view = np.full(grid.shape, 255, np.uint8); view[safe == 1] = 170; view[grid == 1] = 0
    view = cv2.cvtColor(cv2.resize(view, (grid.shape[1] * cell_px, grid.shape[0] * cell_px),
                                   interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

    pts = []
    if a.start and a.goal:
        pts = [tuple(map(int, a.start.split(","))), tuple(map(int, a.goal.split(",")))]
    else:
        def click(e, x, y, *_):
            if e == cv2.EVENT_LBUTTONDOWN and len(pts) < 2:
                pts.append((x, y))
                cv2.circle(view, (x, y), 8, (0, 160, 0) if len(pts) == 1 else (200, 0, 0), -1)
        cv2.namedWindow("SENTRA map"); cv2.setMouseCallback("SENTRA map", click)
        print("Click START (green) then GOAL (blue). Press any key when done.")
        while len(pts) < 2:
            cv2.imshow("SENTRA map", view)
            if cv2.waitKey(30) == 27: return

    to_cell = lambda p: (min(p[1] // cell_px, grid.shape[0] - 1), min(p[0] // cell_px, grid.shape[1] - 1))
    start, goal = to_cell(pts[0]), to_cell(pts[1])
    if safe[start] or safe[goal]:
        print("Start or goal is inside/too close to an obstacle - pick another spot."); return

    t0 = time.perf_counter()
    path, expanded = plan(safe, start, goal)
    ms = (time.perf_counter() - t0) * 1000
    if path is None:
        print("No route found."); return
    length = sum(math.hypot(p[0] - q[0], p[1] - q[1]) for p, q in zip(path, path[1:])) * CELL_M
    print(f"A*: {length:.2f} m, {expanded} cells expanded, {ms:.1f} ms")

    corners = smooth(path, safe)
    cmds = path_to_commands(corners)
    for c in cmds: print("  ", c[0], c[1], "deg" if c[0] == "turn" else "cm")

    poly = np.array([(c * cell_px + cell_px // 2, r * cell_px + cell_px // 2) for r, c in corners], np.int32)
    cv2.polylines(view, [poly], False, (0, 90, 230), 3)
    cv2.circle(view, tuple(poly[0]), 9, (0, 160, 0), -1); cv2.circle(view, tuple(poly[-1]), 9, (200, 0, 0), -1)
    side = np.hstack([cv2.resize(img, (view.shape[1], view.shape[0])), view])
    cv2.imwrite(a.save, side); print("Saved", a.save)

    interactive = not (a.start and a.goal)
    if not interactive:
        if a.send: send(cmds)
        return

    cv2.imshow("SENTRA map", side)
    if not a.send:
        print("Press any key in the map window to close."); cv2.waitKey(0); return

    # ---- live view: robot position estimated from the commands (no camera tracking yet) ----
    W = view.shape[1]
    poses, (x, y), h = [], tuple(map(float, poly[0])), START_HEADING
    k = 0
    poses.append((x, y, h))
    for kind, val in cmds:
        if kind == "turn": h += val
        else: k += 1; x, y = map(float, poly[k])
        poses.append((x, y, h))
    r_px = max(6, int(ROBOT_R_M / CELL_M * cell_px))

    def draw(i, f):
        frame = side.copy()
        (x0, y0, h0), (x1, y1, h1) = poses[i], poses[i + 1]
        x, y, h = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, h0 + (h1 - h0) * f
        trail = [(int(p[0]) + W, int(p[1])) for p in poses[:i + 1]] + [(int(x) + W, int(y))]
        cv2.polylines(frame, [np.array(trail, np.int32)], False, (40, 170, 40), 5)
        c = (int(x) + W, int(y))
        cv2.circle(frame, c, r_px, (0, 200, 255), -1); cv2.circle(frame, c, r_px, (0, 0, 0), 2)
        tip = (int(c[0] + 1.6 * r_px * math.cos(math.radians(h))), int(c[1] - 1.6 * r_px * math.sin(math.radians(h))))
        cv2.arrowedLine(frame, c, tip, (0, 0, 0), 3, tipLength=0.35)
        kind, val = cmds[i]
        txt = f"Step {i + 1}/{len(cmds)}: {kind} {val} {'deg' if kind == 'turn' else 'cm'}"
        cv2.rectangle(frame, (W, 0), (W + 22 + 15 * len(txt), 44), (255, 255, 255), -1)
        cv2.putText(frame, txt, (W + 10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2)
        cv2.imshow("SENTRA map", frame)

    draw(0, 0.0)
    print("Route shown - click the map window and press any key to START the robot.")
    cv2.waitKey(0)
    send(cmds, draw)
    print("Done - press any key in the map window to close.")
    cv2.waitKey(0)

if __name__ == "__main__":
    main()
