# EEE309 SENTRA - small web API so the phone app can show the live map, robot and route.
# Started automatically by sentra_tracker.py. Built-in Python only (no installs).
#
#   GET  http://<laptop>:5000/api/state     -> JSON with everything (see STATE below)
#   GET  http://<laptop>:5000/api/map.png   -> obstacle map picture (white free, grey margin, black obstacle)
#   POST http://<laptop>:5000/api/goal      -> body {"x": 1.2, "y": 0.8}  (metres) = send the robot there
#   GET  http://<laptop>:5000/              -> simple test page (open it in the phone browser)
#
# Coordinates: metres, origin = TOP-LEFT corner of the camera picture, x to the right, y DOWN.
# Heading: degrees, 0 = facing right, 90 = facing up (counter-clockwise positive).
import json, socket, threading, time
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

PORT = 5000
_lock = threading.Lock()
STATE = {
    "status": "starting",          # starting / waiting_goal / driving / done / error
    "message": "",
    "run": 0,                      # run number (goes up every new goal)
    "robot": None,                 # {"x", "y", "heading"}
    "goal": None,                  # {"x", "y"}
    "path": [],                    # planned route [[x, y], ...]
    "trail": [],                   # real driven path [[x, y], ...]
    "distance_to_goal_m": None,
    "waypoint": 0, "waypoints": 0,
    "path_length_m": None,
    "final_error_cm": None,
    "map": None,                   # {"width_m","height_m","cell_m","rows","cols","grid":["0010..",...]}
    "updated": 0,                  # server clock when the data last changed (compare with "server_time")
}
_map_png = b""
_goal_request = None


def _num(o):
    """Let JSON handle numpy numbers (float32, int64...)."""
    try: return o.item()
    except AttributeError: return float(o)


def update(**kw):
    with _lock:
        STATE.update(kw)
        STATE["updated"] = round(time.time(), 2)


def set_map(info, png_bytes):
    global _map_png
    with _lock:
        STATE["map"] = info
        _map_png = png_bytes


def take_goal():
    """Return a goal sent by the app as (x_m, y_m), or None."""
    global _goal_request
    with _lock:
        g, _goal_request = _goal_request, None
    return g


TEST_PAGE = """<!doctype html><html><head><meta name=viewport content="width=device-width">
<title>SENTRA</title><style>body{font-family:sans-serif;text-align:center;margin:8px}
canvas{width:100%;max-width:700px;border:1px solid #888;touch-action:none}</style></head><body>
<h3>SENTRA live</h3><canvas id=c></canvas><p id=s>connecting...</p><p>Tap the map to send a goal.</p>
<script>
const c=document.getElementById('c'),x=c.getContext('2d'),s=document.getElementById('s');
let st=null,img=new Image(),run=-1;
async function tick(){try{st=await (await fetch('/api/state')).json();
 if(st.map&&st.run!==run){run=st.run;img.src='/api/map.png?'+Date.now();}draw();
 s.textContent=st.status+(st.distance_to_goal_m!=null?' | '+(st.distance_to_goal_m*100).toFixed(0)+' cm to goal':'')+(st.message?' | '+st.message:'');
}catch(e){s.textContent='no connection';}}
function draw(){if(!st||!st.map)return;const m=st.map,k=c.width/m.width_m;c.height=m.height_m*k;
 if(img.complete)x.drawImage(img,0,0,c.width,c.height);
 const line=(p,col,w)=>{if(p.length<2)return;x.strokeStyle=col;x.lineWidth=w;x.beginPath();
  p.forEach((q,i)=>i?x.lineTo(q[0]*k,q[1]*k):x.moveTo(q[0]*k,q[1]*k));x.stroke();};
 line(st.path,'#e8590c',3);line(st.trail,'#2f9e44',3);
 if(st.goal){x.fillStyle='#1971c2';x.beginPath();x.arc(st.goal.x*k,st.goal.y*k,8,0,7);x.fill();}
 if(st.robot){const r=st.robot,h=r.heading*Math.PI/180;x.fillStyle='#fcc419';x.beginPath();
  x.arc(r.x*k,r.y*k,10,0,7);x.fill();x.strokeStyle='#000';x.lineWidth=2;x.beginPath();
  x.moveTo(r.x*k,r.y*k);x.lineTo(r.x*k+22*Math.cos(h),r.y*k-22*Math.sin(h));x.stroke();}}
c.width=700;c.addEventListener('click',e=>{if(!st||!st.map)return;const b=c.getBoundingClientRect(),
 k=st.map.width_m/b.width;fetch('/api/goal',{method:'POST',headers:{'Content-Type':'application/json'},
 body:JSON.stringify({x:(e.clientX-b.left)*k,y:(e.clientY-b.top)*k})});});
setInterval(tick,500);tick();
</script></body></html>"""


class _Handler(BaseHTTPRequestHandler):
    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")          # lets any JS app read the data
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send(self, code, body, ctype):
        self.send_response(code); self._cors()
        self.send_header("Content-Type", ctype); self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204); self._cors(); self.end_headers()

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/api/state":
            with _lock: body = json.dumps({**STATE, "server_time": round(time.time(), 2)}, default=_num).encode()
            self._send(200, body, "application/json")
        elif path == "/api/map.png":
            with _lock: png = _map_png
            self._send(200 if png else 404, png, "image/png")
        elif path in ("/", "/index.html"):
            self._send(200, TEST_PAGE.encode(), "text/html; charset=utf-8")
        else:
            self._send(404, b"not found", "text/plain")

    def do_POST(self):
        global _goal_request
        if self.path.split("?")[0] != "/api/goal":
            return self._send(404, b"not found", "text/plain")
        try:
            n = int(self.headers.get("Content-Length", 0))
            d = json.loads(self.rfile.read(n) or b"{}")
            g = (float(d["x"]), float(d["y"]))
        except Exception:
            return self._send(400, b'{"ok":false,"error":"send {\\"x\\":..,\\"y\\":..} in metres"}', "application/json")
        with _lock:
            _goal_request = g
        self._send(200, b'{"ok":true}', "application/json")

    def log_message(self, *args):
        pass                                                          # keep the terminal clean


def _local_ips():
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:
        pass
    return sorted(i for i in ips if not i.startswith("127."))


def start(port=PORT):
    srv = ThreadingHTTPServer(("0.0.0.0", port), _Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    ips = _local_ips() or ["<laptop-ip>"]
    for ip in ips:
        print(f"App server: http://{ip}:{port}/api/state   (test page: http://{ip}:{port}/)")
    return srv
