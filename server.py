#!/usr/bin/env python3
"""Local rocket flight viewer. Run: python server.py  ->  http://127.0.0.1:8765
Optional env vars: GOOGLE_MAPS_API_KEY (photorealistic 3D tiles), CESIUM_ION_TOKEN (world terrain),
OPENROCKET_JAR (path to OpenRocket jar if auto-detect fails), PORT."""
import glob, http.server, importlib.util, json, math, os, shutil, subprocess, sys, tempfile
import urllib.parse, urllib.request
#declare variable for the current directory
HERE = os.path.dirname(os.path.abspath(__file__))
PORT = int(os.environ.get("PORT", 8769))

# Helper to fetch JSON from a URL with a custom User-Agent header.


def get_json(url):
    req = urllib.request.Request(url, headers={"User-Agent": "rocket-viewer/1.0 (local app)"})
    with urllib.request.urlopen(req, timeout=15) as r:
        return json.load(r)

#helper to find OpenRocket jar file in common loc or from env var OPENROCKET_JAR
def find_jar():
    p = os.environ.get("OPENROCKET_JAR")
    if p and os.path.isfile(p):
        return p
    h = os.path.expanduser("~")
    pats = ["C:/Program Files/OpenRocket*/*.jar", "C:/Program Files/OpenRocket*/app/*.jar",
            "C:/Program Files (x86)/OpenRocket*/*.jar", h + "/AppData/Local/OpenRocket*/app/*.jar",
            "/Applications/OpenRocket.app/Contents/Java/*.jar", "/Applications/OpenRocket.app/Contents/app/*.jar",
            "/opt/openrocket*/*.jar", "/usr/share/openrocket/*.jar", h + "/OpenRocket*/*.jar",
            h + "/Downloads/OpenRocket*.jar", h + "/Applications/OpenRocket.app/Contents/Resources/app/*.jar"]
    for pat in pats:
        for f in sorted(glob.glob(pat)):
            if "openrocket" in os.path.basename(f).lower():
                return f

# Returns a dict with status of OpenRocket, Java, orhelper, and API keys.
def status():
    return dict(jar=find_jar(), java=bool(shutil.which("java")),
                orhelper=importlib.util.find_spec("orhelper") is not None,
                google_key=os.environ.get("GOOGLE_MAPS_API_KEY", ""),
                ion_token=os.environ.get("CESIUM_ION_TOKEN", ""))

#fetches current weather data using Open-Meteo API
def weather(lat, lon):
    w = get_json("https://api.open-meteo.com/v1/forecast?latitude=%s&longitude=%s&current=temperature_2m,"
                 "surface_pressure,wind_speed_10m,wind_direction_10m,wind_gusts_10m&wind_speed_unit=ms" % (lat, lon))["current"]
    try:
        elev = get_json("https://api.open-meteo.com/v1/elevation?latitude=%s&longitude=%s" % (lat, lon))["elevation"][0]
    except Exception:
        elev = 0
    return dict(temp_c=w["temperature_2m"], pressure_hpa=w["surface_pressure"], wind_ms=w["wind_speed_10m"],
                wind_dir=w["wind_direction_10m"], gust_ms=w["wind_gusts_10m"], elevation=elev)

#offeset lat/long in meters
def offset(lat, lon, east, north):
    return lat + north / 111320.0, lon + east / (111320.0 * math.cos(math.radians(lat)))

#demo trajectory generator for testing when no OpenRocket or CSV is available
def demo(lat, lon, w):
    """Simple stand-in trajectory (used when no OpenRocket / CSV is available)."""
    toward = math.radians((w["wind_dir"] + 180) % 360)
    pts, t = [], 0.0
    while True:
        alt = 300 * (1 - ((8 - t) / 8) ** 2) if t <= 8 else max(0.0, 300 - 6 * (t - 8))
        d = w["wind_ms"] * 0.6 * max(0.0, t - 1)
        la, lo = offset(lat, lon, math.sin(toward) * d, math.cos(toward) * d)
        pts.append([round(t, 2), la, lo, alt])
        if t > 8 and alt <= 0:
            return pts
        t += 0.5

# parses a csv input and returns a list of points with time, latitude, longitude, and altitude
def parse_csv(text, lat, lon):
    hdr, rows = None, []
    for ln in text.splitlines():
        s = ln.strip()
        if not s:
            continue
        if s.startswith("#"):
            b = s.lstrip("# ").strip()
            if b.lower().startswith("time") and "," in b:
                hdr = [h.strip().lower() for h in b.split(",")]
            continue
        if hdr is None:
            hdr = [h.strip().lower() for h in s.split(",")]
            continue
        rows.append(s.split(","))

    def ix(*n):
        return next((i for i, h in enumerate(hdr) if h.startswith(n)), None)
    t, a, la, lo = ix("time"), ix("altitude"), ix("latitude"), ix("longitude")
    e, n = ix("position east", "position x"), ix("position north", "position y")
    if t is None or a is None or ((la is None or lo is None) and (e is None or n is None)):
        raise ValueError("CSV needs Time, Altitude and Latitude/Longitude (or Position East/North).")
    pts = []
    for r in rows:
        try:
            if la is not None and lo is not None:
                y, x = float(r[la]), float(r[lo])
            else:
                y, x = offset(lat, lon, float(r[e]), float(r[n]))
            pts.append([float(r[t]), y, x, float(r[a])])
        except (ValueError, IndexError):
            pass
    return pts

# Summarizes a list of points (time, lat, lon, alt) into stats: max altitude, time to apogee, flight time, max speed
def summarize_points(points):
    if not points:
        return []

    altitudes = [point[3] for point in points]
    apogee_index = max(range(len(points)), key=lambda index: altitudes[index])
    speeds = []
    for previous, current in zip(points, points[1:]):
        elapsed = current[0] - previous[0]
        if elapsed <= 0:
            continue
        mean_lat = math.radians((current[1] + previous[1]) / 2)
        north = math.radians(current[1] - previous[1]) * 6371000
        east = math.radians(current[2] - previous[2]) * 6371000 * math.cos(mean_lat)
        vertical = current[3] - previous[3]
        speeds.append(math.sqrt(east * east + north * north + vertical * vertical) / elapsed)

    flight_time = points[-1][0] - points[0][0]
    return [
        {"name": "Maximum altitude", "unit": "m", "minimum": min(altitudes),
         "maximum": max(altitudes), "final": points[-1][3]},
        {"name": "Time to apogee", "unit": "s", "minimum": 0.0,
         "maximum": points[apogee_index][0], "final": points[apogee_index][0]},
        {"name": "Flight time", "unit": "s", "minimum": 0.0,
         "maximum": flight_time, "final": flight_time},
        {"name": "Maximum speed", "unit": "m/s", "minimum": min(speeds, default=0.0),
         "maximum": max(speeds, default=0.0), "final": speeds[-1] if speeds else 0.0},
    ]

# fetch motors that fit the .ork motor mount diameter
def fetch_motors(jar, ork):
    """Executes sim_runner.py to retrieve motors fitting the .ork mount diameter."""
    args = [sys.executable, os.path.join(HERE, "sim_runner.py"), "--list-motors", jar, ork]
    p = subprocess.run(args, capture_output=True, text=True, timeout=60)
    if p.returncode:
        raise RuntimeError("Failed to fetch motors: " + (p.stderr.strip().splitlines() or ["unknown error"])[-1])
    data = json.loads(p.stdout.strip().splitlines()[-1])
    if isinstance(data, list):
        return {"points": data, "stats": [], "events": []}
    return data

# Runs OpenRocket in a separate process (sim_runner.py).
def run_openrocket(jar, ork, lat, lon, w, motor="", ejection_delay=None, thrust_curve=None, motor_metadata=None):
    """Runs OpenRocket in a separate process (sim_runner.py)."""
    args = [sys.executable, os.path.join(HERE, "sim_runner.py"), "--run", jar, ork, str(lat), str(lon),
            str(w["wind_ms"]), str(w["wind_dir"]), str(w["temp_c"]), str(w["pressure_hpa"])]
    if motor or ejection_delay is not None or thrust_curve is not None or motor_metadata is not None:
        args.extend([motor, "AUTOMATIC", str(ejection_delay) if ejection_delay is not None else ""])
        args.append(json.dumps(thrust_curve, separators=(",", ":")) if thrust_curve is not None else "")
        args.append(json.dumps(motor_metadata, separators=(",", ":")) if motor_metadata is not None else "")
    p = subprocess.run(args, capture_output=True, text=True, timeout=300)
    if p.returncode:
        raise RuntimeError("OpenRocket run failed: " + (p.stderr.strip().splitlines() or ["unknown error"])[-1])
    return json.loads(p.stdout.strip().splitlines()[-1])

# HTTP server handler class
class H(http.server.BaseHTTPRequestHandler):
    def out(self, code, obj, ctype="application/json"):
        b = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)
# HTTP GET handler
    def do_GET(self):
        u = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(u.query))
        try:
            if u.path == "/":
                return self.out(200, open(os.path.join(HERE, "index.html"), "rb").read(), "text/html")
            if u.path == "/api/status":
                return self.out(200, status())
            if u.path == "/api/geocode":
                r = get_json("https://nominatim.openstreetmap.org/search?format=json&limit=1&q=" + urllib.parse.quote(q["q"]))
                if not r:
                    return self.out(404, {"error": "Address not found"})
                return self.out(200, dict(lat=float(r[0]["lat"]), lon=float(r[0]["lon"]), name=r[0]["display_name"]))
            self.out(404, {"error": "not found"})
        except Exception as ex:
            self.out(500, {"error": str(ex)})
# HTTP POST handler
    def do_POST(self):
        u = urllib.parse.urlparse(self.path)
        q = dict(urllib.parse.parse_qsl(u.query))
        body = self.rfile.read(int(self.headers.get("Content-Length") or 0))
        try:
            if u.path == "/api/model":
                st = status()
                if not (st["jar"] and st["orhelper"] and st["java"]):
                    return self.out(400, {"error": "OpenRocket engine not available."})
                with tempfile.TemporaryDirectory() as temp_dir:
                    ork_path = os.path.join(temp_dir, "rocket.ork")
                    model_path = os.path.join(temp_dir, "rocket.glb")
                    with open(ork_path, "wb") as ork_file:
                        ork_file.write(body)
                    args = [sys.executable, os.path.join(HERE, "sim_runner.py"),
                            "--export-model", st["jar"], ork_path, model_path]
                    result = subprocess.run(args, capture_output=True, text=True, timeout=90)
                    if result.returncode:
                        detail = (result.stderr.strip().splitlines() or ["unknown error"])[-1]
                        raise RuntimeError("Failed to export rocket model: " + detail)
                    return self.out(200, open(model_path, "rb").read(), "model/gltf-binary")

            if u.path == "/api/motors":
                st = status()
                if not (st["jar"] and st["orhelper"] and st["java"]):
                    return self.out(400, {"error": "OpenRocket engine not available."})
                with tempfile.NamedTemporaryFile(suffix=".ork", delete=False) as f:
                    f.write(body)
                try:
                    m_data = fetch_motors(st["jar"], f.name)
                    return self.out(200, m_data)
                finally:
                    os.unlink(f.name)

            lat, lon, fn = float(q["lat"]), float(q["lon"]), q.get("fname", "").lower()
            motor = q.get("motor", "").strip()
            thrust_curve_header = self.headers.get("X-Thrust-Curve")
            motor_metadata_header = self.headers.get("X-Custom-Motor")
            thrust_curve = None
            motor_metadata = None
            if motor_metadata_header:
                motor_metadata = json.loads(motor_metadata_header)
                if not isinstance(motor_metadata, dict):
                    raise ValueError("Custom motor specs must be an object.")
                for key, maximum in (("diameter_mm", 500), ("length_mm", 5000), ("mass_kg", 10000), ("propellant_mass_kg", 10000)):
                    value = motor_metadata.get(key)
                    if value is None:
                        continue
                    value = float(value)
                    if not math.isfinite(value) or value < 0 or value > maximum:
                        raise ValueError(f"Custom motor {key.replace('_', ' ')} is outside its valid range.")
                    motor_metadata[key] = value
                for key in ("designation", "manufacturer", "delays"):
                    value = motor_metadata.get(key)
                    if value is not None:
                        if not isinstance(value, str) or any(ord(character) < 32 for character in value):
                            raise ValueError(f"Custom motor {key} is invalid.")
                        motor_metadata[key] = value.strip()
                propellant = motor_metadata.get("propellant_mass_kg")
                loaded_mass = motor_metadata.get("mass_kg")
                if propellant is not None and loaded_mass is not None and propellant >= loaded_mass:
                    raise ValueError("Propellant mass must be less than loaded mass.")
            if thrust_curve_header:
                thrust_curve = json.loads(thrust_curve_header)
                if not isinstance(thrust_curve, list) or not 2 <= len(thrust_curve) <= 200:
                    raise ValueError("A custom thrust curve must contain between 2 and 200 points.")
                normalized_curve = []
                for point in thrust_curve:
                    if not isinstance(point, list) or len(point) != 2:
                        raise ValueError("Each thrust curve point must contain time and thrust.")
                    time, thrust = map(float, point)
                    if not math.isfinite(time) or not math.isfinite(thrust) or time < 0 or time > 600 or thrust < 0 or thrust > 200000:
                        raise ValueError("Curve times must be 0-600 seconds and thrust must be 0-200000 N.")
                    normalized_curve.append([time, thrust])
                if normalized_curve[0][0] != 0 or any(
                    current[0] <= previous[0]
                    for previous, current in zip(normalized_curve, normalized_curve[1:])
                ):
                    raise ValueError("Curve time must start at 0 seconds and increase strictly.")
                if not any(point[1] > 0 for point in normalized_curve):
                    raise ValueError("A custom thrust curve must include positive thrust.")
                if not fn.endswith(".ork"):
                    raise ValueError("Custom thrust curves require an OpenRocket (.ork) file.")
                has_complete_motor_specs = motor_metadata and all(
                    motor_metadata.get(key) is not None
                    for key in ("diameter_mm", "length_mm", "mass_kg", "propellant_mass_kg")
                )
                if not motor and not has_complete_motor_specs:
                    raise ValueError("Select a compatible motor or enter diameter, length, loaded mass, and propellant mass.")
            ejection_delay = q.get("ejection_delay", "").strip()
            if ejection_delay:
                ejection_delay = float(ejection_delay)
                if not math.isfinite(ejection_delay) or ejection_delay < 0:
                    raise ValueError("Ejection charge delay must be a non-negative number of seconds.")
            else:
                ejection_delay = None
            w = weather(lat, lon)
            stats, events = [], []
            if fn.endswith(".ork"):
                st = status()
                if not (st["jar"] and st["orhelper"] and st["java"]):
                    return self.out(400, {"error": "OpenRocket/Java/orhelper not found. Export a CSV from OpenRocket instead, or install them."})
                with tempfile.NamedTemporaryFile(suffix=".ork", delete=False) as f:
                    f.write(body)
                try:
                    result = run_openrocket(st["jar"], f.name, lat, lon, w, motor, ejection_delay, thrust_curve, motor_metadata)
                    pts, stats, events = result["points"], result.get("stats", []), result.get("events", [])
                    src = "OpenRocket"
                finally:
                    os.unlink(f.name)
            elif fn.endswith(".csv"):
                pts, src = parse_csv(body.decode("utf-8-sig"), lat, lon), "CSV"
            else:
                pts, src = demo(lat, lon, w), "demo trajectory"
            if not stats:
                stats = summarize_points(pts)
            self.out(200, dict(points=pts, weather=w, source=src, stats=stats, events=events))
        except Exception as ex:
            self.out(500, {"error": str(ex)})

    def log_message(self, *a):
        pass

# Main entry point
if __name__ == "__main__":
    s = status()
    print("OpenRocket:", s["jar"] or "not found", "| Java:", s["java"], "| orhelper:", s["orhelper"])
    print("Open http://127.0.0.1:%d" % PORT)
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()