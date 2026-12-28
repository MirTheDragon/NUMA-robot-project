"""NUMA simulator: builds the robot program for this PC, runs it, and serves the web page.

How the pieces fit together:

  robot sources (unmodified)  --compiled with-->  sim/  (stand-ins for clock, pad, servos, screen)
             |
             v
  numa-*.exe  --telemetry over TCP-->  run.py  --server-sent events-->  web page
              <--commands on stdin---          <--POST /cmd-----------

Saving any robot source file triggers a rebuild and a restart of the robot program.
"""
import contextlib
import argparse, hashlib, io, json, math, os, queue, re, shutil, socket, subprocess, sys, threading, time, webbrowser, zipfile
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

HERE = Path(__file__).resolve().parent
ROBOT = HERE.parent / "NUMA-robot-project"
SIM, WEB, BUILD = HERE / "sim", HERE / "web", HERE / "build"
NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=8137)
ap.add_argument("--program", default="main_walkcycletest", help="Makefile target to run")
ap.add_argument("--ref", help="run the code from this git branch or commit instead of the working files, e.g. main")
ap.add_argument("--no-browser", action="store_true")
args = ap.parse_args()

SOURCE_REPO, MAIN_BUILD = ROBOT, BUILD


def unpack(ref, prefix="ref-"):
    """Unpack the robot code of a git branch or commit into its own folder. Returns (code, build folder)."""
    if not re.fullmatch(r"[\w./-]{1,80}", ref) or ref.startswith("-"):
        raise RuntimeError("Not a valid branch or commit name")
    packed = subprocess.run(["git", "archive", "--format=zip", ref, SOURCE_REPO.name], cwd=SOURCE_REPO.parent,
                            capture_output=True, creationflags=NO_WINDOW)
    if packed.returncode:
        raise RuntimeError(packed.stderr.decode("utf-8", "replace"))
    folder = MAIN_BUILD / (prefix + re.sub(r"[^\w-]", "_", ref))
    shutil.rmtree(folder / "source", ignore_errors=True)
    zipfile.ZipFile(io.BytesIO(packed.stdout)).extractall(folder / "source")
    return folder / "source" / SOURCE_REPO.name, folder


if args.ref:
    ROBOT, BUILD = unpack(args.ref, "live-")

import ziglang  # noqa: E402  (installed by start-simulator.bat)
WINDOWS = os.name == "nt"
EXE = ".exe" if WINDOWS else ""
TARGET = "x86_64-windows-gnu" if WINDOWS else "x86_64-linux-gnu"
LIBRARIES = ["-lws2_32", "-lwinmm"] if WINDOWS else ["-lpthread"]
ZIG = str(Path(ziglang.__file__).parent / f"zig{EXE}")


# ---------------- broadcast to pages ----------------
clients, clients_lock = set(), threading.Lock()
sticky = {}  # last message of each lasting kind, replayed to pages that open later


def send(kind, line, keep=False):
    """Pass one JSON line to every open page. A page that falls far behind misses messages."""
    with clients_lock:
        if keep:
            sticky[kind] = line
        for q in clients:
            try:
                q.put_nowait(line)
            except queue.Full:
                pass


def status(state, detail=""):
    """Tell the page what is going on, and which version of the code it is looking at."""
    git = subprocess.run(["git", "log", "-1", "--format=%h %s", args.ref or "HEAD", "--"], cwd=SOURCE_REPO, capture_output=True,
                         text=True, encoding="utf-8", errors="replace", creationflags=NO_WINDOW).stdout.strip()
    dirty = subprocess.run(["git", "status", "--porcelain", "--", "."], cwd=SOURCE_REPO, capture_output=True,
                           text=True, creationflags=NO_WINDOW).stdout.strip() if not args.ref else ""
    send("status", json.dumps({"t": "status", "state": state, "detail": detail, "git": git,
                               "edited": bool(dirty), "program": args.program}), keep=True)
    print(f"[{state}] {detail[:2000]}", flush=True)


# ---------------- build ----------------
def program_sources(ROBOT):
    """The file list comes from the robot's Makefile, minus the I2C driver the sim replaces."""
    m = re.search(rf"^SRCS_{re.escape(args.program)}\s*=\s*(.+)$", (ROBOT / "Makefile").read_text("utf-8"), re.M)
    if not m:
        raise RuntimeError(f"SRCS_{args.program} not found in the Makefile")
    return [ROBOT / f for f in m.group(1).split() if f != "PCA9685.c"]


def watched():
    """Modification times of everything that should trigger a rebuild when it changes."""
    files = [*ROBOT.glob("*.cpp"), *ROBOT.glob("*.hpp"), *ROBOT.glob("*.c"), *ROBOT.glob("*.h"),
             ROBOT / "Makefile", *SIM.rglob("*.cpp"), *SIM.rglob("*.h")]
    return {str(f): f.stat().st_mtime_ns for f in files if f.exists()}


def compile_one(src, headers, ROBOT, BUILD):
    """Compile one file, or reuse the object from last time if nothing that affects it changed."""
    BUILD.mkdir(parents=True, exist_ok=True)
    flags = ["-c", "-O2", "-Wall", "-fno-sanitize=undefined", "-target", TARGET,
             "-I", str(SIM / "shim"), "-I", str(ROBOT)]
    if src.suffix == ".cpp":
        flags += ["-std=gnu++20"]
        if src.parent == ROBOT:
            flags += ["-include", str(SIM / "shim" / "prelude.h")]
    if src.name == "gamepad.cpp":
        flags += ["-DSIM_GAMEPAD_IO"]
    key = hashlib.sha1(repr((flags, src.read_bytes(), headers)).encode()).hexdigest()[:16]
    obj, note = BUILD / f"{src.stem}-{key}.o", BUILD / f"{src.stem}-{key}.txt"
    if obj.exists() and note.exists():
        return obj, note.read_text("utf-8"), True
    p = subprocess.run([ZIG, "c++" if src.suffix == ".cpp" else "cc", *flags, str(src), "-o", str(obj)],
                       capture_output=True, text=True, encoding="utf-8", errors="replace",
                       env=zig_env(), creationflags=NO_WINDOW)
    if p.returncode == 0:
        for old in BUILD.glob(f"{src.stem}-*"):
            if key not in old.name and re.fullmatch(rf"{re.escape(src.stem)}-[0-9a-f]{{16}}\.(o|txt)", old.name):
                old.unlink(missing_ok=True)
        note.write_text(p.stderr, "utf-8")
    return obj, p.stderr, p.returncode == 0


def zig_env():
    return {**os.environ, "ZIG_LOCAL_CACHE_DIR": str(BUILD / "zig-cache"), "ZIG_GLOBAL_CACHE_DIR": str(BUILD / "zig-global")}


build_lock = threading.Lock()


def build(ROBOT=ROBOT, BUILD=BUILD, quiet=False):
    """Compile and link. Returns the new exe, or raises with the compiler output."""
    with build_lock:
        if not quiet:
            status("building", "Compiling the robot program")
        headers = b"".join(f.read_bytes() for f in sorted([*ROBOT.glob("*.hpp"), *ROBOT.glob("*.h"), *SIM.rglob("*.h")]))
        headers = hashlib.sha1(headers).hexdigest()
        srcs = [*program_sources(ROBOT), SIM / "platform.cpp", SIM / "telemetry.cpp"]
        with ThreadPoolExecutor(4) as pool:
            results = list(pool.map(lambda s: compile_one(s, headers, ROBOT, BUILD), srcs))
        text = "\n".join(t for _, t, _ in results if t.strip())
        if not quiet:
            send("build", json.dumps({"t": "build", "text": text}), keep=True)
        if not all(ok for *_, ok in results):
            raise RuntimeError("\n".join(t for _, t, ok in results if not ok))
        exe = BUILD / f"numa-{int(time.time() * 1000)}{EXE}"
        p = subprocess.run([ZIG, "c++", "-O2", "-target", TARGET, *[str(o) for o, *_ in results],
                            *LIBRARIES, "-o", str(exe)], capture_output=True, text=True,
                           encoding="utf-8", errors="replace", env=zig_env(), creationflags=NO_WINDOW)
        if p.returncode:
            raise RuntimeError(p.stderr)
        return exe


# ---------------- run ----------------
class Robot:
    """The running robot program and the pipes to it."""

    def __init__(self):
        self.proc, self.exe, self.lock = None, None, threading.RLock()

    def command(self, text):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                try:
                    self.proc.stdin.write(text.encode() + b"\n")
                    self.proc.stdin.flush()
                except OSError:
                    pass

    def start(self, exe):
        with self.lock:
            self.stop()
            for old in BUILD.glob("numa-*"):
                if old.stem != exe.stem:
                    try:
                        old.unlink()
                    except OSError:
                        pass
            self.exe = exe
            srv = socket.create_server(("127.0.0.1", 0))
            srv.settimeout(20)
            self.proc = proc = subprocess.Popen(
                [str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                env={**os.environ, "NUMA_SIM_PORT": str(srv.getsockname()[1])}, creationflags=NO_WINDOW)
            threading.Thread(target=self.read_link, args=(proc, srv), daemon=True).start()
            threading.Thread(target=self.read_log, args=(proc,), daemon=True).start()
        status("running")

    def stop(self):
        with self.lock:
            proc, self.proc = self.proc, None  # cleared first, so this is not reported as a crash
            if proc and proc.poll() is None:
                proc.kill()
                proc.wait()

    def read_link(self, proc, srv):
        try:
            conn, _ = srv.accept()
        except OSError:
            return
        finally:
            srv.close()
        booted = False
        with conn, conn.makefile("r", encoding="utf-8") as lines:
            try:
                for line in lines:
                    line = line.rstrip("\n")
                    kind = line[6:line.index('"', 6)]
                    send(kind, line, keep=kind in ("model", "face"))
                    if not booted and kind == "face":
                        booted = True  # the boot prompt is up: get past it, as on the real pad
                        threading.Thread(target=self.pass_boot_prompt, daemon=True).start()
            except (OSError, ValueError):
                pass
        code = proc.wait()
        if self.proc is proc:
            status("stopped", f"The robot program ended with code {code}")

    def pass_boot_prompt(self):
        """Press A, then Y for older versions of the code. The new code still ignores the pad by then."""
        for button in (304, 308):
            self.command(f"ev 1 {button} 1")
            time.sleep(0.12)
            self.command(f"ev 1 {button} 0")
            time.sleep(0.08)

    def read_log(self, proc):
        """The planner prints thousands of lines a second when idle, so forward a sample."""
        buf, total, last = [], 0, time.monotonic()
        for raw in proc.stdout:
            total += 1
            buf.append(raw.decode("utf-8", "replace").rstrip())
            now = time.monotonic()
            if now - last > 0.2:
                send("log", json.dumps({"t": "log", "lines": buf[-25:], "count": total, "secs": now - last}))
                buf, total, last = [], 0, now
        if buf:
            send("log", json.dumps({"t": "log", "lines": buf[-25:], "count": total, "secs": 1}))


robot = Robot()


# ---------------- test route ----------------
# Past the boot prompt with A, or with Y in older versions of the code: (ms, gamepad event).
# The new code ignores the pad for its first second, so it does not see the Y, and tests start after BOOT_MS.
BOOT_PRESSES = ((0, (1, 304, 1)), (150, (1, 304, 0)), (200, (1, 308, 1)), (350, (1, 308, 0)))
BOOT_MS = 1400


def route_script(cycle, look=0.0, route="route", height=0, stance=0, look_x=0.0, look_y=0.0):
    """Turn sim/route.txt into timed gamepad events. `cycle` is how often to press X+Left first.
    `look` is how far the look stick swings from side to side meanwhile, from 0 to 1.
    `route` is route, benchmark or benchmark-full, the name of the text file. `height` and `stance` are how often to
    press A+Up and A+Right first (negative: A+Down and A+Left). `look_x` and `look_y` hold the look stick."""
    ms, out, sections, doubles = 1100, [], [], False

    def event(at, *numbers):
        out.append(f"{at} {' '.join(map(str, numbers))}")

    def settle(longest=6000):
        """Go on as soon as the robot stands still, so no load of one test leaks into the next."""
        event(ms, "settle", longest)

    for wait, numbers in BOOT_PRESSES:
        event(ms + wait, *numbers)
    ms += BOOT_MS
    settle(2000)  # time to stand up
    for _ in range(cycle):
        for wait, numbers in ((0, (1, 307, 1)), (100, (3, 16, -1)), (200, (3, 16, 0)), (300, (1, 307, 0))):
            event(ms + wait, *numbers)
        ms += 500
    for hat, presses in ((17, -height), (16, stance)):  # up is -1 on the hat, right is +1
        for _ in range(abs(presses)):
            step = 1 if presses > 0 else -1
            for wait, numbers in ((0, (1, 304, 1)), (100, (3, hat, step)), (200, (3, hat, 0)), (300, (1, 304, 0))):
                event(ms + wait, *numbers)
            ms += 600  # slow enough not to be a double tap
    if look_x or look_y:
        event(ms, 3, 3, round(look_x * 32767)); event(ms, 3, 4, round(-look_y * 32767))
    settle()
    setup = len(out)
    for line in (SIM / f"{route}.txt").read_text("utf-8").splitlines():
        if not line.split("#")[0].strip():
            continue
        if line.startswith("double "):  # double tap an arrow with A held, without waiting for it
            hat = {"Up": -1, "Down": 1}[line.split()[1]]
            for wait, numbers in ((0, (1, 304, 1)), (60, (3, 17, hat)), (120, (3, 17, 0)), (180, (3, 17, hat)), (240, (3, 17, 0)), (300, (1, 304, 0))):
                event(ms + wait, *numbers)
            doubles = True
            continue
        if line.startswith("sprint "):  # hold B (1) or let it go (0)
            event(ms, 1, 305, int(line.split()[1]))
            continue
        if line.startswith("sprinttoggle"):  # double tap B, without waiting for it
            for wait, value in ((0, 1), (100, 0), (200, 1), (300, 0)):
                event(ms + wait, 1, 305, value)
            doubles = True
            continue
        secs, side, ahead, turn, name = line.split(None, 4)  # seconds, or "settle" to wait for a standstill
        side, ahead, turn = (max(-1.0, min(1.0, float(v))) for v in (side, ahead, turn))
        event(ms, 3, 0, round(side * 32767)); event(ms, 3, 1, round(-ahead * 32767))
        event(ms, 3, 2, round(max(0, turn) * 255)); event(ms, 3, 5, round(max(0, -turn) * 255))
        event(ms, "mark", len(sections))
        sections.append({"ms": ms, "name": name.strip()})
        if secs == "settle":
            settle()
        else:
            ms += round(float(secs) * 1000)
    if look:
        start, walk = sections[0]["ms"], out[setup:]
        for at in range(start, ms, 40):  # one swing to both sides every 4 seconds
            event(at, 3, 3, round(look * 32767 * math.sin((at - start) / 4000 * 2 * math.pi)))
        assert "settle" not in [line.split()[1] for line in walk], "a swinging look needs fixed times"
        # Only the walk is sorted: the button presses before it must stay in the order written.
        out[setup:] = sorted(out[setup:], key=lambda line: int(line.split()[0]))
    if doubles:  # their events overlap the next line's
        out[setup:] = sorted(out[setup:], key=lambda line: int(line.split()[0]))
    out.append(f"{ms} end")
    return "\n".join(out), sections, ms


ref_exes = {}


def program(ref):
    """The robot program to run: that of a branch or commit, or without `ref` that of the working files."""
    if ref:
        commit = subprocess.run(["git", "rev-parse", "--verify", ref + "^{commit}"], cwd=SOURCE_REPO, capture_output=True,
                                text=True, creationflags=NO_WINDOW).stdout.strip() if not ref.startswith("-") else ""
        if not commit:
            raise RuntimeError(f"No branch or commit called {ref}")
        with ref_lock:
            key = (commit, tuple(sorted((k, v) for k, v in watched().items() if str(SIM) in k)))
            if key not in ref_exes or not Path(ref_exes[key]).exists():
                ref_exes[key] = build(*unpack(ref), quiet=True)
            return ref_exes[key]
    if not robot.exe:
        raise RuntimeError("The robot program has not been built yet")
    return robot.exe


@contextlib.contextmanager
def fast_run(exe, text, **env):
    """Run the robot program over a script of timed gamepad events. Gives the connection its telemetry comes in on."""
    script = MAIN_BUILD / f"route-{threading.get_ident()}.txt"
    script.write_text(text, "utf-8")
    srv = socket.create_server(("127.0.0.1", 0))
    srv.settimeout(20)
    proc = subprocess.Popen([str(exe)], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            env={**os.environ, "NUMA_SIM_PORT": str(srv.getsockname()[1]), "NUMA_SIM_SCRIPT": str(script), **env},
                            creationflags=NO_WINDOW)
    try:
        conn, _ = srv.accept()
        conn.settimeout(60)
        with conn:
            yield conn
    finally:
        proc.kill()
        proc.wait()
        srv.close()
        script.unlink(missing_ok=True)


def tour_script(tests):
    """One long walk through several tests, for the split screen: between two tests the robot only changes its
    height, stance and walk cycle, and has a look around. Returns the script and the name of each part."""
    ms, out, names = 1100, [], []
    now = {"cycle": 0, "height": 0, "stance": 0}

    def event(wait, *numbers):
        out.append(f"{ms + wait} {' '.join(map(str, numbers))}")

    def press(button, hat, step):  # hold a button and tap an arrow
        nonlocal ms
        for wait, numbers in ((0, (1, button, 1)), (100, (3, hat, step)), (200, (3, hat, 0)), (300, (1, button, 0))):
            event(wait, *numbers)
        ms += 500

    def look(x, y):
        event(0, 3, 3, round(x * 32767)); event(0, 3, 4, round(-y * 32767))

    def part(test, name):
        event(0, "mark", len(names)); names.append([test, name])

    for wait, numbers in BOOT_PRESSES:
        event(wait, *numbers)
    ms += BOOT_MS
    event(0, "settle", 2000)
    for number, test in enumerate(tests):
        part(number, "Changing height, stance or walk cycle" if number else "Standing")
        for _ in range((test["cycle"] - now["cycle"]) % 3):
            press(307, 16, -1)
        for key, hat, sign in (("height", 17, -1), ("stance", 16, 1)):
            change = test[key] - now[key]
            for _ in range(abs(change)):
                press(304, hat, sign if change > 0 else -sign)
        now = {k: test[k] for k in now}
        event(0, "settle", 4000)
        part(number, "Looking around")
        for x, y, secs in ((-1, 0, 3), (1, 0, 4), (0, 1, 3), (test["lookx"], test["looky"], 1)):
            look(x, y); ms += secs * 1000
        event(0, "settle", 4000)
        for line in (SIM / f"{test['route']}.txt").read_text("utf-8").splitlines():
            if not line.split("#")[0].strip():
                continue
            secs, side, ahead, turn, name = line.split(None, 4)
            side, ahead, turn = (float(v) for v in (side, ahead, turn))
            part(number, name.strip())
            event(0, 3, 0, round(side * 32767)); event(0, 3, 1, round(-ahead * 32767))
            event(0, 3, 2, round(max(0, turn) * 255)); event(0, 3, 5, round(max(0, -turn) * 255))
            if secs == "settle":
                event(0, "settle", 6000)
            elif test["route"] == "turning":  # one slow look to both sides
                start = ms
                for at in range(0, round(float(secs) * 1000), 40):
                    ms = start + at; look(math.sin(at / 1000 / float(secs) * 2 * math.pi), 0)
                ms = start + round(float(secs) * 1000); look(0, 0)
            else:
                ms += round(float(secs) * 1000)
        for axis in (0, 1, 2, 5, 3, 4):
            event(0, 3, axis, 0)
        event(0, "settle", 6000)
    out.append(f"{ms} end")
    return "\n".join(out), names


def run_route(ref, cycle, **options):
    """Run the route in fast mode. Returns the telemetry, one JSON message per line."""
    exe = program(ref)
    text, sections, end = route_script(cycle, **options)
    with fast_run(exe, text) as conn:
        parts = []
        while chunk := conn.recv(1 << 20):
            parts.append(chunk)
        data = b"".join(parts)
        if b'{"t":"done"}' not in data[-40:]:
            raise RuntimeError("The robot program stopped before the end of the route")
        for mark in re.finditer(rb'{"t":"mark","n":(\d+),"ms":(\d+)}', data):  # when each part really began
            sections[int(mark[1])]["ms"] = int(mark[2])
        end = int(re.findall(rb'"t":"tick","n":[^,]+,"ms":(\d+)', data[-20000:])[-1]) + 1
        return json.dumps({"t": "route", "route": options.get("route"), "sections": sections, "end": end}).encode() + b"\n" + data


ref_lock = threading.Lock()


def build_loop():
    """Rebuild and restart whenever a watched file changes."""
    seen = None
    while True:
        try:
            now = watched()
            if now != seen:
                time.sleep(0.3)  # let the editor finish saving
                seen = watched()
                try:
                    robot.start(build())
                except Exception as e:  # keep the last good program running
                    status("error", str(e))
        except OSError:
            pass
        time.sleep(0.7)


# ---------------- web ----------------
# Only these commands are passed on to the robot program.

def save_round(body):
    """Keep one round of test results in web/results.json, for dashboard.html. The same id replaces it."""
    try:
        new = json.loads(body)
        new["id"]
    except (ValueError, KeyError, TypeError):
        return False
    file = WEB / "results.json"
    rounds = json.loads(file.read_text("utf-8")) if file.exists() else []
    rounds = [r for r in rounds if r["id"] != new["id"]] + [new]
    file.write_text("[\n" + ",\n".join(json.dumps(r, separators=(",", ":"), ensure_ascii=False) for r in rounds) + "\n]\n", "utf-8")
    return True


TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8", ".txt": "text/plain", ".json": "application/json"}
COMMAND = re.compile(r"(ev \d{1,3} \d{1,4} -?\d{1,5}|rate \d+(\.\d+)?|pause [01]|step \d{1,5})")


wanted = {"number": time.time(), "show": ""}  # what the split screen should play


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def local(self):  # refuse requests that other web sites could trigger
        ok = {f"127.0.0.1:{args.port}", f"localhost:{args.port}", *(f"tile{n}.localhost:{args.port}" for n in range(4))}  # tiles: see watch.html
        origin = self.headers.get("Origin")
        return self.headers.get("Host") in ok and (origin is None or origin.split("//")[-1] in ok)

    def reply(self, code, body=b"", kind="text/plain"):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if not self.local():
            return self.reply(403)
        path = self.path.split("?")[0]
        if path == "/events":
            return self.events()
        if path == "/tour":
            return self.tour()
        if path == "/play":  # watch.html asks every few seconds what it should show
            return self.reply(200, json.dumps(wanted).encode(), "application/json")
        if path == "/route":
            query = parse_qs(urlsplit(self.path).query)
            try:
                number = lambda name, low, high, kind: max(low, min(high, kind(query.get(name, ["0"])[0])))
                data = run_route(
                    query.get("ref", [""])[0], number("cycle", 0, 2, int), look=number("look", 0, 1, float),
                    route=query["route"][0] if query.get("route", [""])[0] in {f.stem for f in (HERE / "sim").glob("*.txt")} else "route",
                    height=number("height", -3, 5, int), stance=number("stance", -4, 4, int),
                    look_x=number("lookx", -1, 1, float), look_y=number("looky", -1, 1, float))
                return self.reply(200, data)
            except (RuntimeError, OSError, ValueError) as e:
                return self.reply(500, str(e).encode())
        f = (WEB / ("index.html" if path == "/" else path.lstrip("/"))).resolve()
        if WEB not in f.parents or not f.is_file() or f.suffix not in TYPES:
            return self.reply(404)
        self.reply(200, f.read_bytes(), TYPES[f.suffix])

    def tour(self):
        """Stream one long walk through a list of tests. The robot program waits whenever the page has enough."""
        started = False
        try:
            query = parse_qs(urlsplit(self.path).query)
            tests = []
            for t in json.loads(query["tests"][0])[:40]:
                limit = lambda name, low, high, kind: max(low, min(high, kind(t.get(name, 0))))
                tests.append({"route": t["route"] if t.get("route") in ("benchmark", "turning") else "route", "cycle": limit("cycle", 0, 2, int),
                              "height": limit("height", -3, 5, int), "stance": limit("stance", -4, 4, int),
                              "lookx": limit("lookx", -1, 1, float), "looky": limit("looky", -1, 1, float)})
            exe = program(query.get("ref", [""])[0])
            text, names = tour_script(tests)
            with fast_run(exe, text, NUMA_SIM_FACE="1") as conn:
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.end_headers()
                started = True
                self.wfile.write(json.dumps({"t": "parts", "parts": names}).encode() + b"\n")
                while chunk := conn.recv(1 << 16):
                    self.wfile.write(chunk)
            self.close_connection = True
        except (RuntimeError, ValueError, KeyError, AttributeError, TypeError, OSError) as e:
            self.close_connection = True
            if not started:
                self.reply(500, str(e).encode())

    def do_POST(self):
        limit = 16 << 20 if self.path == "/round" else 65536
        body = self.rfile.read(min(int(self.headers.get("Content-Length") or 0), limit)).decode("utf-8", "replace")
        if not self.local():
            return self.reply(403)
        if self.path == "/round":
            return self.reply(204 if save_round(body) else 400)
        if self.path == "/restart":
            if robot.exe:
                robot.start(robot.exe)
            return self.reply(204)
        if self.path == "/play":  # the query string for watch.html, e.g. code=compare. Empty: the idle screen
            wanted.update(number=time.time(), show=body[:300])
            return self.reply(204)
        if self.path == "/cmd":
            for line in body.splitlines():
                if COMMAND.fullmatch(line):
                    robot.command(line)
            return self.reply(204)
        self.reply(404)

    def events(self):
        """Stream messages to one page until it closes."""
        q = queue.Queue(2000)
        with clients_lock:
            for line in sticky.values():
                q.put_nowait(line)
            clients.add(q)
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            while True:
                try:
                    out = [q.get(timeout=5)]
                    while not q.empty() and len(out) < 200:
                        out.append(q.get_nowait())
                    self.wfile.write("".join(f"data: {x}\n\n" for x in out).encode())
                except queue.Empty:
                    self.wfile.write(b": idle\n\n")
        except OSError:
            pass
        finally:
            with clients_lock:
                clients.discard(q)
            self.close_connection = True


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False
    request_queue_size = 64  # the four tiles ask for all their files at once


if __name__ == "__main__":
    url = f"http://localhost:{args.port}"
    try:
        server = Server(("127.0.0.1", args.port), Handler)
    except OSError:
        sys.exit(f"Port {args.port} is in use. The simulator may already be running at {url}")
    threading.Thread(target=build_loop, daemon=True).start()
    print(f"NUMA simulator: {url}  (Ctrl+C to stop)", flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        robot.stop()
