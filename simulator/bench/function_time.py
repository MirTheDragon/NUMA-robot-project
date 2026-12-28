"""Clock ticks spent in each function of the robot code. The robot code itself is never changed: the
timers go into a copy in build/timing.

  python function_time.py <commit or .> ...   run fixed moves, without servos or screen
  python3 function_time.py --live             on the Raspberry Pi: build the real program with timers
                                              (the robot then moves as always), see README-timing.md
"""
import collections, json, os, platform, re, shutil, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM, REPO = HERE.parent, HERE.parent.parent
OUT = SIM / "build" / "timing"
WINDOWS = platform.system() == "Windows"
CORE = ["PathPlanner", "RobotBody", "ThreePointLeg", "RobotController", "ServoController"]
# Loops that never return, or run only once
SKIP = {"main", "ikThread", "gamepadPollingThread", "showBootPrompt", "initGraphics", "shutdownGraphics", "getRenderer"}
FUNCTION = re.compile(r"^(?!inline|constexpr|static|if|for|while|else|switch|return|struct|class|enum|namespace)"
                      r"[A-Za-z_][\w:<>,&* ]*?[ &*]((?:\w+::)*~?\w+)\(([^;{}]*?)\)\s*(?:const)?\s*\{", re.M)


def with_timers(text):
    """Put a timer at the start of every function, and around the waits for the servo bus and the screen."""
    text = text.replace("\r\n", "\n")
    text = FUNCTION.sub(lambda m: m[0] if m[1] in SKIP else f'{m[0]} TIME_FUNCTION("{m[1]}");', text)
    text = text.replace("return PCA9685_setPWMVals(fd_, deviceAddress_, on, off);",
                        '{ TIME_FUNCTION("servo bus (I2C)"); return PCA9685_setPWMVals(fd_, deviceAddress_, on, off); }')
    text = text.replace("SDL_RenderPresent(getRenderer());", '{ TIME_FUNCTION("SDL_RenderPresent"); SDL_RenderPresent(getRenderer()); }')
    return '#include "function_timer.hpp"\n' + text


def copy_source(ref, to, timers, names=None):
    shutil.rmtree(to, ignore_errors=True); to.mkdir(parents=True)
    folder = REPO / "NUMA-robot-project"
    if ref == ".": files = {p.name: p.read_bytes() for p in folder.iterdir() if p.is_file()}
    else:
        listed = subprocess.run(["git", "ls-tree", "--name-only", f"{ref}:NUMA-robot-project"], cwd=REPO, capture_output=True, text=True, check=True).stdout.split()
        files = {n: subprocess.run(["git", "show", f"{ref}:NUMA-robot-project/{n}"], cwd=REPO, capture_output=True, check=True).stdout for n in listed if n.endswith((".cpp", ".hpp", ".h", ".c"))}
    for name, data in files.items():
        if not (name.endswith((".cpp", ".hpp", ".h", ".c")) or name == "Makefile"): continue
        if timers and name.endswith(".cpp"): data = with_timers(data.decode("utf-8")).encode("utf-8")
        (to / name).write_bytes(data)
    shutil.copy(HERE / "function_timer.hpp", to)


def compiler():
    if not WINDOWS: return ["g++"], dict(os.environ)
    zig = next((SIM / ".toolchain").rglob("zig.exe"))
    return ([str(zig), "c++", "-fno-sanitize=undefined", "-target", "x86_64-windows-gnu"],
            {**os.environ, "ZIG_LOCAL_CACHE_DIR": str(OUT / "zig-cache"), "ZIG_GLOBAL_CACHE_DIR": str(SIM / "build" / "zig-global")})


def bench(ref, timers):
    src = OUT / f"{'working' if ref == '.' else ref}-{'timed' if timers else 'plain'}"
    copy_source(ref, src, timers)
    cc, env = compiler()
    # -O2 as in the robot's Makefile
    flags = ["-O2", "-std=gnu++20", "-w", "-I", str(src), "-I", str(SIM / "sim"), "-I", str(SIM / "sim" / "shim"), "-include", str(SIM / "sim" / "shim" / "prelude.h")]
    if WINDOWS: flags.append("-DWITH_FACE_AND_PAD")
    objects = []
    for name in CORE + (["face_renderer", "gamepad"] if WINDOWS else []) + ["bench"]:
        source = HERE / "function_time.cpp" if name == "bench" else src / f"{name}.cpp"
        objects.append(str(src / f"{name}.o"))
        subprocess.run([*cc, *flags, *(["-DSIM_GAMEPAD_IO"] if name == "gamepad" else []), "-c", str(source), "-o", objects[-1]], env=env, check=True)
    exe = src / "bench.exe"
    subprocess.run([*cc, *objects, "-o", str(exe), *([] if WINDOWS else ["-lpthread"])], env=env, check=True)
    return subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout


def live():
    to = OUT / "live"
    copy_source(".", to, True)
    subprocess.run(["make", "main_walkcycletest", "CXX=g++ -DTIMING_LIVE"], cwd=to, check=True)
    print(f"\nReady. Start it with:\n  cd {to} && ./main_walkcycletest\nIt writes function_times.txt there every 10 seconds.")


def report(ref):
    rows, whole, other, clock = collections.defaultdict(dict), {}, {}, None
    for line in bench(ref, True).splitlines():
        kind, *v = line.split(",")
        if kind == "clock": clock = float(v[0])
        if kind == "f": rows[v[2]][int(v[0]), v[1]] = [float(x) for x in v[3:]]
    for line in bench(ref, False).splitlines():
        kind, *v = line.split(",")
        if kind == "whole": whole[int(v[0]), v[1]] = [float(x) for x in v[2:]]
        if kind == "other": other[v[0]] = [float(x) for x in v[1:]]
        if kind == "face": other["face drawing"] = [float(x) for x in v]
    result = {"ref": ref, "clock": clock, "other": other}
    for group, wanted in {"standing": ["stand"], "walking": ["forward", "curve", "diagonal turn"], "turning on the spot": ["turn"]}.items():
        keys = [k for k in whole if k[1] in wanted]
        mean = lambda name, i: sum(rows[name].get(k, [0] * 4)[i] for k in keys) / len(keys)
        table = [[n, mean(n, 0), mean(n, 1), max(rows[n].get(k, [0] * 4)[2] for k in keys), mean(n, 3)] for n in rows]
        table = sorted((r for r in table if r[1]), key=lambda r: -r[2])
        result[group] = {"whole": sum(whole[k][0] for k in keys) / len(keys), "worst": max(whole[k][1] for k in keys), "functions": table}
        total = sum(r[2] for r in table)
        print(f"\n{ref} {group}: {result[group]['whole']:.0f} ticks per update without timers, worst {result[group]['worst']:.0f}; the functions add up to {total:.0f}; {clock:.0f} ticks per us")
        print(f"{'function':52} calls/update  ticks/call  self/update  share  worst self  with callees")
        for n, calls, own, worst, all_ in table: print(f"{n:52} {calls:12.2f} {own / calls:11.0f} {own:12.0f} {own / total:6.1%} {worst:11.0f} {all_:13.0f}")
    print(other)
    return result


if __name__ == "__main__":
    if "--live" in sys.argv: live()
    else:
        results = [report(r) for r in sys.argv[1:] or ["."]]
        (OUT / "results.json").write_text(json.dumps(results, indent=1))
