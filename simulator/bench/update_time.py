"""Compare the time the robot code needs per update between versions: python update_time.py <commit> ...
Times are for this PC. They only show how much heavier one version is than another."""
import os, subprocess, sys
from pathlib import Path

SIM = Path(__file__).resolve().parent.parent
REPO, OUT = SIM.parent, SIM / "build" / "bench"
OUT.mkdir(parents=True, exist_ok=True)
zig = next((SIM / ".toolchain").rglob("zig.exe"))
env = {**os.environ, "ZIG_LOCAL_CACHE_DIR": str(OUT / "zig-cache"), "ZIG_GLOBAL_CACHE_DIR": str(SIM / "build" / "zig-global")}
print("version | legs at a time | move | average us | 99% us | worst us | allocations per update | lines printed per s")
for ref in sys.argv[1:]:
    src = OUT / ref; src.mkdir(exist_ok=True)
    for name in subprocess.run(["git", "ls-tree", "--name-only", f"{ref}:NUMA-robot-project"], cwd=REPO, capture_output=True, text=True, check=True).stdout.split():
        if name.endswith((".cpp", ".hpp", ".h")):
            (src / name).write_bytes(subprocess.run(["git", "show", f"{ref}:NUMA-robot-project/{name}"], cwd=REPO, capture_output=True, check=True).stdout)
    exe = OUT / f"{ref}.exe"
    files = [str(src / f"{n}.cpp") for n in ("PathPlanner", "RobotBody", "ThreePointLeg", "RobotController", "ServoController")]
    subprocess.run([str(zig), "c++", "-O2", "-std=gnu++20", "-fno-sanitize=undefined", "-target", "x86_64-windows-gnu", "-I", str(SIM / "sim" / "shim"), "-I", str(SIM / "sim"),
                    "-I", str(src), "-include", str(SIM / "sim" / "shim" / "prelude.h"), *files, str(Path(__file__).with_suffix(".cpp")), "-o", str(exe)], env=env, check=True)
    for line in subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.splitlines():
        cycle, move, *rest = line.split(",")
        if len(rest) == 5: print(ref[:7], "|", 3 - int(cycle), "|", move, "|", " | ".join(rest), flush=True)
