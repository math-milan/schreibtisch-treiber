"""Build and run all host tests.  Needs: pip install ziglang pyserial"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = tempfile.mkdtemp(prefix="desk-tests-")
INC = [f"-I{os.path.join(ROOT, d)}" for d in ("include", "common", "core", "boot", "tests")]
CORE = ["common/proto.c", "core/control.c", "core/node.c", "core/params.c", "core/poslog.c"]
CC = [sys.executable, "-m", "ziglang", "cc", "-std=c11", "-O1", "-Wall", "-Wextra",
      "-Wno-unused-function", "-D_CRT_SECURE_NO_WARNINGS"]


def build(name, sources, *extra):
    out = os.path.join(OUT, name)
    subprocess.run(CC + INC + [os.path.join(ROOT, s) for s in sources] + list(extra) + ["-o", out],
                   check=True)
    return out


exe = ".exe" if os.name == "nt" else ""
dll = ".dll" if os.name == "nt" else ".so"
unit = build("unit" + exe, ["tests/test_core.c", "boot/update.c"] + CORE)
sim = build("sim" + exe, ["tests/sim.c"] + CORE)
shim = build("shim" + dll, ["tests/shim.c", "boot/update.c"] + CORE, "-shared")

failed = 0
for cmd in ([unit], [sim], [sys.executable, os.path.join(ROOT, "tests/test_desk.py"), shim]):
    failed += subprocess.run(cmd).returncode != 0
sys.exit(1 if failed else 0)
