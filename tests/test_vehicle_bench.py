"""Run the actual bench firmware's protocol and wheel-frame self-tests on the host."""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class BenchFirmwareTests(unittest.TestCase):
    def test_protocol_and_wheel_frames(self):
        compiler = os.environ.get("CC") or shutil.which("cc") or shutil.which("gcc") or shutil.which("cl")
        if not compiler:
            self.skipTest("requires a host C compiler or a Visual Studio developer shell")
        vehicle = Path(__file__).resolve().parents[1] / "firmware" / "vehicle"
        units = ("diag_protocol", "bridge_rx", "bridge_wire", "vehicle_motion_safety",
                 "vehicle_drive_mix", "vehicle_drive_pipeline", "vehicle_zdt_adapter", "vehicle_zdt_frame")
        sources = [vehicle / "Src" / (unit + ".c") for unit in units]
        with tempfile.TemporaryDirectory() as tmp:
            main = Path(tmp) / "main.c"
            main.write_text('#include "diag_protocol.h"\nint main(void) { return !diag_protocol_selftest(); }\n',
                            encoding="ascii")
            exe = Path(tmp) / ("bench.exe" if os.name == "nt" else "bench")
            if Path(compiler).stem.lower() == "cl":
                args = ["/nologo", "/std:c11", "/W4", "/WX", "/I" + str(vehicle / "Inc"),
                        main, *sources, "/Fe:" + str(exe)]
            else:
                args = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-I", vehicle / "Inc",
                        main, *sources, "-o", exe]
            subprocess.run([compiler, *args], cwd=tmp, check=True)
            subprocess.run([exe], cwd=tmp, check=True)
