"""Build the STM32 and Raspberry Pi delivery archives from this checkout on Windows."""
import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile


ROOT = Path(__file__).resolve().parents[1]
VENDOR = "firmware/f405_smoke/Drivers"
CMSIS = f"{VENDOR}/CMSIS"
DEVICE = f"{CMSIS}/Device/ST/STM32F4xx"


def copy_inputs(root, destination, patterns):
    for pattern in patterns:
        files = [p for p in root.glob(pattern) if p.is_file()]
        if not files:
            raise FileNotFoundError(root / pattern)
        for source in files:
            target = destination / source.relative_to(root)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(source, target)


def archive(target, paths):
    """Zip a list of (on-disk file, archive name) pairs with stable metadata."""
    with zipfile.ZipFile(target, "x") as bundle:
        for path, member in sorted(paths, key=lambda pair: str(pair[1])):
            info = zipfile.ZipInfo(Path(member).as_posix())
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = 0o100644 << 16
            bundle.writestr(info, path.read_bytes())


def build_packages(root, destination):
    destination = destination.resolve()
    if destination.exists():
        raise FileExistsError(f"Choose a new output directory: {destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="lx01-pack-", dir=destination.parent) as temp:
        work = Path(temp)
        output = work / "delivery"
        output.mkdir()
        stm = work / "stm32"
        copy_inputs(root, stm, [
            "firmware/vehicle/Inc/*.h", "firmware/vehicle/Src/*.c", "firmware/vehicle/*.md",
            f"{VENDOR}/STM32F4xx_HAL_Driver/Inc/**/*.h", f"{VENDOR}/STM32F4xx_HAL_Driver/Src/*.c",
            f"{VENDOR}/STM32F4xx_HAL_Driver/LICENSE.txt", f"{CMSIS}/Include/*.h", f"{CMSIS}/LICENSE.txt",
            f"{DEVICE}/Include/stm32f4xx.h", f"{DEVICE}/Include/stm32f405xx.h",
            f"{DEVICE}/Include/system_stm32f4xx.h", f"{DEVICE}/LICENSE.txt",
            f"{DEVICE}/Source/Templates/system_stm32f4xx.c", f"{DEVICE}/Source/Templates/gcc/startup_stm32f405xx.s",
            "firmware/f405_smoke/STM32CubeIDE/STM32F405RGTX_FLASH.ld", "tools/build.ps1", "tools/build-vehicle.ps1",
        ])
        stm_files = [(p, p.relative_to(stm)) for p in stm.rglob("*") if p.is_file()]
        shell = shutil.which("pwsh") or shutil.which("powershell")
        if not shell:
            raise RuntimeError("PowerShell and the STM32CubeIDE ARM toolchain are required")
        subprocess.run([shell, "-NoProfile", "-File", str(stm / "tools/build-vehicle.ps1"),
                        "-Project", "lx01", "-Clean"], cwd=stm, check=True)
        images = [stm / f".local/lx01-gcc/lx01_chassis.{ext}" for ext in ("bin", "hex", "elf")]
        stm_readme = stm / "README.md"
        stm_readme.write_text(
            "# LX01 STM32F405RG\n\n"
            "烧录文件为 lx01_chassis.hex。使用 lx01_chassis.bin 时将起始地址设为 0x08000000。\n\n"
            "在 Windows 的包根目录运行 `./tools/build.ps1 -Project lx01 -Clean` 可重新生成底盘固件。"
            "安装 STM32CubeIDE 后可通过环境变量 STM32CUBEIDE_DIR 指定安装位置。"
            "接线、通信格式和已接入的执行器见 [固件说明](firmware/vehicle/README.md)。\n", encoding="utf-8")
        archive(output / "LX01-STM32F405.zip", stm_files + [(stm_readme, "README.md"), *[(p, p.name) for p in images]])

        pi = work / "raspberry_pi"
        copy_inputs(root / "raspberry_pi", pi, ["*.py", "README.md", "pyproject.toml"])
        pi_files = [(p, p.relative_to(pi)) for p in pi.iterdir()]
        env = dict(os.environ, SOURCE_DATE_EPOCH="946684800", PIP_DISABLE_PIP_VERSION_CHECK="1")
        subprocess.run([sys.executable, "-m", "pip", "wheel", "--no-index", "--no-build-isolation",
                        "--no-deps", "--wheel-dir", str(output), str(pi)], env=env, cwd=work, check=True)
        wheel, = output.glob("lx01_pi-*.whl")
        archive(output / "LX01-RaspberryPi.zip", pi_files + [(wheel, wheel.name)])
        sums = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in [*images, *sorted(output.iterdir())]}
        # Users extract the wheel from the Pi archive. Publish just two target bundles and hashes.
        wheel.unlink()
        (output / "SHA256.json").write_text(json.dumps(sums, indent=2) + "\n", encoding="utf-8")
        output.rename(destination)
    print(destination)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "logs/lx01-delivery" / datetime.now().strftime("%Y%m%d-%H%M%S"))
    args = parser.parse_args()
    build_packages(ROOT, args.output)
