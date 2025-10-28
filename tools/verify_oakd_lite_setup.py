#!/usr/bin/env python3
"""Validate that the Raspberry Pi + OAK-D Lite environment is ready for ORB-SLAM3."""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Tuple


def check_depthai_python() -> Tuple[bool, str]:
    try:
        import depthai as dai  # type: ignore
    except Exception as exc:  # pragma: no cover - depends on optional package
        return False, f"Import failed: {exc}"

    version = getattr(dai, "__version__", "unknown")
    detail = f"depthai Python module version {version} detected."

    try:
        devices = dai.Device.getAllAvailableDevices()
    except Exception as exc:  # pragma: no cover - requires hardware access
        return False, f"Unable to query connected OAK-D devices: {exc}"

    if not devices:
        return False, "No OAK-D devices detected over USB. Plug in the camera and ensure it is powered."

    detail += f" {len(devices)} device(s) detected."
    return True, detail


def check_depthai_core() -> Tuple[bool, str]:
    if shutil.which("cmake") is None:
        return False, "cmake not found in PATH."

    cmd = [
        "cmake",
        "--find-package",
        "-DNAME=depthai",
        "-DLANGUAGE=CXX",
        "-DMODE=EXIST",
    ]
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip() or "depthai C++ SDK not found by cmake."
        return False, detail

    return True, "depthai C++ SDK found by cmake (depthai::core will link correctly)."


def check_repo_build(repo_root: Path) -> Tuple[bool, str]:
    binary = repo_root / "Examples" / "Monocular-Inertial" / "mono_inertial_oakd_lite"
    if not binary.exists():
        return False, f"Executable not found at {binary}. Build the project (./build.sh) first."

    if not binary.is_file():
        return False, f"Expected a file at {binary}, but something else was found."

    return True, "OAK-D Lite demo executable is present."


def check_yaml(repo_root: Path) -> Tuple[bool, str]:
    yaml_path = repo_root / "Examples" / "Monocular-Inertial" / "OAK-D-Lite.yaml"
    if not yaml_path.exists():
        return False, f"Calibration file not found at {yaml_path}. Run tools/export_oakd_lite_yaml.py."

    return True, "Calibration YAML located."


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run a quick health check for the Raspberry Pi 4 + OAK-D Lite setup.",
    )
    parser.add_argument(
        "--repo-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Path to the ORB_SLAM3 repository (defaults to this script's parent directory).",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    repo_root = args.repo_root.resolve()
    if not repo_root.exists():
        parser.error(f"Repository root {repo_root} does not exist.")

    checks = [
        ("DepthAI Python bindings", check_depthai_python),
        ("DepthAI C++ SDK", check_depthai_core),
        ("mono_inertial_oakd_lite executable", lambda: check_repo_build(repo_root)),
        ("OAK-D Lite calibration", lambda: check_yaml(repo_root)),
    ]

    overall_ok = True
    for name, func in checks:
        ok, detail = func()
        status = "OK" if ok else "FAIL"
        print(f"[{status}] {name}")
        if detail:
            print(f"    {detail}")
        if not ok:
            overall_ok = False

    if not overall_ok:
        print("\nOne or more checks failed. Fix the reported issues and rerun this script.")
        return 1

    print("\nAll checks passed. You are ready to launch mono_inertial_oakd_lite.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
