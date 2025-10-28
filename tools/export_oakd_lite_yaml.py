#!/usr/bin/env python3
"""Export the current OAK-D Lite calibration into an ORB-SLAM3 YAML file."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

try:
    import depthai as dai
except Exception as exc:  # pragma: no cover - depthai is only available on target hardware
    raise SystemExit(f"depthai module is required to export calibration: {exc}") from exc


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate an ORB-SLAM3 camera configuration for OAK-D Lite using on-device calibration.",
    )
    parser.add_argument(
        "output",
        type=Path,
        nargs="?",
        default=Path("Examples/Monocular-Inertial/OAK-D-Lite.yaml"),
        help="Path to the YAML file that will be created/overwritten.",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=1280,
        help="Image width used when reading intrinsics (default: 1280).",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=720,
        help="Image height used when reading intrinsics (default: 720).",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=30.0,
        help="Target frame rate for the color camera (default: 30).",
    )
    parser.add_argument(
        "--imu-frequency",
        type=float,
        default=400.0,
        help="Target IMU frequency in Hz (default: 400).",
    )
    return parser


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()

    pipeline = dai.Pipeline()

    cam = pipeline.createColorCamera()
    cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    cam.setPreviewSize(args.width, args.height)
    cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
    cam.setFps(args.fps)

    imu = pipeline.createIMU()
    imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER, int(args.imu_frequency))
    imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_CALIBRATED, int(args.imu_frequency))

    try:
        with dai.Device(pipeline) as device:
            calib = device.readCalibration()
            intrinsics = calib.getDefaultIntrinsics(dai.CameraBoardSocket.CAM_A, args.width, args.height)
            extrinsics = calib.getImuToCameraExtrinsics(dai.CameraBoardSocket.CAM_A)
    except Exception as exc:
        parser.error(f"Unable to read calibration from OAK-D Lite: {exc}")

    fx = intrinsics[0][0]
    fy = intrinsics[1][1]
    cx = intrinsics[0][2]
    cy = intrinsics[1][2]

    rows = []
    for row in extrinsics:
        rows.extend(row)

    template = f"""%YAML:1.0

# Auto-generated with tools/export_oakd_lite_yaml.py
File.version: "1.0"

Camera.type: "PinHole"
Camera1.fx: {fx:.6f}
Camera1.fy: {fy:.6f}
Camera1.cx: {cx:.6f}
Camera1.cy: {cy:.6f}
Camera1.k1: 0.0
Camera1.k2: 0.0
Camera1.p1: 0.0
Camera1.p2: 0.0
Camera.width: {args.width}
Camera.height: {args.height}
Camera.newWidth: {args.width}
Camera.newHeight: {args.height}
Camera.fps: {args.fps:.2f}
Camera.RGB: 0
IMU.T_b_c1: !!opencv-matrix
   rows: 4
   cols: 4
   dt: f
   data: [{rows[0]:.9f}, {rows[1]:.9f}, {rows[2]:.9f}, {rows[3]:.9f},
          {rows[4]:.9f}, {rows[5]:.9f}, {rows[6]:.9f}, {rows[7]:.9f},
          {rows[8]:.9f}, {rows[9]:.9f}, {rows[10]:.9f}, {rows[11]:.9f},
          {rows[12]:.9f}, {rows[13]:.9f}, {rows[14]:.9f}, {rows[15]:.9f}]
IMU.NoiseGyro: 5.5e-03
IMU.NoiseAcc: 6.1e-02
IMU.GyroWalk: 3.7e-04
IMU.AccWalk: 9.5e-04
IMU.Frequency: {args.imu_frequency:.1f}
ORBextractor.nFeatures: 1200
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -2.5
Viewer.ViewpointF: 500.0
"""

    output_path = args.output
    if not output_path.is_absolute():
        output_path = Path.cwd() / output_path

    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(template)
    print(f"Calibration written to {output_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
