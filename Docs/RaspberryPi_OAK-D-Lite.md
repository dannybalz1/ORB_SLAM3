# ORB-SLAM3 on Raspberry Pi 4 with OAK-D Lite (Visual-Inertial)

This guide describes the end-to-end process for running the `mono_inertial_oakd_lite` example on a Raspberry Pi 4 (4 GB RAM) with an OAK-D Lite camera as of October 2025. The instructions assume you are using the 64-bit Raspberry Pi OS (Debian Bookworm based) with all system packages up to date.

## 1. Prepare the operating system

1. Flash the latest **Raspberry Pi OS 64-bit** image to a fast UHS-I microSD card (32 GB or larger recommended).
2. Boot the Pi, connect to the network, and update the base system:
   ```bash
   sudo apt update
   sudo apt full-upgrade -y
   sudo reboot
   ```
3. After reboot, install build tools and dependencies required by ORB-SLAM3:
   ```bash
   sudo apt install -y build-essential cmake git pkg-config \
       libopencv-dev libeigen3-dev libboost-serialization-dev \
       libpng-dev libjpeg-dev libtiff-dev libopenexr-dev \
       libtbb-dev libglew-dev libgl1-mesa-dev libglfw3-dev
   ```

## 2. Install Pangolin (viewer backend)

Pangolin is not packaged on Raspberry Pi OS as of 2025. Build it from source:

```bash
mkdir -p ~/deps && cd ~/deps
sudo apt install -y libavcodec-dev libavutil-dev libavformat-dev libswscale-dev
if [ ! -d pangolin ]; then
    git clone --depth 1 https://github.com/stevenlovegrove/Pangolin.git pangolin
fi
cd pangolin
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF
cmake --build build -j$(nproc)
sudo cmake --install build
```

## 3. Install DepthAI SDK (C++ and Python)

The OAK-D Lite requires the DepthAI SDK. Use the combined install so both the C++ library and Python bindings are available.

```bash
mkdir -p ~/deps && cd ~/deps
if [ ! -d depthai-core ]; then
    git clone --depth 1 https://github.com/luxonis/depthai-core.git
fi
cd depthai-core
cmake -B build -S . -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=ON -DBUILD_EXAMPLES=OFF
cmake --build build -j$(nproc)
sudo cmake --install build

# Python package (needed for the calibration export script)
python3 -m pip install --upgrade pip
python3 -m pip install depthai==2.*
```

The install step places `depthai::core` and header files under `/usr/local`, which CMake will pick up automatically when `find_package(depthai CONFIG)` is invoked.

## 4. Clone and build ORB-SLAM3 with OAK-D Lite support

```bash
cd ~
if [ ! -d ORB_SLAM3 ]; then
    git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git
fi
cd ORB_SLAM3
# Copy this repository’s modified files if you are on a fork; otherwise fetch the branch with OAK-D Lite support.

# Build third-party dependencies bundled with ORB-SLAM3
cd Thirdparty/DBoW2
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
cd ../../g2o
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
cd ../../..

# Configure and build ORB-SLAM3
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
```

The `cmake` configure step prints `DepthAI SDK detected - OAK-D Lite support will be built.` when the SDK is correctly installed.

## 5. Export an accurate camera configuration

Although the repository ships with a generic `Examples/Monocular-Inertial/OAK-D-Lite.yaml`, you should create a calibration file that matches your specific camera.

1. Connect the OAK-D Lite to the Raspberry Pi 4 using the USB 3 port.
2. Run the helper script (uses Python DepthAI bindings):
   ```bash
   cd ~/ORB_SLAM3
   python3 tools/export_oakd_lite_yaml.py --fps 30 --imu-frequency 400
   ```
   The script prints the output path and overwrites `Examples/Monocular-Inertial/OAK-D-Lite.yaml` with device-specific intrinsics and IMU extrinsics. You can change the path or resolution using command-line arguments.

## 6. (Optional) Verify camera and IMU streams

Before launching ORB-SLAM3, confirm that DepthAI streams work:

```bash
python3 - <<'PY'
import depthai as dai
pipeline = dai.Pipeline()
cam = pipeline.createColorCamera()
cam.setPreviewSize(1280, 720)
cam.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
cam.setFps(30)
cam_xout = pipeline.createXLinkOut(); cam_xout.setStreamName('color'); cam.preview.link(cam_xout.input)
imu = pipeline.createIMU()
imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER, 400)
imu.enableIMUSensor(dai.IMUSensor.GYROSCOPE_CALIBRATED, 400)
imu_xout = pipeline.createXLinkOut(); imu_xout.setStreamName('imu'); imu.out.link(imu_xout.input)
with dai.Device(pipeline) as device:
    print('Color frame queue size:', device.getOutputQueue('color').getMaxSize())
    print('IMU queue size:', device.getOutputQueue('imu').getMaxSize())
PY
```

This quick check ensures that the USB link is healthy and that the firmware recognises the IMU.

For a simpler go/no-go test that also checks the compiled executable and calibration file, run:

```bash
python3 tools/verify_oakd_lite_setup.py
```

All checks should report `OK` before you launch the demo.

## 7. Run visual–inertial ORB-SLAM3 with OAK-D Lite

1. Mount the OAK-D Lite rigidly on the robot or tripod to minimise vibrations.
2. Launch the executable compiled during step 4:
   ```bash
   cd ~/ORB_SLAM3
   ./Examples/Monocular-Inertial/mono_inertial_oakd_lite Vocabulary/ORBvoc.txt Examples/Monocular-Inertial/OAK-D-Lite.yaml
   ```
3. The program prints intrinsics/extrinsics on startup so you can verify they match the YAML file.
4. Press `Ctrl+C` to stop. If you provided a third argument when launching, the system stores the key-frame trajectory in TUM format.

## 8. Performance tips for Raspberry Pi 4

- Use a USB-C power supply capable of 3 A. Voltage drops can cause the OAK-D Lite to disconnect under load.
- Keep the Pi cool. Enabling the `performance` governor improves tracking stability:
  ```bash
  echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
  ```
- If real-time tracking is marginal, lower the preview size by editing `mono_inertial_oakd_lite.cc` (`setPreviewSize`) and regenerate the YAML using the helper script with matching dimensions.
- To save CPU cycles, run the viewer on a remote workstation by exporting poses via the TUM file and visualising offline.

## 9. Troubleshooting

| Symptom | Possible cause & fix |
| --- | --- |
| `DepthAI SDK detected` message missing during CMake configure | Ensure `sudo cmake --install build` was executed when building `depthai-core`, or export `CMAKE_PREFIX_PATH=/usr/local/lib/cmake/depthai` before running `cmake`. |
| `Failed to initialise OAK-D Lite pipeline` at runtime | Check USB 3 cable, provide external power to the camera (OAK-D Lite USB-C PD), and confirm no other process uses the device. |
| SLAM drifts quickly | Re-run `tools/export_oakd_lite_yaml.py`; verify the IMU-to-camera transform matches your mounting orientation. |
| Dropped frames | Use a quality USB 3 cable shorter than 1 m; consider disabling the desktop environment to free CPU/GPU resources. |

With these steps the Raspberry Pi 4 can run ORB-SLAM3 in visual–inertial mode using the OAK-D Lite camera.
