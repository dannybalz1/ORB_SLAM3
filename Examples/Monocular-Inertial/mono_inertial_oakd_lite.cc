/**
 * This file is part of ORB-SLAM3
 *
 * Copyright (C) 2017-2021 Carlos Campos, Richard Elvira, Juan J. Gómez Rodríguez, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
 * Copyright (C) 2014-2016 Raúl Mur-Artal, José M.M. Montiel and Juan D. Tardós, University of Zaragoza.
 *
 * ORB-SLAM3 is free software: you can redistribute it and/or modify it under the terms of the GNU General Public
 * License as published by the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * ORB-SLAM3 is distributed in the hope that it will be useful, but WITHOUT ANY WARRANTY; without even
 * the implied warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License along with ORB-SLAM3.
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <deque>
#include <iostream>
#include <thread>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <depthai/depthai.hpp>

#include "System.h"
#include "ImuTypes.h"

namespace
{
std::atomic<bool> g_running{true};

void signalHandler(int)
{
    g_running.store(false);
}

double toSeconds(const std::chrono::time_point<std::chrono::steady_clock>& tp,
                 std::chrono::time_point<std::chrono::steady_clock>& reference,
                 bool& referenceInitialised)
{
    if (!referenceInitialised)
    {
        reference = tp;
        referenceInitialised = true;
    }
    return std::chrono::duration<double>(tp - reference).count();
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 4)
    {
        std::cerr << std::endl
                  << "Usage: ./mono_inertial_oakd_lite path_to_vocabulary path_to_settings (trajectory_file_name)" << std::endl;
        return 1;
    }

    std::string trajectoryFile;
    bool saveTrajectory = false;
    if (argc == 4)
    {
        trajectoryFile = std::string(argv[3]);
        saveTrajectory = true;
    }

    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::IMU_MONOCULAR, true, 0, trajectoryFile);
    const float imageScale = SLAM.GetImageScale();

    std::signal(SIGINT, signalHandler);

    dai::Pipeline pipeline;

    auto camera = pipeline.create<dai::node::ColorCamera>();
    camera->setBoardSocket(dai::CameraBoardSocket::CAM_A);
    camera->setResolution(dai::ColorCameraProperties::SensorResolution::THE_1080_P);
    camera->setFps(30);
    camera->setInterleaved(false);
    camera->setColorOrder(dai::ColorCameraProperties::ColorOrder::BGR);
    camera->setPreviewSize(1280, 720);

    auto xoutVideo = pipeline.create<dai::node::XLinkOut>();
    xoutVideo->setStreamName("frames");
    camera->preview.link(xoutVideo->input);

    auto imu = pipeline.create<dai::node::IMU>();
    constexpr std::int32_t imuFrequency = 400;
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER, imuFrequency);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_CALIBRATED, imuFrequency);
    imu->setBatchReportThreshold(5);
    imu->setMaxBatchReports(10);

    auto xoutImu = pipeline.create<dai::node::XLinkOut>();
    xoutImu->setStreamName("imu");
    imu->out.link(xoutImu->input);

    std::deque<ORB_SLAM3::IMU::Point> imuBuffer;
    std::chrono::time_point<std::chrono::steady_clock> referenceTime;
    bool referenceInitialised = false;

    try
    {
        dai::Device device(pipeline);
        auto videoQueue = device.getOutputQueue("frames", 4, false);
        auto imuQueue = device.getOutputQueue("imu", 100, false);

        // Print calibration to help users fill the YAML file if needed.
        try
        {
            auto calibration = device.readCalibration();
            auto intrinsics = calibration.getDefaultIntrinsics(dai::CameraBoardSocket::CAM_A, 1280, 720);
            auto extrinsics = calibration.getImuToCameraExtrinsics(dai::CameraBoardSocket::CAM_A);
            std::cout << "[OAK-D Lite] Intrinsics 1280x720 (fx, fy, cx, cy): " << intrinsics[0][0] << ", "
                      << intrinsics[1][1] << ", " << intrinsics[0][2] << ", " << intrinsics[1][2] << std::endl;
            std::cout << "[OAK-D Lite] IMU->Camera extrinsics (row-major 4x4):" << std::endl;
            for (std::size_t r = 0; r < extrinsics.size(); ++r)
            {
                for (std::size_t c = 0; c < extrinsics[r].size(); ++c)
                {
                    std::cout << extrinsics[r][c];
                    if (c + 1U < extrinsics[r].size())
                    {
                        std::cout << ", ";
                    }
                }
                std::cout << std::endl;
            }
        }
        catch (const std::exception& ex)
        {
            std::cerr << "Warning: Unable to read OAK-D Lite calibration from the device: " << ex.what() << std::endl;
        }

        double lastFrameTimestamp = 0.0;
        while (g_running.load())
        {
            // Drain IMU queue first to keep timestamps ordered.
            while (auto imuData = imuQueue->tryGet<dai::IMUData>())
            {
                for (const auto& packet : imuData->packets)
                {
                    const auto ts = packet.timestamp.get();
                    const double t = toSeconds(ts, referenceTime, referenceInitialised);

                    const auto& accel = packet.acceleroMeter;
                    const auto& gyro = packet.gyroscope;
                    imuBuffer.emplace_back(accel.x, accel.y, accel.z, gyro.x, gyro.y, gyro.z, t);
                }
            }

            auto frame = videoQueue->tryGet<dai::ImgFrame>();
            if (!frame)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }

            const auto ts = frame->getTimestamp();
            const double timestamp = toSeconds(ts, referenceTime, referenceInitialised);

            cv::Mat image = frame->getCvFrame();
            if (image.empty())
            {
                continue;
            }

            cv::Mat imageGray;
            if (image.channels() == 3)
            {
                cv::cvtColor(image, imageGray, cv::COLOR_BGR2GRAY);
            }
            else
            {
                imageGray = image;
            }

            if (imageScale != 1.f)
            {
                cv::resize(imageGray, imageGray, cv::Size(), imageScale, imageScale, cv::INTER_LINEAR);
            }

            std::vector<ORB_SLAM3::IMU::Point> imuMeasurements;
            while (!imuBuffer.empty() && imuBuffer.front().t <= timestamp)
            {
                imuMeasurements.push_back(imuBuffer.front());
                imuBuffer.pop_front();
            }

            if (!imuMeasurements.empty() && lastFrameTimestamp > 0.0 && imuMeasurements.back().t < lastFrameTimestamp)
            {
                // Discard measurements that are older than the previous frame.
                imuMeasurements.clear();
            }

            SLAM.TrackMonocular(imageGray, timestamp, imuMeasurements);
            lastFrameTimestamp = timestamp;
        }

        // Drain remaining IMU data to avoid dangling references before shutdown
        while (auto imuData = imuQueue->tryGet<dai::IMUData>())
        {
            (void)imuData;
        }
    }
    catch (const std::exception& ex)
    {
        std::cerr << "Failed to initialise OAK-D Lite pipeline: " << ex.what() << std::endl;
        return 1;
    }

    SLAM.Shutdown();

    if (saveTrajectory)
    {
        SLAM.SaveKeyFrameTrajectoryTUM(trajectoryFile);
    }

    return 0;
}
