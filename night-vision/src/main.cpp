#include <OpenNI.h>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>
#include <iostream>
#include <algorithm>
#include <chrono>
#include <ctime>
#include <sstream>
#include <iomanip>
#include <filesystem>
#include <deque>

namespace fs = std::filesystem;

// Get current timestamp string
std::string getTimestamp() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;
    std::tm tm;
    localtime_s(&tm, &time);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S") << "." << std::setfill('0') << std::setw(3) << ms.count();
    return oss.str();
}

std::string getDateStr() {
    auto now = std::chrono::system_clock::now();
    auto time = std::chrono::system_clock::to_time_t(now);
    std::tm tm;
    localtime_s(&tm, &time);
    std::ostringstream oss;
    oss << std::put_time(&tm, "%Y%m%d_%H%M%S");
    return oss.str();
}

// Convert IR frame to night-vision green display
cv::Mat irToNightVision(const openni::VideoFrameRef& frame) {
    int w = frame.getWidth();
    int h = frame.getHeight();

    cv::Mat irMat;
    if (frame.getVideoMode().getPixelFormat() == openni::PIXEL_FORMAT_GRAY16) {
        cv::Mat raw(h, w, CV_16UC1, const_cast<void*>(frame.getData()));
        double minVal, maxVal;
        cv::minMaxLoc(raw, &minVal, &maxVal);
        if (maxVal > minVal) {
            raw.convertTo(irMat, CV_8UC1, 255.0 / (maxVal - minVal),
                          -255.0 * minVal / (maxVal - minVal));
        } else {
            irMat = cv::Mat::zeros(h, w, CV_8UC1);
        }
    } else if (frame.getVideoMode().getPixelFormat() == openni::PIXEL_FORMAT_GRAY8) {
        irMat = cv::Mat(h, w, CV_8UC1, const_cast<void*>(frame.getData())).clone();
    } else {
        irMat = cv::Mat::zeros(h, w, CV_8UC1);
    }

    // Apply CLAHE for better contrast in dark scenes
    auto clahe = cv::createCLAHE(3.0, cv::Size(8, 8));
    cv::Mat enhanced;
    clahe->apply(irMat, enhanced);

    // Night vision green tint: map grayscale to green channel
    cv::Mat display = cv::Mat::zeros(h, w, CV_8UC3);
    std::vector<cv::Mat> channels(3);
    channels[0] = enhanced * 0.1;  // B - slight blue
    channels[1] = enhanced;         // G - full green
    channels[2] = enhanced * 0.05;  // R - minimal red
    cv::merge(channels, display);

    return display;
}

// Motion detection via depth frame differencing
struct MotionDetector {
    cv::Mat prevDepth;
    int threshold = 100;       // mm depth change to count as motion
    double motionRatio = 0.0;  // percentage of pixels with motion
    double triggerLevel = 0.02; // 2% of pixels changed = motion event
    cv::Mat motionMask;

    bool detect(const openni::VideoFrameRef& frame) {
        int w = frame.getWidth();
        int h = frame.getHeight();
        cv::Mat current(h, w, CV_16UC1, const_cast<void*>(frame.getData()));
        current = current.clone();

        if (prevDepth.empty()) {
            prevDepth = current;
            motionMask = cv::Mat::zeros(h, w, CV_8UC1);
            return false;
        }

        // Compute absolute difference
        motionMask = cv::Mat::zeros(h, w, CV_8UC1);
        int motionPixels = 0;
        int validPixels = 0;
        const uint16_t* curr = current.ptr<uint16_t>();
        const uint16_t* prev = prevDepth.ptr<uint16_t>();

        for (int i = 0; i < w * h; ++i) {
            if (curr[i] > 0 && prev[i] > 0) {
                validPixels++;
                int diff = std::abs(static_cast<int>(curr[i]) - static_cast<int>(prev[i]));
                if (diff > threshold) {
                    motionPixels++;
                    motionMask.data[i] = 255;
                }
            }
        }

        // Smooth the mask to reduce noise
        cv::medianBlur(motionMask, motionMask, 5);

        prevDepth = current;
        motionRatio = validPixels > 0 ? static_cast<double>(motionPixels) / validPixels : 0.0;
        return motionRatio > triggerLevel;
    }
};

int main(int argc, char** argv) {
    // --- Configuration ---
    std::string saveDir = "C:/Users/Quake/source/structure-sensor-viewer/captures";
    fs::create_directories(saveDir);

    openni::Status rc = openni::OpenNI::initialize();
    if (rc != openni::STATUS_OK) {
        std::cerr << "OpenNI init failed: " << openni::OpenNI::getExtendedError() << std::endl;
        return 1;
    }
    std::cout << "[" << getTimestamp() << "] OpenNI initialized." << std::endl;

    // --- Open Device (with auto-reconnect support) ---
    openni::Device device;
    rc = device.open(openni::ANY_DEVICE);
    if (rc != openni::STATUS_OK) {
        std::cerr << "Cannot open device: " << openni::OpenNI::getExtendedError() << std::endl;
        openni::OpenNI::shutdown();
        return 1;
    }

    const openni::DeviceInfo& info = device.getDeviceInfo();
    std::cout << "[" << getTimestamp() << "] Device: " << info.getName() << std::endl;

    // --- Create Depth Stream ---
    openni::VideoStream depthStream;
    rc = depthStream.create(device, openni::SENSOR_DEPTH);
    if (rc != openni::STATUS_OK) {
        std::cerr << "Cannot create depth stream." << std::endl;
        device.close();
        openni::OpenNI::shutdown();
        return 1;
    }

    openni::VideoMode depthMode;
    depthMode.setResolution(640, 480);
    depthMode.setFps(30);
    depthMode.setPixelFormat(openni::PIXEL_FORMAT_DEPTH_1_MM);
    depthStream.setVideoMode(depthMode);
    depthStream.setMirroringEnabled(false);

    // --- Create IR Stream ---
    openni::VideoStream irStream;
    bool hasIR = false;
    rc = irStream.create(device, openni::SENSOR_IR);
    if (rc == openni::STATUS_OK) {
        openni::VideoMode irMode;
        irMode.setResolution(640, 480);
        irMode.setFps(30);
        irMode.setPixelFormat(openni::PIXEL_FORMAT_GRAY16);
        irStream.setVideoMode(irMode);
        irStream.setMirroringEnabled(false);
        hasIR = true;
    }

    // --- Start Streams ---
    rc = depthStream.start();
    if (rc != openni::STATUS_OK) {
        std::cerr << "Cannot start depth stream." << std::endl;
        depthStream.destroy();
        if (hasIR) irStream.destroy();
        device.close();
        openni::OpenNI::shutdown();
        return 1;
    }

    if (hasIR) {
        rc = irStream.start();
        if (rc != openni::STATUS_OK) {
            hasIR = false;
        }
    }

    std::cout << "[" << getTimestamp() << "] Streams started. IR: " << (hasIR ? "YES" : "NO") << std::endl;
    std::cout << "\n=== Garden Night Vision ===\n" << std::endl;
    std::cout << "Controls:" << std::endl;
    std::cout << "  q/ESC      - Quit" << std::endl;
    std::cout << "  s          - Screenshot" << std::endl;
    std::cout << "  r          - Toggle recording" << std::endl;
    std::cout << "  d          - Toggle motion detection" << std::endl;
    std::cout << "  +/-        - Adjust motion sensitivity" << std::endl;
    std::cout << "  v          - Cycle view mode" << std::endl;
    std::cout << "  f          - Toggle fullscreen" << std::endl;

    cv::namedWindow("Garden Night Vision", cv::WINDOW_NORMAL);
    cv::resizeWindow("Garden Night Vision", 1280, 480);

    MotionDetector motion;
    bool motionDetect = true;
    bool recording = false;
    cv::VideoWriter videoWriter;

    // View modes: 0=dual, 1=IR only, 2=depth only, 3=motion overlay
    int viewMode = 0;
    const char* viewModeNames[] = {"DUAL", "IR NIGHT VISION", "DEPTH MAP", "MOTION DETECT"};
    const int numViewModes = 4;
    bool fullscreen = false;

    // FPS calculation
    auto fpsStart = std::chrono::steady_clock::now();
    int fpsFrames = 0;
    double currentFps = 0.0;

    // Motion event cooldown
    auto lastMotionAlert = std::chrono::steady_clock::now();
    int motionEventCount = 0;

    // Alert flash
    int alertFlashCounter = 0;

    openni::VideoFrameRef depthFrame, irFrame;

    while (true) {
        int streamCount = hasIR ? 2 : 1;
        openni::VideoStream* streams[2] = {&depthStream, hasIR ? &irStream : nullptr};
        int streamIdx = -1;
        rc = openni::OpenNI::waitForAnyStream(streams, streamCount, &streamIdx, 2000);
        if (rc != openni::STATUS_OK) {
            continue;
        }

        depthStream.readFrame(&depthFrame);
        if (hasIR) irStream.readFrame(&irFrame);
        if (!depthFrame.isValid()) continue;

        int w = depthFrame.getWidth();
        int h = depthFrame.getHeight();
        const auto* depthData = static_cast<const openni::DepthPixel*>(depthFrame.getData());

        // --- FPS ---
        fpsFrames++;
        auto fpsNow = std::chrono::steady_clock::now();
        double elapsed = std::chrono::duration<double>(fpsNow - fpsStart).count();
        if (elapsed >= 1.0) {
            currentFps = fpsFrames / elapsed;
            fpsFrames = 0;
            fpsStart = fpsNow;
        }

        // --- Motion detection ---
        bool motionTriggered = false;
        if (motionDetect) {
            motionTriggered = motion.detect(depthFrame);
            if (motionTriggered) {
                auto now = std::chrono::steady_clock::now();
                double sinceLastAlert = std::chrono::duration<double>(now - lastMotionAlert).count();
                if (sinceLastAlert > 3.0) {  // At most one alert per 3 seconds
                    motionEventCount++;
                    lastMotionAlert = now;
                    alertFlashCounter = 15;  // Flash for 15 frames

                    // Auto-save on motion
                    std::string fn = saveDir + "/motion_" + getDateStr() + ".png";
                    // Save will happen below after display is built

                    std::cout << "[" << getTimestamp() << "] MOTION DETECTED! Event #"
                              << motionEventCount << " (changed: "
                              << std::fixed << std::setprecision(1) << motion.motionRatio * 100
                              << "%)" << std::endl;
                }
            }
        }

        // --- Build depth visualization ---
        uint16_t minDepth = 65535, maxDepth = 0;
        for (int i = 0; i < w * h; ++i) {
            uint16_t d = depthData[i];
            if (d > 0) {
                minDepth = std::min(minDepth, d);
                maxDepth = std::max(maxDepth, d);
            }
        }

        cv::Mat depthMat(h, w, CV_16UC1, const_cast<void*>(depthFrame.getData()));
        cv::Mat normalized;
        if (maxDepth > minDepth) {
            depthMat.convertTo(normalized, CV_8UC1, 255.0 / (maxDepth - minDepth),
                               -255.0 * minDepth / (maxDepth - minDepth));
        } else {
            normalized = cv::Mat::zeros(h, w, CV_8UC1);
        }
        for (int i = 0; i < w * h; ++i) {
            if (depthData[i] == 0) normalized.data[i] = 0;
        }

        cv::Mat depthColored;
        cv::applyColorMap(normalized, depthColored, cv::COLORMAP_TURBO);
        for (int i = 0; i < w * h; ++i) {
            if (depthData[i] == 0) {
                depthColored.at<cv::Vec3b>(i / w, i % w) = cv::Vec3b(0, 0, 0);
            }
        }

        // --- IR Night Vision ---
        cv::Mat irDisplay;
        if (hasIR && irFrame.isValid()) {
            irDisplay = irToNightVision(irFrame);
        } else {
            irDisplay = cv::Mat::zeros(h, w, CV_8UC3);
        }

        // --- Motion overlay on IR ---
        cv::Mat motionOverlay = irDisplay.clone();
        if (motionDetect && !motion.motionMask.empty()) {
            // Highlight motion areas in red on the IR image
            for (int y = 0; y < h; ++y) {
                for (int x = 0; x < w; ++x) {
                    if (motion.motionMask.at<uint8_t>(y, x) > 0) {
                        auto& pixel = motionOverlay.at<cv::Vec3b>(y, x);
                        pixel[2] = std::min(255, pixel[2] + 150);  // Red highlight
                        pixel[1] = pixel[1] / 2;                    // Reduce green
                    }
                }
            }
        }

        // --- Compose final display ---
        cv::Mat display;
        switch (viewMode) {
            case 0: // Dual view
                cv::hconcat(motionOverlay, depthColored, display);
                break;
            case 1: // IR only (fullscreen night vision)
                display = motionOverlay;
                break;
            case 2: // Depth only
                display = depthColored;
                break;
            case 3: { // Motion detection focus
                cv::Mat motionVis;
                cv::cvtColor(motion.motionMask, motionVis, cv::COLOR_GRAY2BGR);
                cv::hconcat(motionOverlay, motionVis, display);
                break;
            }
        }

        // --- HUD overlay ---
        int dispW = display.cols;
        int dispH = display.rows;

        // Timestamp (top-left)
        cv::putText(display, getTimestamp(), cv::Point(10, 25),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(200, 200, 200), 1);

        // Mode & FPS (top-right)
        std::string modeText = std::string(viewModeNames[viewMode]) +
                               " | " + std::to_string(static_cast<int>(currentFps)) + " FPS";
        int baseline;
        cv::Size textSize = cv::getTextSize(modeText, cv::FONT_HERSHEY_SIMPLEX, 0.5, 1, &baseline);
        cv::putText(display, modeText, cv::Point(dispW - textSize.width - 10, 25),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(200, 200, 200), 1);

        // Depth range (bottom-left)
        std::string rangeText = "Range: " + std::to_string(minDepth) + "-" + std::to_string(maxDepth) + " mm";
        cv::putText(display, rangeText, cv::Point(10, dispH - 35),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(180, 180, 180), 1);

        // Motion status (bottom-left)
        if (motionDetect) {
            std::string motionText = "Motion: " + std::to_string(static_cast<int>(motion.motionRatio * 100)) +
                                     "% | Sensitivity: " + std::to_string(motion.threshold) + "mm" +
                                     " | Events: " + std::to_string(motionEventCount);
            cv::putText(display, motionText, cv::Point(10, dispH - 15),
                        cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(180, 180, 180), 1);
        }

        // Recording indicator
        if (recording) {
            cv::circle(display, cv::Point(dispW - 25, 50), 8, cv::Scalar(0, 0, 255), -1);
            cv::putText(display, "REC", cv::Point(dispW - 60, 55),
                        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 0, 255), 2);
        }

        // Motion alert flash
        if (alertFlashCounter > 0) {
            alertFlashCounter--;
            cv::Scalar borderColor(0, 0, 255);
            cv::rectangle(display, cv::Point(0, 0), cv::Point(dispW - 1, dispH - 1), borderColor, 3);
            cv::putText(display, "! MOTION DETECTED !", cv::Point(dispW / 2 - 120, 60),
                        cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
        }

        cv::imshow("Garden Night Vision", display);

        // Auto-save on motion
        if (motionTriggered && alertFlashCounter == 14) {
            std::string fn = saveDir + "/motion_" + getDateStr() + ".png";
            cv::imwrite(fn, display);
        }

        // Recording
        if (recording && videoWriter.isOpened()) {
            cv::Mat recFrame;
            if (display.cols != 1280 || display.rows != 480) {
                cv::resize(display, recFrame, cv::Size(1280, 480));
            } else {
                recFrame = display;
            }
            videoWriter.write(recFrame);
        }

        // --- Keyboard ---
        int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 27) {
            break;
        } else if (key == 's') {
            std::string fn = saveDir + "/snapshot_" + getDateStr() + ".png";
            cv::imwrite(fn, display);
            std::cout << "[" << getTimestamp() << "] Saved: " << fn << std::endl;
        } else if (key == 'r') {
            recording = !recording;
            if (recording) {
                std::string fn = saveDir + "/recording_" + getDateStr() + ".avi";
                videoWriter.open(fn, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 15.0,
                                 cv::Size(1280, 480));
                if (videoWriter.isOpened()) {
                    std::cout << "[" << getTimestamp() << "] Recording started: " << fn << std::endl;
                } else {
                    std::cerr << "Failed to open video writer." << std::endl;
                    recording = false;
                }
            } else {
                videoWriter.release();
                std::cout << "[" << getTimestamp() << "] Recording stopped." << std::endl;
            }
        } else if (key == 'd') {
            motionDetect = !motionDetect;
            std::cout << "[" << getTimestamp() << "] Motion detection: "
                      << (motionDetect ? "ON" : "OFF") << std::endl;
        } else if (key == '+' || key == '=') {
            motion.threshold = std::min(500, motion.threshold + 25);
            std::cout << "Motion sensitivity threshold: " << motion.threshold << " mm" << std::endl;
        } else if (key == '-') {
            motion.threshold = std::max(25, motion.threshold - 25);
            std::cout << "Motion sensitivity threshold: " << motion.threshold << " mm" << std::endl;
        } else if (key == 'v') {
            viewMode = (viewMode + 1) % numViewModes;
            std::cout << "View: " << viewModeNames[viewMode] << std::endl;
            if (viewMode == 0 || viewMode == 3) {
                cv::resizeWindow("Garden Night Vision", 1280, 480);
            } else {
                cv::resizeWindow("Garden Night Vision", 640, 480);
            }
        } else if (key == 'f') {
            fullscreen = !fullscreen;
            cv::setWindowProperty("Garden Night Vision", cv::WND_PROP_FULLSCREEN,
                                  fullscreen ? cv::WINDOW_FULLSCREEN : cv::WINDOW_NORMAL);
        }
    }

    // Cleanup
    if (recording && videoWriter.isOpened()) videoWriter.release();
    depthStream.stop();
    depthStream.destroy();
    if (hasIR) {
        irStream.stop();
        irStream.destroy();
    }
    device.close();
    openni::OpenNI::shutdown();
    std::cout << "[" << getTimestamp() << "] Shutdown complete." << std::endl;

    return 0;
}
