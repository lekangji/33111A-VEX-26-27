#pragma once

#include "robot.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace robotvision {

constexpr std::uint8_t SENSOR_PORT = 21;
constexpr int IMAGE_WIDTH = 320;
constexpr int IMAGE_HEIGHT = 240;
constexpr std::size_t MAX_DETECTIONS = AIVISION_MAX_OBJECT_COUNT;

// IDs supplied by the 2026-2027 V5RC Override model. The sensor must be
// configured with that model in the VEX AI Vision Utility before PROS runs.
enum class OverrideObject : std::uint8_t {
    RED_BLUE_PIN = 0,
    BLUE_YELLOW_PIN = 1,
    RED_YELLOW_PIN = 2,
    YELLOW_PIN = 3,
    CUP = 4
};

struct Detection {
    bool valid = false;
    pros::AivisionDetectType type = pros::AivisionDetectType::object;
    std::uint8_t id = 0;
    std::uint16_t x = 0;
    std::uint16_t y = 0;
    std::uint16_t width = 0;
    std::uint16_t height = 0;
    std::uint16_t score = 0;
    std::uint32_t timestampMs = 0;
    // Clockwise from the image's top-left corner. Used only for AprilTags.
    std::array<std::int16_t, 4> tagX{};
    std::array<std::int16_t, 4> tagY{};

    int centerX() const { return static_cast<int>(x) + static_cast<int>(width) / 2; }
    int centerY() const { return static_cast<int>(y) + static_cast<int>(height) / 2; }
    std::uint32_t area() const { return static_cast<std::uint32_t>(width) * height; }
    double normalizedHorizontalError() const {
        return (static_cast<double>(centerX()) - IMAGE_WIDTH / 2.0) / (IMAGE_WIDTH / 2.0);
    }
};

struct Snapshot {
    bool connected = false;
    std::uint32_t timestampMs = 0;
    std::size_t count = 0;
    std::array<Detection, MAX_DETECTIONS> detections{};
};

struct AprilTagCalibration {
    // Camera location relative to LemLib's tracking center. Positive forward
    // points along robot heading; positive right points toward robot right.
    float cameraForwardOffsetIn = 0.0F;
    float cameraRightOffsetIn = 0.0F;

    // VEX publishes 74-degree horizontal FOV, giving 212.3 px. Hardware
    // revisions may need calibration near 190 or 222 px.
    float focalLengthXPixels = 212.3F;
    float tagSizeIn = 0.708661F;  // 18 mm detected black-square width
    float maxRangeIn = 84.0F;
};

extern pros::AIVision sensor;

// Configures Override object detection and starts the background reader.
void initialize();

// Returns a thread-safe copy of the most recent sensor results.
Snapshot getSnapshot();

// Finds the largest current detection for an Override model class.
Detection getLargest(OverrideObject object);

// AprilTags start enabled. This controls their sensor pipeline only.
bool setAprilTagDetection(bool enabled);

// Sets camera intrinsics and camera-to-tracking-center offset.
void configureAprilTags(const AprilTagCalibration& calibration);

const char* objectName(OverrideObject object);

}  // namespace robotvision
