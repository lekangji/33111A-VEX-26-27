#include "autonomous/ai_vision.hpp"
#include "autonomous/odom_fusion.hpp"

#include <algorithm>
#include <cmath>

namespace robotvision {
namespace {

constexpr std::uint32_t POLL_INTERVAL_MS = 40;

pros::Mutex snapshotMutex;
Snapshot latestSnapshot;
pros::Task* visionTask = nullptr;
AprilTagCalibration tagCalibration;

Detection convertObject(const pros::AIVision::Object& object, std::uint32_t timestamp) {
    Detection result;
    result.valid = true;
    result.id = object.id;
    result.timestampMs = timestamp;

    if (pros::AIVision::is_type(object, pros::AivisionDetectType::object)) {
        result.type = pros::AivisionDetectType::object;
        result.x = object.object.element.xoffset;
        result.y = object.object.element.yoffset;
        result.width = object.object.element.width;
        result.height = object.object.element.height;
        result.score = object.object.element.score;
    } else if (pros::AIVision::is_type(object, pros::AivisionDetectType::tag)) {
        result.type = pros::AivisionDetectType::tag;
        const auto& tag = object.object.tag;
        result.tagX = {tag.x0, tag.x1, tag.x2, tag.x3};
        result.tagY = {tag.y0, tag.y1, tag.y2, tag.y3};
        const int minX = std::min({static_cast<int>(tag.x0), static_cast<int>(tag.x1),
                                   static_cast<int>(tag.x2), static_cast<int>(tag.x3)});
        const int maxX = std::max({static_cast<int>(tag.x0), static_cast<int>(tag.x1),
                                   static_cast<int>(tag.x2), static_cast<int>(tag.x3)});
        const int minY = std::min({static_cast<int>(tag.y0), static_cast<int>(tag.y1),
                                   static_cast<int>(tag.y2), static_cast<int>(tag.y3)});
        const int maxY = std::max({static_cast<int>(tag.y0), static_cast<int>(tag.y1),
                                   static_cast<int>(tag.y2), static_cast<int>(tag.y3)});
        result.x = static_cast<std::uint16_t>(std::max(0, minX));
        result.y = static_cast<std::uint16_t>(std::max(0, minY));
        result.width = static_cast<std::uint16_t>(std::max(0, maxX - minX));
        result.height = static_cast<std::uint16_t>(std::max(0, maxY - minY));
    } else if (pros::AIVision::is_type(object, pros::AivisionDetectType::color) ||
               pros::AIVision::is_type(object, pros::AivisionDetectType::code)) {
        result.type = pros::AIVision::is_type(object, pros::AivisionDetectType::code)
                          ? pros::AivisionDetectType::code
                          : pros::AivisionDetectType::color;
        result.x = object.object.color.xoffset;
        result.y = object.object.color.yoffset;
        result.width = object.object.color.width;
        result.height = object.object.color.height;
    } else {
        result.valid = false;
    }

    return result;
}

float edgeLength(const Detection& tag, int first, int second) {
    const float dx = static_cast<float>(tag.tagX[second] - tag.tagX[first]);
    const float dy = static_cast<float>(tag.tagY[second] - tag.tagY[first]);
    return std::sqrt(dx * dx + dy * dy);
}

bool makeLandmarkObservation(
    const Detection& tag,
    const AprilTagCalibration& calibration,
    lemlib_ext::odom_fusion::LandmarkObservation& observation) {
    const float pixelSize = (edgeLength(tag, 0, 1) + edgeLength(tag, 1, 2) +
                             edgeLength(tag, 2, 3) + edgeLength(tag, 3, 0)) /
                            4.0F;
    if (pixelSize < 5.0F || calibration.focalLengthXPixels <= 0.0F ||
        calibration.tagSizeIn <= 0.0F) {
        return false;
    }

    const float forward = calibration.focalLengthXPixels * calibration.tagSizeIn / pixelSize;
    const float centerX = (tag.tagX[0] + tag.tagX[1] + tag.tagX[2] + tag.tagX[3]) / 4.0F;
    const float right = (centerX - IMAGE_WIDTH / 2.0F) * forward /
                        calibration.focalLengthXPixels;
    if (!std::isfinite(forward) || !std::isfinite(right) || forward <= 0.0F ||
        forward > calibration.maxRangeIn) {
        return false;
    }

    observation.id = tag.id;
    observation.rightIn = right + calibration.cameraRightOffsetIn;
    observation.forwardIn = forward + calibration.cameraForwardOffsetIn;
    observation.timestampMs = tag.timestampMs;
    return true;
}

void updateTask(void*) {
    std::uint32_t nextUpdate = pros::millis();

    while (true) {
        Snapshot next;
        next.connected = sensor.is_installed();
        next.timestampMs = pros::millis();

        if (next.connected) {
            const auto objects = sensor.get_all_objects();
            for (const auto& object : objects) {
                if (next.count >= next.detections.size()) break;

                Detection detection = convertObject(object, next.timestampMs);
                if (detection.valid) next.detections[next.count++] = detection;
            }
        }

        AprilTagCalibration calibration;
        if (snapshotMutex.take(10)) {
            latestSnapshot = next;
            calibration = tagCalibration;
            snapshotMutex.give();
        }

        std::array<lemlib_ext::odom_fusion::LandmarkObservation, MAX_DETECTIONS>
            observations{};
        std::size_t observationCount = 0;
        for (std::size_t i = 0; i < next.count; ++i) {
            const Detection& detection = next.detections[i];
            if (detection.type != pros::AivisionDetectType::tag) continue;
            if (makeLandmarkObservation(detection, calibration,
                                        observations[observationCount])) {
                ++observationCount;
            }
        }
        lemlib_ext::odom_fusion::submit(observations.data(), observationCount);

        pros::Task::delay_until(&nextUpdate, POLL_INTERVAL_MS);
    }
}

}  // namespace

pros::AIVision sensor(SENSOR_PORT);

void initialize() {
    // Start from a known, low-overhead configuration. Color merging is a
    // separate flag and is not included in AivisionModeType::all.
    sensor.disable_detection_types(pros::AivisionModeType::all,
                                   pros::AivisionModeType::color_merge);
    sensor.enable_detection_types(pros::AivisionModeType::objects);
    sensor.set_tag_family(pros::AivisionTagFamily::tag_21H7, true);
    sensor.enable_detection_types(pros::AivisionModeType::tags);
    sensor.start_awb();

    if (visionTask == nullptr) {
        visionTask = new pros::Task(updateTask, nullptr, "AI Vision");
        if (visionTask != nullptr) visionTask->set_priority(5);
    }
}

Snapshot getSnapshot() {
    Snapshot copy;
    if (snapshotMutex.take(10)) {
        copy = latestSnapshot;
        snapshotMutex.give();
    }
    return copy;
}

Detection getLargest(OverrideObject object) {
    const Snapshot snapshot = getSnapshot();
    Detection largest;

    for (std::size_t i = 0; i < snapshot.count; ++i) {
        const Detection& candidate = snapshot.detections[i];
        if (candidate.type != pros::AivisionDetectType::object ||
            candidate.id != static_cast<std::uint8_t>(object)) {
            continue;
        }
        if (!largest.valid || candidate.area() > largest.area()) largest = candidate;
    }

    return largest;
}

bool setAprilTagDetection(bool enabled) {
    const int result = enabled
                           ? sensor.enable_detection_types(pros::AivisionModeType::tags)
                           : sensor.disable_detection_types(pros::AivisionModeType::tags);
    return result == PROS_SUCCESS;
}

void configureAprilTags(const AprilTagCalibration& calibration) {
    if (snapshotMutex.take(10)) {
        tagCalibration = calibration;
        snapshotMutex.give();
    }
}

const char* objectName(OverrideObject object) {
    switch (object) {
        case OverrideObject::RED_BLUE_PIN: return "Red/Blue Pin";
        case OverrideObject::BLUE_YELLOW_PIN: return "Blue/Yellow Pin";
        case OverrideObject::RED_YELLOW_PIN: return "Red/Yellow Pin";
        case OverrideObject::YELLOW_PIN: return "Yellow Pin";
        case OverrideObject::CUP: return "Cup";
        default: return "Unknown";
    }
}

}  // namespace robotvision
