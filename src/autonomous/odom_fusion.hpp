#pragma once

#include "robot.hpp"

#include <cstddef>
#include <cstdint>

// LemLib extension: fuses field-landmark observations into chassis odometry.
// This module has no AI Vision dependency. Sensor adapters submit measurements
// in robot-local coordinates.
namespace lemlib_ext::odom_fusion {

struct LandmarkObservation {
    std::uint8_t id = 0;
    float rightIn = 0.0F;
    float forwardIn = 0.0F;
    std::uint32_t timestampMs = 0;
};

struct Config {
    // Enable only after chassis pose uses the shared field coordinates:
    // origin at field center, +X right and +Y up from the audience.
    bool enabled = false;
    float positionWeight = 0.08F;
    float maxInnovationIn = 18.0F;
    float maxObservationRangeIn = 84.0F;
    float goalTagFaceOffsetIn = 2.81F;
    std::uint32_t minimumCorrectionIntervalMs = 100;
};

struct Status {
    bool enabled = false;
    bool lastMeasurementAccepted = false;
    std::uint8_t tagId = 0;
    float measuredX = 0.0F;
    float measuredY = 0.0F;
    float innovationIn = 0.0F;
    std::uint32_t lastCorrectionMs = 0;
};

void configure(const Config& config);
void submit(const LandmarkObservation* observations, std::size_t count);
Status getStatus();

// Weighted absolute-pose correction for other future landmark adapters.
bool correctAbsolutePose(const lemlib::Pose& measuredRobotPose,
                         float positionWeight,
                         float headingWeight = 0.0F);

}  // namespace lemlib_ext::odom_fusion
