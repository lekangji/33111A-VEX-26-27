#include "beta/odom_fusion.hpp"

#include "beta/field_coordinates.hpp"

#include <algorithm>
#include <cmath>

namespace lemlib_ext::odom_fusion {
namespace {

pros::Mutex stateMutex;
Config activeConfig;
Status currentStatus;
std::uint32_t lastProcessedTimestampMs = 0;

float wrapDegrees(float angle) {
    while (angle > 180.0F) angle -= 360.0F;
    while (angle < -180.0F) angle += 360.0F;
    return angle;
}

// Goals repeat one ID on four cardinal faces. Current odometry selects the
// visible face. Innovation gating rejects the wrong duplicate goal.
lemlib::Pose visibleTagFace(lemlib::Pose tag, const lemlib::Pose& odom, float faceOffsetIn) {
    const float dx = odom.x - tag.x;
    const float dy = odom.y - tag.y;

    if (std::fabs(dx) > std::fabs(dy)) {
        tag.x += dx >= 0.0F ? faceOffsetIn : -faceOffsetIn;
    } else {
        tag.y += dy >= 0.0F ? faceOffsetIn : -faceOffsetIn;
    }
    return tag;
}

}  // namespace

void configure(const Config& config) {
    if (!stateMutex.take(10)) return;

    activeConfig = config;
    activeConfig.positionWeight = std::clamp(activeConfig.positionWeight, 0.0F, 1.0F);
    activeConfig.maxInnovationIn = std::max(0.0F, activeConfig.maxInnovationIn);
    activeConfig.maxObservationRangeIn =
        std::max(0.0F, activeConfig.maxObservationRangeIn);
    activeConfig.goalTagFaceOffsetIn = std::max(0.0F, activeConfig.goalTagFaceOffsetIn);
    currentStatus = {};
    currentStatus.enabled = activeConfig.enabled;
    lastProcessedTimestampMs = 0;
    stateMutex.give();
}

void submit(const LandmarkObservation* observations, std::size_t count) {
    if (observations == nullptr || count == 0) return;

    Config config;
    Status priorStatus;
    std::uint32_t newestTimestamp = 0;
    for (std::size_t i = 0; i < count; ++i) {
        newestTimestamp = std::max(newestTimestamp, observations[i].timestampMs);
    }

    if (!stateMutex.take(10)) return;
    config = activeConfig;
    priorStatus = currentStatus;
    if (!config.enabled || newestTimestamp == lastProcessedTimestampMs) {
        stateMutex.give();
        return;
    }
    lastProcessedTimestampMs = newestTimestamp;
    stateMutex.give();

    const std::uint32_t now = pros::millis();
    if (now - priorStatus.lastCorrectionMs < config.minimumCorrectionIntervalMs) return;

    const lemlib::Pose odom = robot.chassis.getPose();
    bool accepted = false;
    float bestInnovation = config.maxInnovationIn + 1.0F;
    float bestX = 0.0F;
    float bestY = 0.0F;
    std::uint8_t bestId = 0;

    for (std::size_t observationIndex = 0; observationIndex < count; ++observationIndex) {
        const LandmarkObservation& observation = observations[observationIndex];
        const float range = std::hypot(observation.rightIn, observation.forwardIn);
        if (!std::isfinite(range) || range <= 0.0F ||
            range > config.maxObservationRangeIn) {
            continue;
        }

        const auto robotToTag = lemlib::Pose(observation.rightIn, observation.forwardIn)
                                    .rotate(-lemlib::degToRad(odom.theta));

        for (const auto& [tagId, x, y] : field::TAG_ANCHORS) {
            if (tagId != observation.id) continue;

            const auto tag = visibleTagFace({x, y}, odom, config.goalTagFaceOffsetIn);
            const auto candidate = tag - robotToTag;
            const float innovation = candidate.distance(odom);

            if (innovation <= config.maxInnovationIn && innovation < bestInnovation) {
                accepted = true;
                bestInnovation = innovation;
                bestX = candidate.x;
                bestY = candidate.y;
                bestId = observation.id;
            }
        }
    }

    Status nextStatus;
    nextStatus.enabled = config.enabled;
    nextStatus.lastMeasurementAccepted = accepted;
    nextStatus.tagId = bestId;
    nextStatus.measuredX = bestX;
    nextStatus.measuredY = bestY;
    nextStatus.innovationIn = accepted ? bestInnovation : 0.0F;
    nextStatus.lastCorrectionMs = priorStatus.lastCorrectionMs;

    if (accepted && correctAbsolutePose({bestX, bestY, odom.theta},
                                        config.positionWeight)) {
        nextStatus.lastCorrectionMs = now;
    }

    if (stateMutex.take(10)) {
        currentStatus = nextStatus;
        stateMutex.give();
    }
}

Status getStatus() {
    Status copy;
    if (stateMutex.take(10)) {
        copy = currentStatus;
        stateMutex.give();
    }
    return copy;
}

bool correctAbsolutePose(const lemlib::Pose& measuredRobotPose,
                         float positionWeight,
                         float headingWeight) {
    if (!std::isfinite(measuredRobotPose.x) || !std::isfinite(measuredRobotPose.y) ||
        !std::isfinite(measuredRobotPose.theta) || positionWeight < 0.0F ||
        positionWeight > 1.0F || headingWeight < 0.0F || headingWeight > 1.0F) {
        return false;
    }

    const lemlib::Pose odom = robot.chassis.getPose();
    const float x = odom.x + (measuredRobotPose.x - odom.x) * positionWeight;
    const float y = odom.y + (measuredRobotPose.y - odom.y) * positionWeight;
    const float headingError = wrapDegrees(measuredRobotPose.theta - odom.theta);
    const float heading = wrapDegrees(odom.theta + headingError * headingWeight);
    robot.chassis.setPose(x, y, heading);
    return true;
}

}  // namespace lemlib_ext::odom_fusion
