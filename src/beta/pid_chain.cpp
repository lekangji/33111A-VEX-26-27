#include "beta/pid_chain.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>

#include "robot.hpp"

extern pros::Rotation horizontalEncoder;
extern lemlib::ControllerSettings lateralController, angularController;

namespace pid_test::chain {
namespace {

constexpr int timeoutMs = 2500;
constexpr int startGraceMs = 200;
constexpr int observeMs = 400;
constexpr int settleHoldMs = 150;
constexpr int maxSpeed = 70;
constexpr int logIntervalMs = 30;
constexpr float radiansPerDegree = std::numbers::pi_v<float> / 180.0F;
constexpr float missing = std::numeric_limits<float>::quiet_NaN();

enum class Move { FORWARD, REVERSE, TURN };

struct Leg {
    const char* name;
    Move move;
    float right;
    float forward;
    float heading;
    int minSpeed = 0;
    float earlyExit = 0.0F;
};

// Positions are inches in the starting frame. Headings are clockwise degrees from its +Y axis.
constexpr std::array<Leg, legCount> route{{
    {"blend_24", Move::FORWARD, 0, 24, 0, 35, 4},
    {"stop_48", Move::FORWARD, 0, 48, 0},
    {"right_90", Move::TURN, 0, 48, 90, 20, 6},
    {"forward_24", Move::FORWARD, 24, 48, 90},
    {"reverse_24", Move::REVERSE, 0, 48, 90},
    {"left_90", Move::TURN, 0, 48, 0},
}};

struct LocalPose {
    float right;
    float forward;
    float heading;
};

struct MotorData {
    float rpm = 0;
    float mv = 0;
    float ma = 0;
};

struct Sample {
    int ms;
    bool moving;
    LocalPose pose;
    float imuDelta;
    float trackerDelta;
    float batteryMv;
    MotorData left;
    MotorData right;
};

struct LegTrace {
    LocalPose origin{};
    int startedMs = 0;
    int begin = 0;
    int exit = -1;
    bool sawMotion = false;
};

lemlib::Pose origin{0, 0, 0};
float sinHeading, cosHeading;
float imuOrigin, trackerOrigin;
std::uint32_t startedAt;
unsigned run, step;
std::array<LegTrace, legCount> legs;
std::array<Sample, 900> samples;  // Six 2.5 s legs plus a 400 ms tail at a nominal 20 ms per sample.
int sampleCount;
const char* endReason;
std::atomic<bool> writing{false};

int elapsed() {
    return static_cast<int>(pros::millis() - startedAt);
}

float sensorValue(double value) {
    return std::isfinite(value) && value != PROS_ERR ? static_cast<float>(value) : missing;
}

MotorData readMotors(const pros::MotorGroup& motors) {
    MotorData data;
    const auto count = motors.size();
    if (count == 0) return {missing, missing, missing};
    for (std::uint8_t i = 0; i < count; ++i) {
        data.rpm += sensorValue(motors.get_actual_velocity(i));
        data.mv += sensorValue(motors.get_voltage(i));
        data.ma += sensorValue(motors.get_current_draw(i));
    }
    data.rpm /= count;
    data.mv /= count;
    return data;
}

LocalPose localPose() {
    const auto pose = robot.chassis.getPose();
    const float dx = pose.x - origin.x;
    const float dy = pose.y - origin.y;
    return {dx * cosHeading - dy * sinHeading, dx * sinHeading + dy * cosHeading,
            std::remainder(pose.theta - origin.theta, 360.0F)};
}

void startLeg() {
    const auto& leg = route[step];
    auto& trace = legs[step];
    trace.origin = localPose();
    trace.begin = sampleCount;
    trace.startedMs = elapsed();
    if (leg.move == Move::TURN) {
        robot.chassis.turnToHeading(origin.theta + leg.heading, timeoutMs,
                              {.maxSpeed = maxSpeed, .minSpeed = leg.minSpeed, .earlyExitRange = leg.earlyExit});
    } else {
        robot.chassis.moveToPoint(origin.x + leg.right * cosHeading + leg.forward * sinHeading,
                            origin.y - leg.right * sinHeading + leg.forward * cosHeading, timeoutMs,
                            {.forwards = leg.move == Move::FORWARD, .maxSpeed = maxSpeed,
                             .minSpeed = static_cast<float>(leg.minSpeed), .earlyExitRange = leg.earlyExit});
    }
    trace.sawMotion = robot.chassis.isInMotion();
}

void paceLog() {
    std::fflush(stdout);
    pros::delay(logIntervalMs);
}

void printGains(const char* name, const lemlib::ControllerSettings& gains) {
    std::printf("PIDCHAIN_GAINS run=%u controller=%s kp=%.3f ki=%.3f kd=%.3f windup=%.2f "
                "slew=%.2f small_error=%.2f small_ms=%.0f large_error=%.2f large_ms=%.0f\n",
                run, name, gains.kP, gains.kI, gains.kD, gains.windupRange, gains.slew,
                gains.smallError, gains.smallErrorTimeout, gains.largeError, gains.largeErrorTimeout);
    paceLog();
}

void printLeg(unsigned index, int end) {
    const auto& leg = route[index];
    const auto& trace = legs[index];
    const bool turning = leg.move == Move::TURN;
    const float direction = leg.move == Move::REVERSE ? -1.0F : 1.0F;
    const float alongRight = direction * std::sin(leg.heading * radiansPerDegree);
    const float alongForward = direction * std::cos(leg.heading * radiansPerDegree);
    const float turnDirection = std::remainder(leg.heading - trace.origin.heading, 360.0F) < 0 ? -1.0F : 1.0F;
    const float tolerance = turning ? 1.5F : 0.75F;
    float overshoot = 0, peakCrossTrack = 0, peakSpeed = 0, peakYawRate = 0;
    float exitError = missing, finalError = missing;
    int firstInBand = -1, inBandSince = -1, motionMs = -1;
    const Sample* lastMoving = nullptr;

    std::printf("PIDCHAIN_LEG run=%u leg=%u name=%s start_ms=%d right_in=%.1f forward_in=%.1f heading_deg=%.1f "
                "min_speed=%d early_exit=%.1f\n", run, index + 1, leg.name, trace.startedMs,
                leg.right, leg.forward, leg.heading, leg.minSpeed, leg.earlyExit);
    paceLog();
    for (int i = trace.begin; i < end; ++i) {
        const auto& sample = samples[i];
        const auto& pose = sample.pose;
        const int ms = sample.ms - trace.startedMs;
        const float dx = pose.right - leg.right;
        const float dy = pose.forward - leg.forward;
        const float along = dx * alongRight + dy * alongForward;
        const float cross = dx * alongForward - dy * alongRight;
        const float headingError = std::remainder(pose.heading - leg.heading, 360.0F);
        const float error = turning ? headingError : along;
        const auto& previous = samples[i > 0 ? i - 1 : i];
        const int dt = sample.ms - previous.ms;
        const float speed = dt > 0 ? 1000 * std::hypot(pose.right - previous.pose.right,
                                                      pose.forward - previous.pose.forward) / dt : 0;
        const float yaw = dt > 0 ? 1000 * std::remainder(pose.heading - previous.pose.heading, 360.0F) / dt : 0;

        overshoot = std::max(overshoot, turning ? turnDirection * error : error);
        if (!turning) peakCrossTrack = std::max(peakCrossTrack, std::abs(cross));
        peakSpeed = std::max(peakSpeed, speed);
        peakYawRate = std::max(peakYawRate, std::abs(yaw));
        finalError = error;
        if (std::abs(error) > tolerance) {
            inBandSince = -1;
        } else if (inBandSince < 0) {
            inBandSince = ms;
            if (firstInBand < 0) firstInBand = ms;
        }
        if (sample.moving) lastMoving = &sample;
        if (i == trace.exit) {
            exitError = error;
            motionMs = ms;
        }
    }
    const auto& last = samples[end - 1];
    const int settleMs = inBandSince >= 0 && last.ms - trace.startedMs - inBandSince >= settleHoldMs ? inBandSince : -1;
    const int dispatchGap = index < step ? legs[index + 1].startedMs - samples[trace.exit].ms : -1;
    const float turnDrift = turning ? std::hypot(last.pose.right - trace.origin.right,
                                                last.pose.forward - trace.origin.forward) : missing;
    std::printf("PIDCHAIN_RESULT run=%u leg=%u name=%s units=%s motion_ms=%d near_timeout=%d dispatch_gap_ms=%d "
                "exit_error=%+.2f last_error=%+.2f overshoot=%.2f first_in_band_ms=%d settle_ms=%d tolerance=%.2f "
                "peak_cross_track_in=%.2f turn_drift_in=%.2f peak_speed_ips=%.2f peak_yaw_dps=%.2f "
                "last_active_ms=%d last_left_rpm=%.1f last_right_rpm=%.1f\n",
                run, index + 1, leg.name, turning ? "deg" : "in", motionMs, motionMs >= timeoutMs - LOOP_DELAY,
                dispatchGap, exitError, finalError, overshoot, firstInBand, settleMs, tolerance,
                turning ? missing : peakCrossTrack, turnDrift, peakSpeed, peakYawRate,
                lastMoving ? lastMoving->ms - trace.startedMs : -1,
                lastMoving ? lastMoving->left.rpm : missing, lastMoving ? lastMoving->right.rpm : missing);
    paceLog();
}

void printTrace() {
    std::printf("PIDT_COLUMNS,leg,sample,t_ms,moving,right_in,forward_in,heading_deg,left_rpm,right_rpm,"
                "left_mv,right_mv,left_ma,right_ma,battery_mv,imu_delta_deg,tracker_delta_cdeg\n");
    paceLog();
    unsigned index = 0;
    for (int i = 0; i < sampleCount; ++i) {
        if (index < step && i == legs[index + 1].begin) ++index;
        const auto& sample = samples[i];
        std::printf("PIDT,%u,%d,%d,%d,%.3f,%.3f,%.3f,%.1f,%.1f,%.0f,%.0f,%.0f,%.0f,%.0f,%.3f,%.0f\n",
                    index + 1, i + 1, sample.ms, static_cast<int>(sample.moving), sample.pose.right,
                    sample.pose.forward, sample.pose.heading, sample.left.rpm, sample.right.rpm,
                    sample.left.mv, sample.right.mv, sample.left.ma, sample.right.ma, sample.batteryMv,
                    sample.imuDelta, sample.trackerDelta);
        paceLog();
    }
}

void exportTrace(void*) {
    std::printf("PIDCHAIN_BEGIN run=%u samples=%d status=%s max_speed=%d timeout_ms=%d settle_hold_ms=%d\n",
                run, sampleCount, endReason, maxSpeed, timeoutMs, settleHoldMs);
    paceLog();
    printGains("lateral", lateralController);
    printGains("angular", angularController);
    for (unsigned i = 0; i <= step; ++i) {
        const int end = i < step ? legs[i + 1].begin : sampleCount;
        if (end > legs[i].begin) printLeg(i, end);
    }
    printTrace();
    std::printf("PIDCHAIN_END run=%u\n", run);
    std::fflush(stdout);
    writing.store(false);
}

Status finish(const char* reason) {
    if (reason) {
        robot.chassis.cancelAllMotions();
        robot.chassis.tank(0, 0, true);
    }
    endReason = reason ? reason : "complete";
    writing.store(true);
    if (!pros::c::task_create(exportTrace, nullptr, TASK_PRIORITY_MIN + 1, TASK_STACK_DEPTH_DEFAULT, "PID Trace")) {
        exportTrace(nullptr);
    }
    return reason ? Status::CANCELED : Status::COMPLETE;
}

} // namespace

bool exporting() {
    return writing.load();
}

void start(unsigned runNumber) {
    run = runNumber;
    step = 0;
    legs = {};
    origin = robot.chassis.getPose();
    sinHeading = std::sin(origin.theta * radiansPerDegree);
    cosHeading = std::cos(origin.theta * radiansPerDegree);
    imuOrigin = sensorValue(inertial.get_rotation());
    trackerOrigin = sensorValue(horizontalEncoder.get_position());
    startedAt = pros::millis();
    sampleCount = 0;
    startLeg();
}

Status update(const char* cancelReason) {
    if (cancelReason) return finish(cancelReason);
    if (sampleCount == static_cast<int>(samples.size())) return finish("trace_buffer_full");

    auto& trace = legs[step];
    const int ms = elapsed();
    const bool moving = robot.chassis.isInMotion();
    samples[sampleCount++] = {ms, moving, localPose(), sensorValue(inertial.get_rotation()) - imuOrigin,
                              sensorValue(horizontalEncoder.get_position()) - trackerOrigin,
                              sensorValue(pros::battery::get_voltage()), readMotors(robot.leftMotors), readMotors(robot.rightMotors)};
    trace.sawMotion |= moving;
    if (!trace.sawMotion && ms - trace.startedMs >= startGraceMs) return finish("motion_did_not_start");
    if (moving && ms - trace.startedMs >= timeoutMs + observeMs) return finish("motion_did_not_end");

    if (!moving && trace.sawMotion && trace.exit < 0) {
        trace.exit = sampleCount - 1;
        if (step + 1 < route.size()) {
            ++step;
            startLeg();
            return Status::RUNNING;
        }
    }
    if (trace.exit >= 0 && ms - samples[trace.exit].ms >= observeMs) return finish(nullptr);
    return Status::RUNNING;
}

unsigned legNumber() {
    return step + 1;
}

} // namespace pid_test::chain
