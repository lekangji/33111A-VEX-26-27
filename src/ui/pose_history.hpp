#pragma once

#include "beta/field_coordinates.hpp"
#include "lemlib/pose.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace brain_ui {

using field::FIELD_HALF_IN;

struct PoseSample {
    std::uint32_t timestampMs = 0;
    lemlib::Pose pose{0, 0, 0};
};

inline bool insideField(const lemlib::Pose& pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) &&
           std::isfinite(pose.theta) &&
           std::fabs(pose.x) <= FIELD_HALF_IN && std::fabs(pose.y) <= FIELD_HALF_IN;
}

inline std::pair<float, float> projectToField(float x, float y, float pixels) {
    return {(x + FIELD_HALF_IN) * pixels / (2 * FIELD_HALF_IN),
            (FIELD_HALF_IN - y) * pixels / (2 * FIELD_HALF_IN)};
}

inline std::pair<float, float> headingVector(float degrees) {
    const float radians = degrees * 0.017453292519943295F;
    return {std::sin(radians), -std::cos(radians)};
}

class PoseHistory {
  public:
    static constexpr std::size_t CAPACITY = 241;
    static constexpr std::uint32_t INTERVAL_MS = 500;
    static constexpr std::uint32_t DURATION_MS = 120000;

    bool append(const PoseSample& sample) {
        const auto& pose = sample.pose;
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta))
            return false;
        if (count_ && sample.timestampMs - at(count_ - 1).timestampMs < INTERVAL_MS)
            return false;
        samples_[next_] = sample;
        next_ = (next_ + 1) % CAPACITY;
        if (count_ < CAPACITY) ++count_;
        while (count_ > 1 && sample.timestampMs - at(0).timestampMs > DURATION_MS) --count_;
        return true;
    }

    std::size_t size() const { return count_; }
    const PoseSample& at(std::size_t index) const {
        return samples_[(next_ + CAPACITY - count_ + index) % CAPACITY];
    }

  private:
    std::array<PoseSample, CAPACITY> samples_{};
    std::size_t next_ = 0;
    std::size_t count_ = 0;
};

}  // namespace brain_ui
