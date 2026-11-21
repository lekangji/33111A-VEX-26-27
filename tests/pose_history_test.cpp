#include "ui/pose_history.hpp"

#include <cassert>
#include <cmath>
#include <limits>

int main() {
    using namespace brain_ui;
    const auto close = [](float a, float b) { return std::fabs(a - b) < 0.001F; };
    const auto center = projectToField(0, 0, 176);
    assert(close(center.first, 88) && close(center.second, 88));
    const auto topLeft = projectToField(-FIELD_HALF_IN, FIELD_HALF_IN, 176);
    assert(close(topLeft.first, 0) && close(topLeft.second, 0));
    const auto bottomRight = projectToField(FIELD_HALF_IN, -FIELD_HALF_IN, 176);
    assert(close(bottomRight.first, 176) && close(bottomRight.second, 176));
    assert(close(headingVector(0).first, 0) && close(headingVector(0).second, -1));
    assert(close(headingVector(90).first, 1) && close(headingVector(90).second, 0));
    assert(close(headingVector(180).second, 1));
    assert(insideField({-70.2F, -70.2F, 0}));
    assert(!insideField({-70.3F, 0, 0}));
    assert(!insideField({0, std::numeric_limits<float>::quiet_NaN(), 0}));

    const auto [midfieldId, midfieldX, midfieldY] = field::TAG_ANCHORS[0];
    assert(midfieldId == 0 && close(midfieldX, 0) && close(midfieldY, 0));
    const auto [upperLeftId, upperLeftX, upperLeftY] = field::TAG_ANCHORS[1];
    assert(upperLeftId == 1 && close(upperLeftX, -47.09F) && close(upperLeftY, 23.55F));

    PoseHistory history;
    assert(history.size() == 0);
    assert(history.append({0, {0, 0, 0}}));
    assert(!history.append({499, {1, 1, 90}}));
    assert(history.append({500, {-12, -24, 90}}));
    assert(history.at(1).pose.x == -12 && history.at(1).pose.y == -24);
    assert(!history.append({1000, {std::numeric_limits<float>::infinity(), 0, 0}}));
    for (std::uint32_t time = 1000; time <= 150000; time += 500)
        assert(history.append({time, {static_cast<float>(time), 0, 0}}));
    assert(history.size() == PoseHistory::CAPACITY);
    assert(history.at(0).timestampMs == 30000);
    assert(history.at(history.size() - 1).timestampMs == 150000);
    assert(history.append({300000, {0, 0, 0}}));
    assert(history.size() == 1);

    PoseHistory rollover;
    assert(rollover.append({0xffffff00U, {0, 0, 0}}));
    assert(!rollover.append({0x00000010U, {0, 0, 0}}));
    assert(rollover.append({0x00000100U, {0, 0, 0}}));
    assert(rollover.size() == 2);
}
