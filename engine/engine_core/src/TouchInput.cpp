#include "aether/core/TouchInput.hpp"
#include <algorithm>
#include <cmath>

namespace aether::core {
namespace {
float distance(const Pointer& a, const Pointer& b) { return std::hypot(a.x-b.x, a.y-b.y); }
float angle(const Pointer& a, const Pointer& b) { return std::atan2(b.y-a.y, b.x-a.x); }
}
InputFrame TouchInput::update(const Pointer* p, uint32_t count, bool ended) {
    InputFrame out{};
    count = std::min<uint32_t>(count, 10);
    out.count = count;
    for (uint32_t i=0; i<count; ++i) out.pointers[i] = p[i];
    if (count == 1) out.gesture = p[0].stylus ? Gesture::Stylus : (previousCount_ == 0 ? Gesture::Select : Gesture::Orbit);
    if (count == 2) {
        const float d = distance(p[0], p[1]);
        const float a = angle(p[0], p[1]);
        if (previousCount_ == 2) {
            out.scaleDelta = previousDistance_ > 0.001f ? d / previousDistance_ : 1.0f;
            float da = a - previousAngle_;
            while (da > 3.14159265f) da -= 6.2831853f;
            while (da < -3.14159265f) da += 6.2831853f;
            out.rollDelta = da;
            out.gesture = std::abs(da) > 0.015f ? Gesture::Roll : (std::abs(out.scaleDelta-1.0f) > 0.008f ? Gesture::PinchZoom : Gesture::Pan);
        } else out.gesture = Gesture::Pan;
        previousDistance_ = d; previousAngle_ = a;
    } else if (count == 3) {
        if (previousCount_ == 3 && ended) out.gesture = Gesture::Undo;
        else { out.gesture = Gesture::Pan; threeFingerArmed_ = true; }
    } else if (count == 0 && previousCount_ == 3 && threeFingerArmed_) {
        out.gesture = Gesture::Undo;
        threeFingerArmed_ = false;
    }
    previousCount_ = count;
    for (uint32_t i=0; i<count; ++i) previous_[i] = p[i];
    if (count == 0) previousDistance_ = 0;
    return out;
}
void TouchInput::reset() noexcept { previousCount_=0; previousDistance_=0; previousAngle_=0; threeFingerArmed_=false; }
}
