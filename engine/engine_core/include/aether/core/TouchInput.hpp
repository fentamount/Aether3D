#pragma once
#include <array>
#include <cstdint>
#include <optional>

namespace aether::core {
enum class Gesture : uint8_t { None, Orbit, Select, Pan, PinchZoom, Roll, Undo, Redo, Stylus };
struct Pointer { int32_t id{-1}; float x{0}, y{0}, pressure{0}, tiltX{0}, tiltY{0}; bool stylus{false}; };
struct InputFrame { Gesture gesture{Gesture::None}; std::array<Pointer, 10> pointers{}; uint32_t count{0}; float scaleDelta{1.0f}; float rollDelta{0.0f}; };

class TouchInput final {
public:
    InputFrame update(const Pointer* pointers, uint32_t count, bool ended);
    void reset() noexcept;
private:
    std::array<Pointer, 10> previous_{};
    uint32_t previousCount_{0};
    float previousDistance_{0};
    float previousAngle_{0};
    bool threeFingerArmed_{false};
};
}
