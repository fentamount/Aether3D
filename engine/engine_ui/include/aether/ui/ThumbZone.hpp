#pragma once
#include <glm/vec2.hpp>
namespace aether::ui {
enum class Corner { TopLeft, TopRight, BottomLeft, BottomRight };
struct RadialPlacement { glm::vec2 center; float radius; Corner corner; };
RadialPlacement thumbFriendlyPlacement(glm::vec2 viewport, bool rightHanded, float safeInset, float radius);
}
