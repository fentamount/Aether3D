#include "aether/ui/ThumbZone.hpp"
#include <algorithm>
#include <stdexcept>
namespace aether::ui {
RadialPlacement thumbFriendlyPlacement(glm::vec2 v, bool right, float inset, float radius) {
    if (v.x<=0 || v.y<=0 || inset<0 || radius<=0) throw std::invalid_argument("invalid radial menu geometry");
    const float x=right?v.x-inset-radius:v.x*0.5f;
    const float y=v.y-inset-radius;
    return {{std::clamp(x,radius+inset,v.x-radius-inset),std::clamp(y,radius+inset,v.y-radius-inset)},radius,right?Corner::BottomRight:Corner::BottomLeft};
}
}
