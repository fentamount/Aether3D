#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "aether/scene/ViewportCamera.hpp"
#include "aether/scene/SceneGraph.hpp"

namespace aether::scene {

enum class GizmoMode { Translate, Rotate, Scale };
enum class GizmoSpace { World, Local };
enum class GizmoAxis { None, X, Y, Z, XY, YZ, XZ };

struct GizmoStyle {
    float screenSizeRatio = 0.18f;
    float hitTolerancePx = 24.0f;
    float planeHandleMin = 0.25f;
    float planeHandleMax = 0.55f;
    float snapTranslate = 0.0f;
    float snapRotateRadians = 0.0f;
    float snapScale = 0.0f;
};

class TransformGizmo {
public:
    GizmoStyle style{};

    float computeWorldRadius(const OrbitCamera& camera, const glm::vec3& pivotWorldPos) const;
    GizmoAxis hitTest(const OrbitCamera& camera, const glm::vec3& pivotWorldPos,
                      const Quat& targetWorldRot, GizmoMode mode, GizmoSpace space,
                      float screenX, float screenY) const;
    bool beginDrag(const OrbitCamera& camera, NodeHandle node, const Transform& initialLocal,
                   const glm::mat4& parentWorldMatrix, GizmoMode mode, GizmoSpace space,
                   float screenX, float screenY, GizmoAxis forcedAxis = GizmoAxis::None);
    Transform updateDrag(const OrbitCamera& camera, float screenX, float screenY) const;
    void endDrag();
    bool isDragging() const;
    GizmoAxis activeAxis() const;
    NodeHandle activeNode() const;
    const Transform& initialLocalTransform() const;

private:
    bool dragging_ = false;
    NodeHandle activeNode_{};
    GizmoAxis activeAxis_ = GizmoAxis::None;
    GizmoMode mode_ = GizmoMode::Translate;
    GizmoSpace space_ = GizmoSpace::World;
    Transform initialLocal_{};
    glm::mat4 parentWorld_{1.0f};
    glm::mat4 inverseParent_{1.0f};
    glm::vec3 pivotWorld_{0.0f};
    glm::vec3 axisWorld_{1.0f, 0.0f, 0.0f};
    glm::vec3 planeNormal_{0.0f, 0.0f, 1.0f};
    glm::vec3 dragStartWorld_{0.0f};
    glm::vec3 rotateStartVector_{1.0f, 0.0f, 0.0f};
    float startAxisParameter_ = 0.0f;
    float worldRadius_ = 1.0f;
    bool startValid_ = false;
};

}  // namespace aether::scene
