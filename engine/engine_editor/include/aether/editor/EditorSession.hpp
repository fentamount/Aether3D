#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "aether/core/TouchInput.hpp"
#include "aether/editor/EditModeSelection.hpp"
#include "aether/editor/PrimitiveFactory.hpp"
#include "aether/editor/ViewportOverlayBuilder.hpp"
#include "aether/scene/CommandHistory.hpp"
#include "aether/scene/RenderSceneBridge.hpp"
#include "aether/scene/TransformGizmo.hpp"
#include "aether/ui/ThumbZone.hpp"

namespace aether::editor {

struct HudRect {
    std::uint32_t id = 0;
    float minX = 0.0f;
    float minY = 0.0f;
    float maxX = 0.0f;
    float maxY = 0.0f;
    bool enabled = true;
    bool contains(float x, float y) const;
};

enum class PointerAction { Down, Move, Up, Cancel };
struct PointerPoint { std::int32_t id = 0; float x = 0.0f; float y = 0.0f; };
struct PointerEvent {
    PointerAction action = PointerAction::Down;
    std::int32_t changedIndex = 0;
    std::vector<PointerPoint> pointers;
    double timestampSec = 0.0;
};

enum class GestureResult {
    Ignored, ConsumedByHud, CameraOrbit, CameraPanZoom, GizmoDrag, SelectionPick, EditPick
};

struct GridRenderParams {
    bool visible = true;
    float cellSize = 1.0f;
    float majorEvery = 5.0f;
    float fadeDistance = 60.0f;
};

struct HudSnapshot {
    InteractionMode mode = InteractionMode::Object;
    ToolMode tool = ToolMode::Translate;
    scene::GizmoSpace space = scene::GizmoSpace::World;
    SubElementMode subElement = SubElementMode::Face;
    bool canUndo = false;
    bool canRedo = false;
    std::string nextUndoLabel;
    std::string nextRedoLabel;
    std::uint32_t selectedNodeCount = 0;
    scene::NodeHandle activeNode{};
    std::uint32_t selectedEditElements = 0;
    std::uint32_t modifierErrorCount = 0;
    bool isGizmoDragging = false;
};

struct ViewportRenderPacket {
    scene::RenderFramePacket scenePacket;
    OverlayDrawList overlays;
    GridRenderParams grid;
    HudSnapshot hud;
};

class EditorSession {
public:
    explicit EditorSession(std::size_t maxUndoDepth = 100);

    void setViewportSize(std::uint32_t width, std::uint32_t height);
    void setHudRects(std::vector<HudRect> rects);
    void setInteractionMode(InteractionMode mode);
    void setToolMode(ToolMode tool);
    void setGizmoSpace(scene::GizmoSpace space);
    void setSubElementMode(SubElementMode sub);
    void setSnapSettings(float translateStep, float rotateRadiansStep, float scaleStep);

    scene::NodeHandle spawnPrimitive(PrimitiveKind kind, const std::string& name = "",
                                     const scene::Transform& transform = {});
    bool setNodeTransformUndoable(scene::NodeHandle node, const scene::Transform& after,
                                  std::uint64_t mergeGroupId = 0);
    bool setNodeParentUndoable(scene::NodeHandle child, scene::NodeHandle newParent,
                               bool keepWorld = true);
    std::uint64_t addModifierUndoable(scene::NodeHandle node, const std::string& name,
                                      const scene::ModifierParams& params, bool enabled = true);
    bool updateModifierParamsUndoable(scene::NodeHandle node, std::uint64_t modId,
                                      const scene::ModifierParams& after,
                                      std::uint64_t mergeGroupId = 0);
    bool removeModifierUndoable(scene::NodeHandle node, std::uint64_t modId);
    bool applyAllModifiersUndoable(scene::NodeHandle node);

    bool editExtrudeSelectedFaces(float distance);
    bool editInsetSelectedFaces(float thickness, float depth = 0.0f);
    bool editBevelSelectedEdges(float width, std::uint32_t segments = 1);
    bool editPokeSelectedFaces(float offset = 0.0f);
    bool editTranslateSelectedVertices(const glm::vec3& worldDelta,
                                       std::uint64_t mergeGroupId = 0);

    bool undo();
    bool redo();
    void frameSelection();
    GestureResult handlePointerEvent(const PointerEvent& event);
    ViewportRenderPacket buildRenderFrame(const scene::RenderExtractOptions& options = {});

    scene::Scene& scene() noexcept { return scene_; }
    const scene::Scene& scene() const noexcept { return scene_; }
    scene::OrbitCamera& camera() noexcept { return camera_; }
    const scene::OrbitCamera& camera() const noexcept { return camera_; }
    scene::TransformGizmo& gizmo() noexcept { return gizmo_; }
    const scene::TransformGizmo& gizmo() const noexcept { return gizmo_; }
    scene::CommandHistory& commandHistory() noexcept { return history_; }
    const scene::CommandHistory& commandHistory() const noexcept { return history_; }
    EditModeSelection& editSelection() noexcept { return editSelection_; }
    const EditModeSelection& editSelection() const noexcept { return editSelection_; }
    InteractionMode interactionMode() const noexcept { return interactionMode_; }
    ToolMode toolMode() const noexcept { return toolMode_; }
    scene::GizmoSpace gizmoSpace() const noexcept { return gizmoSpace_; }
    SubElementMode subElementMode() const noexcept { return subElementMode_; }
    ui::RadialPlacement thumbSafePlacement(bool rightHanded = true,
                                           float safeInset = 24.0f,
                                           float radius = 84.0f) const;

private:
    enum class PointerState { Idle, HudCaptured, PendingTapOrOrbit, Orbiting, GizmoDragging, TwoFingerPanZoom };

    scene::Scene scene_;
    scene::OrbitCamera camera_;
    scene::TransformGizmo gizmo_;
    scene::CommandHistory history_;
    EditModeSelection editSelection_;
    std::vector<HudRect> hudRects_;
    core::TouchInput touchInput_;

    InteractionMode interactionMode_ = InteractionMode::Object;
    ToolMode toolMode_ = ToolMode::Translate;
    scene::GizmoSpace gizmoSpace_ = scene::GizmoSpace::World;
    SubElementMode subElementMode_ = SubElementMode::Face;
    GridRenderParams grid_{};

    PointerState pointerState_ = PointerState::Idle;
    std::unordered_set<std::int32_t> hudCapturedPointerIds_;
    float downX_ = 0.0f;
    float downY_ = 0.0f;
    float lastX_ = 0.0f;
    float lastY_ = 0.0f;
    glm::vec2 twoFingerCentroid_{0.0f, 0.0f};
    float twoFingerDistance_ = 0.0f;
    std::uint64_t nextMergeGroupId_ = 1;
    std::uint64_t activeMergeGroupId_ = 0;
    scene::NodeHandle dragNode_{};
    scene::Transform editGizmoInitial_{};
    glm::mat4 editGizmoParentWorld_{1.0f};
    std::optional<geometry::BMesh> editDragBefore_;
    std::vector<geometry::VertHandle> editDragVertices_;

    bool applyEditOperation(const std::string& label,
                            const std::function<bool(geometry::BMesh&)>& operation);
    bool translateMeshVertices(geometry::BMesh& mesh,
                               const std::vector<geometry::VertHandle>& vertices,
                               const glm::vec3& localDelta);
    std::vector<geometry::VertHandle> selectedEditVertices() const;
    glm::mat4 parentWorldMatrix(scene::NodeHandle node);
    scene::GizmoMode currentGizmoMode() const;
    void beginTwoFingerGesture(const PointerEvent& event);
    void cancelEditGizmoPreview();
    void finishEditGizmoPreview();
    void updateTouchInput(const PointerEvent& event);
};

}  // namespace aether::editor
