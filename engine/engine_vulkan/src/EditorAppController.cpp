#include "aether/vulkan/EditorAppController.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace aether::vulkan {

EditorAppController::EditorAppController(ViewportRendererConfig rendererConfig)
    : renderer_(rendererConfig) {}

void EditorAppController::initializeDefaultScene() {
    if (initialized_) return;
    const scene::NodeHandle cube = session_.spawnPrimitive(editor::PrimitiveKind::Cube, "Cube");
    if (cube.valid()) {
        (void)session_.scene().setNodeActiveUvLayer(cube, 0U);
        session_.scene().selectNode(cube, false);
        session_.scene().setActiveNode(cube);
    }
    session_.frameSelection();
    initialized_ = true;
    refreshHudSnapshot();
}

void EditorAppController::onSurfaceChanged(std::uint32_t width, std::uint32_t height) {
    session_.setViewportSize(width, height);
    refreshHudSnapshot();
}

void EditorAppController::onSurfaceLost(IRenderBackend& backend) {
    renderer_.releaseAll(backend);
    // EditorSession owns scene, modifier state and undo history; surface loss only
    // releases transient renderer resources.
}

void EditorAppController::setHudRects(std::vector<editor::HudRect> rects) {
    session_.setHudRects(std::move(rects));
}

editor::GestureResult EditorAppController::onPointerEvent(const editor::PointerEvent& event) {
    const editor::GestureResult result = session_.handlePointerEvent(event);
    refreshHudSnapshot();
    return result;
}

bool EditorAppController::onUiAction(UiAction action, float param) {
    bool changed = false;
    const scene::NodeHandle active = session_.scene().activeNode();
    const auto safeParam = [param](float fallback) {
        return std::isfinite(param) && param > 0.0f ? param : fallback;
    };

    switch (action) {
        case UiAction::SpawnCube:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::Cube).valid();
            break;
        case UiAction::SpawnCylinder:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::Cylinder).valid();
            break;
        case UiAction::SpawnUvSphere:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::UvSphere).valid();
            break;
        case UiAction::SpawnCone:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::Cone).valid();
            break;
        case UiAction::SpawnTorus:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::Torus).valid();
            break;
        case UiAction::SpawnPlane:
            changed = session_.spawnPrimitive(editor::PrimitiveKind::Plane).valid();
            break;
        case UiAction::SetModeObject:
            session_.setInteractionMode(editor::InteractionMode::Object);
            changed = true;
            break;
        case UiAction::SetModeEdit:
            session_.setInteractionMode(editor::InteractionMode::Edit);
            changed = session_.interactionMode() == editor::InteractionMode::Edit;
            break;
        case UiAction::SetToolSelect:
            session_.setToolMode(editor::ToolMode::Select);
            changed = true;
            break;
        case UiAction::SetToolTranslate:
            session_.setToolMode(editor::ToolMode::Translate);
            changed = true;
            break;
        case UiAction::SetToolRotate:
            session_.setToolMode(editor::ToolMode::Rotate);
            changed = true;
            break;
        case UiAction::SetToolScale:
            session_.setToolMode(editor::ToolMode::Scale);
            changed = true;
            break;
        case UiAction::ToggleGizmoSpace:
            session_.setGizmoSpace(session_.gizmoSpace() == scene::GizmoSpace::World
                                       ? scene::GizmoSpace::Local : scene::GizmoSpace::World);
            changed = true;
            break;
        case UiAction::SetSubElementVertex:
            session_.setSubElementMode(editor::SubElementMode::Vertex);
            changed = true;
            break;
        case UiAction::SetSubElementEdge:
            session_.setSubElementMode(editor::SubElementMode::Edge);
            changed = true;
            break;
        case UiAction::SetSubElementFace:
            session_.setSubElementMode(editor::SubElementMode::Face);
            changed = true;
            break;
        case UiAction::AddModifierBevel: {
            scene::BevelModifierParams params;
            params.options.width = static_cast<double>(safeParam(0.05f));
            changed = active.valid() && session_.addModifierUndoable(active, "Bevel", params) != 0U;
            break;
        }
        case UiAction::AddModifierExtrude: {
            scene::ExtrudeModifierParams params;
            params.options.distance = safeParam(0.25f);
            changed = active.valid() && session_.addModifierUndoable(active, "Extrude", params) != 0U;
            break;
        }
        case UiAction::AddModifierInset: {
            scene::InsetModifierParams params;
            params.options.thickness = safeParam(0.08f);
            changed = active.valid() && session_.addModifierUndoable(active, "Inset", params) != 0U;
            break;
        }
        case UiAction::AddModifierBooleanDiffWithSecondSelected: {
            const std::vector<scene::NodeHandle>& selected = session_.scene().selectedNodes();
            scene::NodeHandle operand{};
            for (const scene::NodeHandle handle : selected) {
                if (handle != active) { operand = handle; break; }
            }
            if (active.valid() && operand.valid()) {
                scene::BooleanModifierParams params;
                params.operation = geometry::BooleanOperation::Difference;
                params.operandNode = operand;
                changed = session_.addModifierUndoable(active, "Boolean Difference", params) != 0U;
            }
            break;
        }
        case UiAction::ApplyAllModifiers:
            changed = active.valid() && session_.applyAllModifiersUndoable(active);
            break;
        case UiAction::EditExtrude:
            changed = session_.editExtrudeSelectedFaces(safeParam(0.25f));
            break;
        case UiAction::EditInset:
            changed = session_.editInsetSelectedFaces(safeParam(0.08f), 0.0f);
            break;
        case UiAction::EditBevel:
            changed = session_.editBevelSelectedEdges(safeParam(0.05f), 1U);
            break;
        case UiAction::EditPoke:
            changed = session_.editPokeSelectedFaces(std::isfinite(param) && param > 0.0f ? param : 0.05f);
            break;
        case UiAction::Undo:
            changed = session_.undo();
            break;
        case UiAction::Redo:
            changed = session_.redo();
            break;
        case UiAction::FrameSelection:
            session_.frameSelection();
            changed = true;
            break;
        case UiAction::ToggleGrid:
            gridVisible_ = !gridVisible_;
            changed = true;
            break;
        case UiAction::ToggleUvChecker:
            renderer_.setShowUvChecker(!renderer_.config().showUvChecker);
            changed = true;
            break;
    }
    if (changed) refreshHudSnapshot();
    return changed;
}

RenderFrameStats EditorAppController::renderFrame(IRenderBackend& backend,
                                                  const scene::RenderExtractOptions& options) {
    editor::ViewportRenderPacket packet = session_.buildRenderFrame(options);
    packet.grid.visible = packet.grid.visible && gridVisible_;
    lastHudSnapshot_ = packet.hud;
    return renderer_.render(packet, backend);
}

void EditorAppController::refreshHudSnapshot() {
    lastHudSnapshot_ = session_.buildRenderFrame().hud;
}

}  // namespace aether::vulkan
