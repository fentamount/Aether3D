#pragma once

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

#include "aether/editor/EditorSession.hpp"
#include "aether/vulkan/ViewportRenderer.hpp"

namespace aether::vulkan {

enum class UiAction : std::uint32_t {
    SpawnCube,
    SpawnCylinder,
    SpawnUvSphere,
    SpawnCone,
    SpawnTorus,
    SpawnPlane,
    SetModeObject,
    SetModeEdit,
    SetToolSelect,
    SetToolTranslate,
    SetToolRotate,
    SetToolScale,
    ToggleGizmoSpace,
    SetSubElementVertex,
    SetSubElementEdge,
    SetSubElementFace,
    AddModifierBevel,
    AddModifierExtrude,
    AddModifierInset,
    AddModifierBooleanDiffWithSecondSelected,
    ApplyAllModifiers,
    EditExtrude,
    EditInset,
    EditBevel,
    EditPoke,
    Undo,
    Redo,
    FrameSelection,
    ToggleGrid,
    ToggleUvChecker
};

class EditorAppController final {
public:
    explicit EditorAppController(ViewportRendererConfig rendererConfig = {});

    void initializeDefaultScene();
    void onSurfaceChanged(std::uint32_t width, std::uint32_t height);
    void onSurfaceLost(IRenderBackend& backend);
    void setHudRects(std::vector<editor::HudRect> rects);
    editor::GestureResult onPointerEvent(const editor::PointerEvent& event);
    bool onUiAction(UiAction action, float param = 0.0f);
    RenderFrameStats renderFrame(IRenderBackend& backend,
                                 const scene::RenderExtractOptions& options = {});

    editor::HudSnapshot hudSnapshot() const noexcept { return lastHudSnapshot_; }
    editor::EditorSession& session() noexcept { return session_; }
    const editor::EditorSession& session() const noexcept { return session_; }
    ViewportRenderer& renderer() noexcept { return renderer_; }
    const ViewportRenderer& renderer() const noexcept { return renderer_; }

private:
    editor::EditorSession session_;
    ViewportRenderer renderer_;
    editor::HudSnapshot lastHudSnapshot_{};
    bool initialized_ = false;
    bool gridVisible_ = true;

    void refreshHudSnapshot();
};

}  // namespace aether::vulkan
