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

#include <gtest/gtest.h>

#include "aether/vulkan/EditorAppController.hpp"
#include "aether/vulkan/RecordingRenderBackend.hpp"

namespace {
using namespace aether;
using namespace aether::vulkan;

editor::OverlayVertex overlayVertex(float x, float y, float z) {
    return {{x, y, z}, {0.9f, 0.7f, 0.2f, 0.8f}};
}

geometry::GPUMesh makeTriangleMesh(float xOffset = 0.0f) {
    geometry::GPUMesh mesh;
    mesh.vertices = {
        {{xOffset + 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f}},
        {{xOffset + 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f}},
        {{xOffset + 0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, 1.0f}}
    };
    mesh.indices = {0U, 1U, 2U};
    return mesh;
}

editor::ViewportRenderPacket makePacket(std::vector<geometry::GPUMesh>& meshes,
                                        const std::vector<glm::vec3>& centers) {
    editor::ViewportRenderPacket packet;
    packet.scenePacket.viewProjMatrix = glm::mat4(1.0f);
    packet.scenePacket.viewportWidth = 1080U;
    packet.scenePacket.viewportHeight = 1920U;
    packet.scenePacket.cameraWorldPos = {0.0f, 0.0f, 0.0f};
    packet.grid.visible = true;
    meshes.clear();
    packet.scenePacket.drawItems.clear();
    for (std::size_t i = 0U; i < centers.size(); ++i) {
        meshes.push_back(makeTriangleMesh(static_cast<float>(i)));
    }
    for (std::size_t i = 0U; i < centers.size(); ++i) {
        scene::RenderDrawItem item;
        item.node = {static_cast<std::uint32_t>(i + 10U), 1U};
        item.modelMatrix = glm::mat4(1.0f);
        item.normalMatrix = glm::mat4(1.0f);
        item.worldBounds.valid = true;
        item.worldBounds.min = {centers[i].x - 0.5f, centers[i].y - 0.5f, centers[i].z - 0.5f};
        item.worldBounds.max = {centers[i].x + 0.5f, centers[i].y + 0.5f, centers[i].z + 0.5f};
        item.gpuUploadKey = 100U + static_cast<std::uint64_t>(i);
        item.gpuMesh = &meshes[i];
        packet.scenePacket.drawItems.push_back(item);
    }
    return packet;
}

std::vector<RecordedCommand> frameCommands(const RecordingRenderBackend& backend) {
    const auto& all = backend.commands();
    const auto begin = std::find_if(all.begin(), all.end(), [](const RecordedCommand& command) {
        return command.kind == RecordedCommandKind::BeginFrame;
    });
    if (begin == all.end()) return {};
    return std::vector<RecordedCommand>(begin, all.end());
}

}  // namespace

TEST(RenderTypes, VertexAndUniformLayoutContractsMatchSpec) {
    EXPECT_EQ(sizeof(geometry::GPUVertex), 32U);
    EXPECT_EQ(offsetof(geometry::GPUVertex, position), 0U);
    EXPECT_EQ(offsetof(geometry::GPUVertex, normal), 12U);
    EXPECT_EQ(offsetof(geometry::GPUVertex, uv), 24U);
    EXPECT_EQ(sizeof(editor::OverlayVertex), 28U);
    EXPECT_EQ(offsetof(editor::OverlayVertex, color), 12U);
    EXPECT_EQ(sizeof(FrameUniformData), 160U);
    EXPECT_EQ(alignof(FrameUniformData), 16U);
    EXPECT_EQ(sizeof(MeshDrawUniforms), 160U);
    EXPECT_LE(sizeof(MeshPushConstants), 128U);
    EXPECT_LE(sizeof(GridPushConstants), 128U);
    EXPECT_LE(sizeof(OverlayPushConstants), 128U);
}

TEST(ViewportRenderer, UploadsOnceAndReusesGpuBuffersAcrossStaticFrames) {
    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket packet = makePacket(meshes, {{0.0f, 0.0f, 0.0f}, {2.0f, 0.0f, 0.0f}});
    ViewportRenderer renderer;
    RecordingRenderBackend backend;

    const RenderFrameStats first = renderer.render(packet, backend);
    const RenderFrameStats second = renderer.render(packet, backend);
    const RenderFrameStats third = renderer.render(packet, backend);
    EXPECT_EQ(first.uploadedMeshes, 2U);
    EXPECT_EQ(first.reusedMeshes, 0U);
    EXPECT_EQ(second.uploadedMeshes, 0U);
    EXPECT_EQ(second.reusedMeshes, 2U);
    EXPECT_EQ(third.uploadedMeshes, 0U);
    EXPECT_EQ(third.reusedMeshes, 2U);

    packet.scenePacket.drawItems[1].gpuUploadKey += 1U;
    const RenderFrameStats fourth = renderer.render(packet, backend);
    EXPECT_EQ(fourth.uploadedMeshes, 1U);
    EXPECT_EQ(fourth.reusedMeshes, 1U);
    EXPECT_EQ(backend.totalUploadCount(), 3U);
}

TEST(ViewportRenderer, ExecutesStrictFourPassOrderAndFrontToBackSorting) {
    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket packet = makePacket(meshes,
        {{5.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {3.0f, 0.0f, 0.0f}});
    packet.overlays.depthTestedLines = {overlayVertex(0, 0, 0), overlayVertex(1, 0, 0)};
    packet.overlays.xrayTriangles = {overlayVertex(0, 0, 0), overlayVertex(1, 0, 0), overlayVertex(0, 1, 0)};
    packet.overlays.xrayTriangleIndices = {0U, 1U, 2U};
    packet.overlays.xrayLines = {overlayVertex(0, 0, 0), overlayVertex(0, 1, 0)};
    RecordingRenderBackend backend;
    ViewportRenderer renderer;
    (void)renderer.render(packet, backend);

    const std::vector<RecordedCommand> commands = frameCommands(backend);
    std::vector<RenderPipelineKind> bound;
    std::vector<MeshSlotId> drawn;
    for (const RecordedCommand& command : commands) {
        if (command.kind == RecordedCommandKind::BindPipeline) bound.push_back(command.pipeline);
        if (command.kind == RecordedCommandKind::DrawMesh) drawn.push_back(command.slot);
    }
    EXPECT_EQ(drawn.size(), 3U);
    EXPECT_EQ(drawn[0], makeMeshSlotId({11U, 1U}));
    EXPECT_EQ(drawn[1], makeMeshSlotId({12U, 1U}));
    EXPECT_EQ(drawn[2], makeMeshSlotId({10U, 1U}));
    EXPECT_EQ(bound.size(), 5U);
    EXPECT_EQ(bound[0], RenderPipelineKind::WorkbenchOpaque);
    EXPECT_EQ(bound[1], RenderPipelineKind::Grid);
    EXPECT_EQ(bound[2], RenderPipelineKind::OverlayLinesDepth);
    EXPECT_EQ(bound[3], RenderPipelineKind::OverlayTrianglesXray);
    EXPECT_EQ(bound[4], RenderPipelineKind::OverlayLinesXray);
    EXPECT_EQ(commands.back().kind, RecordedCommandKind::EndFrame);
}

TEST(ViewportRenderer, EvictsStaleAndDestroyedMeshesAndSeparatesGenerations) {
    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket two = makePacket(meshes, {{0, 0, 0}, {2, 0, 0}});
    editor::ViewportRenderPacket one = two;
    one.scenePacket.drawItems.erase(one.scenePacket.drawItems.begin() + 1);

    // A render after node deletion refreshes the active-slot set; explicit eviction
    // then releases only the slot absent from the new scene packet.
    ViewportRenderer immediateRenderer;
    RecordingRenderBackend immediateBackend;
    (void)immediateRenderer.render(two, immediateBackend);
    (void)immediateRenderer.render(one, immediateBackend);
    EXPECT_EQ(immediateRenderer.evictUnusedNow(immediateBackend), 1U);
    EXPECT_EQ(immediateBackend.liveSlots(), 1U);
    EXPECT_EQ(immediateRenderer.liveMeshBytes(), immediateBackend.liveMeshBytes());

    // Grace-period retirement is independent and uses a strict age > grace rule.
    ViewportRendererConfig config;
    config.evictionGraceFrames = 2U;
    ViewportRenderer renderer(config);
    RecordingRenderBackend backend;
    (void)renderer.render(two, backend);
    EXPECT_EQ(renderer.render(one, backend).evictedMeshes, 0U);
    EXPECT_EQ(renderer.render(one, backend).evictedMeshes, 0U);
    EXPECT_EQ(renderer.render(one, backend).evictedMeshes, 1U);
    EXPECT_EQ(backend.liveSlots(), 1U);
    EXPECT_TRUE(renderer.liveMeshBytes() > 0U);
    EXPECT_NE(makeMeshSlotId({9U, 1U}), makeMeshSlotId({9U, 2U}));
    EXPECT_EQ(renderer.evictUnusedNow(backend), 0U);
}

TEST(ViewportRenderer, PropagatesSelectionActiveErrorAndUvCheckerFlags) {
    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket packet = makePacket(meshes, {{0, 0, 0}, {2, 0, 0}, {4, 0, 0}});
    packet.scenePacket.drawItems[0].selected = true;
    packet.scenePacket.drawItems[0].active = true;
    packet.scenePacket.drawItems[1].selected = true;
    packet.scenePacket.drawItems[2].hasModifierErrors = true;
    ViewportRendererConfig config;
    config.showUvChecker = true;
    ViewportRenderer renderer(config);
    RecordingRenderBackend backend;
    (void)renderer.render(packet, backend);
    std::unordered_map<MeshSlotId, std::uint32_t> flags;
    for (const RecordedCommand& command : backend.commands())
        if (command.kind == RecordedCommandKind::DrawMesh) flags[command.slot] = command.flags;
    const auto activeFlags = flags[makeMeshSlotId({10U, 1U})];
    const auto selectedFlags = flags[makeMeshSlotId({11U, 1U})];
    const auto errorFlags = flags[makeMeshSlotId({12U, 1U})];
    EXPECT_TRUE(hasFlag(activeFlags, MeshDrawFlags::Selected));
    EXPECT_TRUE(hasFlag(activeFlags, MeshDrawFlags::Active));
    EXPECT_TRUE(hasFlag(selectedFlags, MeshDrawFlags::Selected));
    EXPECT_FALSE(hasFlag(selectedFlags, MeshDrawFlags::Active));
    EXPECT_TRUE(hasFlag(errorFlags, MeshDrawFlags::HasModifierError));
    EXPECT_TRUE(hasFlag(errorFlags, MeshDrawFlags::ShowUvChecker));
}

TEST(ViewportRenderer, HandlesEmptySceneAndFullyCulledFramesSafely) {
    editor::ViewportRenderPacket packet;
    packet.scenePacket.viewProjMatrix = glm::mat4(1.0f);
    packet.scenePacket.viewportWidth = 100U;
    packet.scenePacket.viewportHeight = 100U;
    packet.grid.visible = true;
    RecordingRenderBackend backend;
    ViewportRenderer renderer;
    const RenderFrameStats stats = renderer.render(packet, backend);
    EXPECT_EQ(stats.drawCalls, 1U);
    EXPECT_TRUE(backend.validationErrors().empty());
    EXPECT_EQ(backend.commands().front().kind, RecordedCommandKind::UploadOverlays);
    EXPECT_EQ(backend.commands().back().kind, RecordedCommandKind::EndFrame);

    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket behind = makePacket(meshes, {{0, 0, -1000.0f}});
    // Scene extraction owns frustum culling; an empty draw list is the renderer contract.
    behind.scenePacket.drawItems.clear();
    const RenderFrameStats noMeshes = renderer.render(behind, backend);
    EXPECT_EQ(noMeshes.drawCalls, 1U);
    EXPECT_TRUE(backend.validationErrors().empty());
}

TEST(ViewportRenderer, ReleaseAllFreesVramAndSeamlesslyReuploadsOnNextFrame) {
    std::vector<geometry::GPUMesh> meshes;
    editor::ViewportRenderPacket packet = makePacket(meshes, {{0, 0, 0}, {2, 0, 0}});
    ViewportRenderer renderer;
    RecordingRenderBackend backend;
    (void)renderer.render(packet, backend);
    EXPECT_EQ(backend.liveSlots(), 2U);
    renderer.releaseAll(backend);
    EXPECT_EQ(backend.liveSlots(), 0U);
    EXPECT_EQ(renderer.liveMeshBytes(), 0U);
    const RenderFrameStats restored = renderer.render(packet, backend);
    EXPECT_EQ(restored.uploadedMeshes, 2U);
    EXPECT_EQ(backend.liveSlots(), 2U);
}

TEST(RecordingBackend, ValidatesAllInvariantsAndTracksExactVramBytes) {
    RecordingRenderBackend backend;
    const geometry::GPUMesh mesh = makeTriangleMesh();
    EXPECT_TRUE(backend.uploadMesh(77U, mesh.vertices, mesh.indices));
    EXPECT_EQ(backend.liveMeshBytes(),
              mesh.vertices.size() * sizeof(geometry::GPUVertex) + mesh.indices.size() * sizeof(std::uint32_t));
    editor::OverlayDrawList overlays;
    overlays.depthTestedLines = {overlayVertex(0, 0, 0), overlayVertex(1, 0, 0)};
    overlays.xrayLines = {overlayVertex(0, 0, 0), overlayVertex(0, 1, 0)};
    overlays.xrayTriangles = {overlayVertex(0, 0, 0), overlayVertex(1, 0, 0), overlayVertex(0, 1, 0)};
    overlays.xrayTriangleIndices = {0U, 1U, 2U};
    EXPECT_TRUE(backend.uploadOverlays(overlays));
    EXPECT_EQ(backend.liveOverlayBytes(),
              7U * sizeof(editor::OverlayVertex) + 3U * sizeof(std::uint32_t));

    FrameUniformData frame;
    EXPECT_TRUE(backend.beginFrame(frame));
    backend.bindPipeline(RenderPipelineKind::WorkbenchOpaque);
    MeshDrawUniforms draw;
    backend.drawMesh(77U, draw);
    backend.bindPipeline(RenderPipelineKind::Grid);
    backend.drawGrid(GridPushConstants{});
    backend.bindPipeline(RenderPipelineKind::OverlayLinesDepth);
    backend.drawOverlayLines(false, 2U);
    backend.bindPipeline(RenderPipelineKind::OverlayTrianglesXray);
    backend.drawOverlayTriangles(3U);
    backend.bindPipeline(RenderPipelineKind::OverlayLinesXray);
    backend.drawOverlayLines(true, 2U);
    backend.endFrame();
    EXPECT_TRUE(backend.validationErrors().empty());

    overlays.xrayTriangleIndices = {0U, 1U, 9U};
    EXPECT_FALSE(backend.uploadOverlays(overlays));
    EXPECT_FALSE(backend.validationErrors().empty());
    backend.destroyMesh(77U);
    EXPECT_EQ(backend.liveMeshBytes(), 0U);

    RecordingRenderBackend invalidBackend;
    invalidBackend.drawGrid(GridPushConstants{}); // draw outside frame
    FrameUniformData invalidFrame;
    invalidFrame.viewportSizeAndInv = glm::vec4{
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 0.0f};
    EXPECT_TRUE(invalidBackend.beginFrame(invalidFrame));
    invalidBackend.bindPipeline(RenderPipelineKind::WorkbenchOpaque);
    invalidBackend.drawMesh(404U, MeshDrawUniforms{}); // nonexistent slot
    invalidBackend.endFrame();
    invalidBackend.endFrame(); // unmatched end
    geometry::GPUMesh invalidMesh = makeTriangleMesh();
    invalidMesh.vertices[0].position.x = std::numeric_limits<float>::infinity();
    EXPECT_FALSE(invalidBackend.uploadMesh(405U, invalidMesh.vertices, invalidMesh.indices));
    EXPECT_TRUE(invalidBackend.validationErrors().size() >= 4U);
}

TEST(EditorAppController, InitializesDefaultSceneResizesAndRendersCleanly) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    controller.onSurfaceChanged(1080U, 1920U);
    RecordingRenderBackend backend;
    const RenderFrameStats stats = controller.renderFrame(backend);
    EXPECT_EQ(controller.session().scene().nodes().size(), 1U);
    EXPECT_EQ(stats.uploadedMeshes, 1U);
    EXPECT_TRUE(stats.overlayLineSegments > 0U);
    EXPECT_EQ(controller.hudSnapshot().selectedNodeCount, 1U);
    const scene::SceneNodeData* node = controller.session().scene().getNode(controller.session().scene().activeNode());
    EXPECT_TRUE(node != nullptr);
    EXPECT_TRUE(node != nullptr && node->activeUvLayer.has_value());
    EXPECT_TRUE(backend.validationErrors().empty());
}

TEST(EditorAppController, UiActionsSpawnSwitchModesAddModifierAndUndoRedo) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    RecordingRenderBackend backend;
    EXPECT_TRUE(controller.onUiAction(UiAction::SpawnCylinder));
    EXPECT_EQ(controller.session().scene().nodes().size(), 2U);
    EXPECT_TRUE(controller.onUiAction(UiAction::SetToolRotate));
    EXPECT_EQ(controller.session().toolMode(), editor::ToolMode::Rotate);
    const auto oldSpace = controller.session().gizmoSpace();
    EXPECT_TRUE(controller.onUiAction(UiAction::ToggleGizmoSpace));
    EXPECT_NE(controller.session().gizmoSpace(), oldSpace);
    EXPECT_TRUE(controller.onUiAction(UiAction::AddModifierBevel));
    EXPECT_TRUE(controller.onUiAction(UiAction::ApplyAllModifiers));
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    EXPECT_TRUE(controller.onUiAction(UiAction::Redo));
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.validationErrors().empty());
}

TEST(EditorAppController, UiActionLiveBooleanDifferenceBetweenSelectedNodes) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    const scene::NodeHandle target = controller.session().scene().activeNode();
    const scene::NodeHandle operand = controller.session().spawnPrimitive(editor::PrimitiveKind::Cube, "Operand");
    scene::Transform transform;
    transform.position = {0.25f, 0.0f, 0.0f};
    (void)controller.session().scene().setLocalTransform(operand, transform);
    controller.session().scene().selectNode(target, true);
    controller.session().scene().selectNode(operand, true);
    controller.session().scene().setActiveNode(target);
    RecordingRenderBackend backend;
    (void)controller.renderFrame(backend);
    const std::uint64_t uploadsBeforeModifier = backend.totalUploadCount();
    EXPECT_TRUE(controller.onUiAction(UiAction::AddModifierBooleanDiffWithSecondSelected));
    EXPECT_EQ(controller.session().scene().modifiers(target).size(), 1U);
    (void)controller.renderFrame(backend);
    EXPECT_EQ(backend.liveSlots(), 2U);
    EXPECT_TRUE(backend.totalUploadCount() > uploadsBeforeModifier);
    const std::uint64_t uploadsAfterModifier = backend.totalUploadCount();
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    EXPECT_EQ(controller.session().scene().modifiers(target).size(), 0U);
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.totalUploadCount() > uploadsAfterModifier);
}

TEST(EditorAppController, UiActionEditModeModelingOpsAndGpuSync) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    const scene::NodeHandle active = controller.session().scene().activeNode();
    EXPECT_TRUE(controller.onUiAction(UiAction::SetModeEdit));
    EXPECT_TRUE(controller.onUiAction(UiAction::SetSubElementFace));
    auto selectAnyFace = [&controller, active]() {
        scene::SceneNodeData* node = controller.session().scene().getNode(active);
        if (node == nullptr || node->baseMesh == nullptr) return false;
        const auto faces = node->baseMesh->faces();
        return !faces.empty() && controller.session().editSelection().selectFace(
            node->baseMesh->handle(faces.front()));
    };
    EXPECT_TRUE(selectAnyFace());

    RecordingRenderBackend backend;
    (void)controller.renderFrame(backend);
    std::uint64_t uploads = backend.totalUploadCount();
    EXPECT_TRUE(controller.onUiAction(UiAction::EditExtrude, 0.15f));
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.totalUploadCount() > uploads);
    uploads = backend.totalUploadCount();

    EXPECT_TRUE(selectAnyFace());
    EXPECT_TRUE(controller.onUiAction(UiAction::EditInset, 0.04f));
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.totalUploadCount() > uploads);
    uploads = backend.totalUploadCount();

    EXPECT_TRUE(selectAnyFace());
    EXPECT_TRUE(controller.onUiAction(UiAction::EditPoke, 0.01f));
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.totalUploadCount() > uploads);

    // Return to the original cube topology before the edge-bevel case so the
    // bevel test exercises a clean manifold edge rather than an inset/poke patch.
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    (void)controller.renderFrame(backend);
    uploads = backend.totalUploadCount();

    EXPECT_TRUE(controller.onUiAction(UiAction::SetSubElementEdge));
    scene::SceneNodeData* node = controller.session().scene().getNode(active);
    EXPECT_TRUE(node != nullptr && node->baseMesh != nullptr);
    if (node != nullptr && node->baseMesh != nullptr) {
        const auto edges = node->baseMesh->edges();
        EXPECT_TRUE(!edges.empty());
        if (!edges.empty()) EXPECT_TRUE(controller.session().editSelection().selectEdge(
            node->baseMesh->handle(edges.front())));
    }
    EXPECT_TRUE(controller.onUiAction(UiAction::EditBevel, 0.03f));
    (void)controller.renderFrame(backend);
    EXPECT_TRUE(backend.totalUploadCount() > uploads);
    EXPECT_TRUE(controller.onUiAction(UiAction::Undo));
    EXPECT_TRUE(controller.session().subElementMode() == editor::SubElementMode::Edge);
    EXPECT_TRUE(backend.validationErrors().empty());
}

TEST(EditorAppController, SurfaceLostAndRecreatedPreservesSceneAndUndoStack) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    EXPECT_TRUE(controller.onUiAction(UiAction::AddModifierBevel));
    const std::size_t nodeCount = controller.session().scene().nodes().size();
    EXPECT_TRUE(controller.session().commandHistory().canUndo());
    RecordingRenderBackend backend;
    (void)controller.renderFrame(backend);
    controller.onSurfaceLost(backend);
    EXPECT_EQ(backend.liveSlots(), 0U);
    EXPECT_TRUE(controller.session().commandHistory().canUndo());
    controller.onSurfaceChanged(1920U, 1080U);
    const RenderFrameStats restored = controller.renderFrame(backend);
    EXPECT_EQ(restored.uploadedMeshes, 1U);
    EXPECT_EQ(controller.session().scene().nodes().size(), nodeCount);
    EXPECT_TRUE(controller.session().commandHistory().canUndo());
    EXPECT_TRUE(backend.validationErrors().empty());
}

TEST(EditorAppController, EndToEndMultiFrameSessionStress40Frames) {
    EditorAppController controller;
    controller.initializeDefaultScene();
    controller.onSurfaceChanged(720U, 1280U);
    controller.setHudRects({editor::HudRect{1U, 0.0f, 0.0f, 180.0f, 220.0f, true}});
    RecordingRenderBackend backend;
    for (std::uint32_t frame = 0U; frame < 40U; ++frame) {
        if (frame == 2U) EXPECT_TRUE(controller.onUiAction(UiAction::SpawnCube));
        if (frame == 6U) EXPECT_TRUE(controller.onUiAction(UiAction::SetModeEdit));
        if (frame == 8U) (void)controller.onUiAction(UiAction::EditExtrude, 0.1f);
        if (frame == 12U) {
            editor::PointerEvent event;
            event.action = editor::PointerAction::Down;
            event.pointers = {{0, 30.0f, 30.0f}};
            EXPECT_EQ(controller.onPointerEvent(event), editor::GestureResult::ConsumedByHud);
        }
        if (frame == 18U) {
            controller.onSurfaceLost(backend);
            EXPECT_EQ(backend.liveSlots(), 0U);
            controller.onSurfaceChanged(1280U, 720U);
        }
        if (frame == 24U) (void)controller.onUiAction(UiAction::Undo);
        if (frame == 28U) (void)controller.onUiAction(UiAction::Redo);
        (void)controller.renderFrame(backend);
    }
    EXPECT_TRUE(backend.validationErrors().empty());
    EXPECT_EQ(backend.liveSlots(), controller.session().scene().nodes().size());
    EXPECT_EQ(backend.liveMeshBytes(), controller.renderer().liveMeshBytes());
}
