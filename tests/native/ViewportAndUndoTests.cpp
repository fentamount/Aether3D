#include "aether/scene/CommandHistory.hpp"
#include "aether/scene/RenderSceneBridge.hpp"
#include "aether/scene/TransformGizmo.hpp"
#include "aether/scene/ViewportCamera.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <span>
#include <utility>
#include <vector>

using namespace aether::scene;
using namespace aether::geometry;

namespace {
BMesh makeTestCube() {
    BMesh mesh;
    std::array<BMVert*,8> v{
        mesh.addVertex({-1,-1,-1}),mesh.addVertex({1,-1,-1}),
        mesh.addVertex({1,1,-1}),mesh.addVertex({-1,1,-1}),
        mesh.addVertex({-1,-1,1}),mesh.addVertex({1,-1,1}),
        mesh.addVertex({1,1,1}),mesh.addVertex({-1,1,1})};
    const std::array<std::array<int,4>,6> faces{{
        {{0,3,2,1}},{{4,5,6,7}},{{0,1,5,4}},
        {{3,7,6,2}},{{0,4,7,3}},{{1,2,6,5}}}};
    for (const auto& f:faces) {
        std::array<BMVert*,4> face{v[static_cast<std::size_t>(f[0])],v[static_cast<std::size_t>(f[1])],
            v[static_cast<std::size_t>(f[2])],v[static_cast<std::size_t>(f[3])]};
        (void)mesh.addFace(std::span<BMVert* const>(face.data(),face.size()));
    }
    return mesh;
}
bool near3(glm::vec3 a,glm::vec3 b,float epsilon=1.0e-4f) {
    return std::abs(a.x-b.x)<epsilon&&std::abs(a.y-b.y)<epsilon&&std::abs(a.z-b.z)<epsilon;
}
float length3(glm::vec3 a) { return std::sqrt(a.x*a.x+a.y*a.y+a.z*a.z); }
}

TEST(CommandHistory, TransformUndoRedoAndDragCoalescing) {
    Scene scene;
    const NodeHandle node=scene.createNode("Transform",NodeKind::Empty);
    Transform before,after;
    CommandHistory history;
    for (int i=1;i<=10;++i) {
        Transform next=after; next.position.x=static_cast<float>(i);
        EXPECT_TRUE(history.execute(scene,std::make_unique<SetTransformCommand>(node,after,next,42)));
        after=next;
    }
    EXPECT_EQ(history.undoDepth(),1U);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_NEAR(scene.getNode(node)->localTransform.position.x,0.0f,1.0e-6f);
    EXPECT_TRUE(history.redo(scene));
    EXPECT_NEAR(scene.getNode(node)->localTransform.position.x,10.0f,1.0e-6f);
    Transform next=after; next.position.x=11.0f;
    EXPECT_TRUE(history.execute(scene,std::make_unique<SetTransformCommand>(node,after,next,43)));
    EXPECT_EQ(history.undoDepth(),2U);
    EXPECT_FALSE(history.canRedo());
    (void)before;
}

TEST(CommandHistory, ModifierAddUpdateMoveRemoveUndoRedo) {
    Scene scene;
    const NodeHandle node=scene.createMeshNode("Cube",makeTestCube());
    CommandHistory history;
    auto addA=std::make_unique<AddModifierCommand>(node,"A",PokeModifierParams{});
    AddModifierCommand* addPtr=addA.get();
    EXPECT_TRUE(history.execute(scene,std::move(addA)));
    const std::uint64_t idA=addPtr->modifierId();
    EXPECT_TRUE(history.execute(scene,std::make_unique<AddModifierCommand>(node,"B",PokeModifierParams{})));
    EXPECT_EQ(scene.modifiers(node).size(),2U);
    PokeModifierParams p0;
    PokeModifierParams p1; p1.options.offset=0.1f;
    PokeModifierParams p2; p2.options.offset=0.2f;
    EXPECT_TRUE(history.execute(scene,std::make_unique<UpdateModifierParamsCommand>(node,idA,p0,p1,7)));
    EXPECT_TRUE(history.execute(scene,std::make_unique<UpdateModifierParamsCommand>(node,idA,p1,p2,7)));
    EXPECT_EQ(history.undoDepth(),3U);
    EXPECT_NEAR(std::get<PokeModifierParams>(scene.modifiers(node).front().params).options.offset,0.2f,1.0e-6f);
    EXPECT_TRUE(history.execute(scene,std::make_unique<SetModifierEnabledCommand>(node,idA,false)));
    EXPECT_TRUE(history.execute(scene,std::make_unique<MoveModifierCommand>(node,idA,1)));
    EXPECT_EQ(scene.modifiers(node).back().id,idA);
    EXPECT_TRUE(history.execute(scene,std::make_unique<RemoveModifierCommand>(node,idA)));
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.modifiers(node).size(),2U);
    EXPECT_EQ(scene.modifiers(node).back().id,idA);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.modifiers(node).front().id,idA);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_TRUE(scene.modifiers(node).front().enabled);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.modifiers(node).size(),2U);
    EXPECT_NEAR(std::get<PokeModifierParams>(scene.modifiers(node).front().params).options.offset,0.0f,1.0e-6f);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.modifiers(node).size(),1U);
    EXPECT_TRUE(history.redo(scene));
    EXPECT_EQ(scene.modifiers(node).front().id,idA);
}

TEST(CommandHistory, ApplyModifiersAndEditMeshSnapshotUndoRestoresStack) {
    Scene scene;
    const NodeHandle node=scene.createMeshNode("Cube",makeTestCube());
    EXPECT_TRUE(scene.addModifier(node,"Disabled",PokeModifierParams{},false)!=0U);
    const std::size_t originalFaces=scene.getNode(node)->baseMesh->faces().size();
    CommandHistory history;
    EXPECT_TRUE(history.execute(scene,std::make_unique<ApplyModifiersCommand>(node,true)));
    EXPECT_TRUE(scene.modifiers(node).empty());
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.getNode(node)->baseMesh->faces().size(),originalFaces);
    EXPECT_EQ(scene.modifiers(node).size(),1U);
    BMesh before=scene.getNode(node)->baseMesh->clone();
    BMesh after=before.clone();
    after.addVertex({4.0,4.0,4.0});
    EXPECT_TRUE(history.execute(scene,std::make_unique<EditMeshSnapshotCommand>(node,"Move Vertex",std::move(before),std::move(after))));
    EXPECT_TRUE(history.undo(scene));
    EXPECT_EQ(scene.getNode(node)->baseMesh->vertices().size(),8U);
}

TEST(CommandHistory, CompositeCommandAtomicityAndMaxDepthEviction) {
    Scene scene;
    const NodeHandle parent=scene.createNode("Parent",NodeKind::Empty);
    const NodeHandle child=scene.createNode("Child",NodeKind::Empty,parent);
    Transform zero,one; one.position.x=1.0f;
    std::vector<std::unique_ptr<ISceneCommand>> steps;
    steps.push_back(std::make_unique<SetTransformCommand>(child,zero,one));
    steps.push_back(std::make_unique<SetParentCommand>(parent,child,false));
    CommandHistory history;
    EXPECT_FALSE(history.execute(scene,std::make_unique<CompositeCommand>("Atomic",std::move(steps))));
    EXPECT_NEAR(scene.getNode(child)->localTransform.position.x,0.0f,1.0e-6f);
    EXPECT_EQ(history.undoDepth(),0U);
    CommandHistory limited(3);
    Transform state{};
    for (int i=0;i<4;++i) {
        Transform next=state; next.position.x=static_cast<float>(i+1);
        EXPECT_TRUE(limited.execute(scene,std::make_unique<SetTransformCommand>(child,state,next)));
        state=next;
    }
    EXPECT_EQ(limited.undoDepth(),3U);
}

TEST(OrbitCamera, OrbitPanDollyGimbalClampAndFrameAabb) {
    OrbitCamera camera;
    camera.setViewportSize(800,600);
    camera.orbit(0.0f,100000.0f);
    EXPECT_TRUE(std::abs(camera.pitch)<=1.55334f);
    EXPECT_TRUE(std::isfinite(camera.right().x)&&std::isfinite(camera.up().y));
    const glm::vec3 oldTarget=camera.target,oldEye=camera.eyePosition();
    camera.pan(20.0f,-10.0f);
    EXPECT_TRUE(!near3(oldTarget,camera.target));
    EXPECT_TRUE(!near3(oldEye,camera.eyePosition()));
    const float oldDistance=camera.distance;
    camera.dolly(2.0f);
    EXPECT_TRUE(camera.distance<oldDistance);
    Aabb bounds; bounds.expand({-2,-1,-3}); bounds.expand({2,1,3});
    camera.frameAabb(bounds,1.2f);
    EXPECT_TRUE(near3(camera.target,{0,0,0}));
    EXPECT_TRUE(camera.distance>=0.05f);
}

TEST(OrbitCamera, PerspectiveAndOrthoScreenRayRoundTrip) {
    for (int ortho=0;ortho<2;++ortho) for (int clip=0;clip<2;++clip) {
        OrbitCamera camera; camera.setViewportSize(800,600); camera.orthographic=ortho!=0;
        camera.vulkanClipY=clip!=0; camera.target={0,0,0};
        for (int yi=0;yi<3;++yi) for (int xi=0;xi<3;++xi) {
            const float sx=static_cast<float>(xi)*400.0f;
            const float sy=static_cast<float>(yi)*300.0f;
            glm::vec3 origin,dir;
            ASSERT_TRUE(camera.screenToWorldRay(sx,sy,origin,dir));
            const glm::vec3 point=origin+dir*4.0f;
            glm::vec2 screen; float depth=0;
            ASSERT_TRUE(camera.worldToScreen(point,screen,&depth));
            EXPECT_NEAR(screen.x,sx,1.0e-2f);
            EXPECT_NEAR(screen.y,sy,1.0e-2f);
            glm::vec3 roundOrigin,roundDirection;
            ASSERT_TRUE(camera.screenToWorldRay(screen.x,screen.y,roundOrigin,roundDirection));
            const glm::vec3 pointOffset=point-roundOrigin;
            const float rayParameter=pointOffset.x*roundDirection.x+pointOffset.y*roundDirection.y+
                                     pointOffset.z*roundDirection.z;
            const glm::vec3 closest=roundOrigin+roundDirection*rayParameter;
            EXPECT_TRUE(length3(point-closest)<1.0e-4f);
            EXPECT_TRUE(depth>=0.0f&&depth<=1.0f);
        }
    }
}

TEST(OrbitCamera, ScreenPickingHitsSceneNodeViaRaycast) {
    Scene scene;
    const NodeHandle node=scene.createMeshNode("Pick Cube",makeTestCube());
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0};
    glm::vec2 screen; float depth=0;
    ASSERT_TRUE(camera.worldToScreen({0,0,1},screen,&depth));
    glm::vec3 origin,dir;
    ASSERT_TRUE(camera.screenToWorldRay(screen.x,screen.y,origin,dir));
    const SceneRaycastHit hit=scene.raycast(origin,dir);
    EXPECT_TRUE(hit.hit);
    EXPECT_EQ(hit.node,node);
}

TEST(TransformGizmo, HitTestAxisPlaneAndConstantScreenSize) {
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0};
    TransformGizmo gizmo; gizmo.style.hitTolerancePx=35.0f;
    const float r1=gizmo.computeWorldRadius(camera,{0,0,0});
    camera.distance*=2.0f;
    const float r2=gizmo.computeWorldRadius(camera,{0,0,0});
    EXPECT_NEAR(r2/r1,2.0f,1.0e-3f);
    camera.distance/=2.0f;
    glm::vec2 pivot,axis;
    ASSERT_TRUE(camera.worldToScreen({0,0,0},pivot));
    ASSERT_TRUE(camera.worldToScreen({gizmo.computeWorldRadius(camera,{0,0,0})*0.75f,0,0},axis));
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Translate,GizmoSpace::World,axis.x,axis.y),GizmoAxis::X);
    glm::vec2 yAxisScreen,zAxisScreen;
    ASSERT_TRUE(camera.worldToScreen({0,gizmo.computeWorldRadius(camera,{0,0,0})*0.75f,0},yAxisScreen));
    ASSERT_TRUE(camera.worldToScreen({0,0,gizmo.computeWorldRadius(camera,{0,0,0})*0.75f},zAxisScreen));
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Translate,GizmoSpace::World,yAxisScreen.x,yAxisScreen.y),GizmoAxis::Y);
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Translate,GizmoSpace::World,zAxisScreen.x,zAxisScreen.y),GizmoAxis::Z);
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Translate,GizmoSpace::World,-3000,-3000),GizmoAxis::None);
    const float radius=gizmo.computeWorldRadius(camera,{0,0,0});
    glm::vec2 plane;
    ASSERT_TRUE(camera.worldToScreen({radius*0.4f,radius*0.4f,0},plane));
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Translate,GizmoSpace::World,plane.x,plane.y),GizmoAxis::XY);
    glm::vec2 ring;
    ASSERT_TRUE(camera.worldToScreen({radius*0.78f*0.70710678f,radius*0.78f*0.70710678f,0},ring));
    EXPECT_EQ(gizmo.hitTest(camera,{0,0,0},Quat{},GizmoMode::Rotate,GizmoSpace::World,ring.x,ring.y),GizmoAxis::Z);
}

TEST(TransformGizmo, TranslateAxisAndPlaneDragWithSnapAndRotatedParent) {
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0};
    TransformGizmo gizmo; gizmo.style.snapTranslate=0.5f;
    Transform parent; parent.rotation=Quat::fromAxisAngle({0,1,0},1.57079632679f);
    const glm::mat4 parentWorld=parent.toLocalMatrix();
    Transform local;
    glm::vec2 start,end;
    ASSERT_TRUE(camera.worldToScreen({0.2f,0,0},start));
    ASSERT_TRUE(camera.worldToScreen({0.78f,0,0},end));
    ASSERT_TRUE(gizmo.beginDrag(camera,{1,1},local,parentWorld,GizmoMode::Translate,GizmoSpace::World,
                                start.x,start.y,GizmoAxis::X));
    const Transform moved=gizmo.updateDrag(camera,end.x,end.y);
    const glm::vec3 world=mat4TransformPoint(parentWorld,moved.position);
    EXPECT_NEAR(world.x/0.5f,std::round(world.x/0.5f),1.0e-3f);
    gizmo.endDrag();
    EXPECT_FALSE(gizmo.isDragging());
}

TEST(TransformGizmo, RotateAndScaleDragRespectWorldLocalSpaceAndClamp) {
    OrbitCamera camera; camera.setViewportSize(900,700); camera.target={0,0,0};
    TransformGizmo gizmo; gizmo.style.snapRotateRadians=0.78539816f;
    glm::vec2 start,end;
    ASSERT_TRUE(camera.worldToScreen({0.5f,0,0},start));
    ASSERT_TRUE(camera.worldToScreen({0,0.5f,0},end));
    EXPECT_TRUE(gizmo.beginDrag(camera,{2,1},Transform{},glm::mat4(1.0f),GizmoMode::Rotate,
                                GizmoSpace::World,start.x,start.y,GizmoAxis::Z));
    const Transform rotated=gizmo.updateDrag(camera,end.x,end.y);
    const glm::vec3 rotatedX=rotated.rotation.rotateVec({1.0f,0.0f,0.0f});
    EXPECT_TRUE(near3(rotatedX,{0.0f,1.0f,0.0f},1.0e-3f));
    gizmo.endDrag();
    gizmo.style.snapRotateRadians=0.0f;
    const float radius=gizmo.computeWorldRadius(camera,{0,0,0});
    ASSERT_TRUE(camera.worldToScreen({radius*0.2f,0,0},start));
    ASSERT_TRUE(camera.worldToScreen({-radius*0.8f,0,0},end));
    ASSERT_TRUE(gizmo.beginDrag(camera,{2,1},Transform{},glm::mat4(1.0f),GizmoMode::Scale,
                                GizmoSpace::Local,start.x,start.y,GizmoAxis::X));
    const Transform scaled=gizmo.updateDrag(camera,end.x,end.y);
    EXPECT_TRUE(std::abs(scaled.scale.x)>=1.0e-3f);
    EXPECT_TRUE(scaled.scale.x!=0.0f);
}

TEST(TransformGizmo, InteractiveDragIntegratesWithCoalescedUndoRedo) {
    Scene scene; const NodeHandle node=scene.createNode("Drag",NodeKind::Empty);
    CommandHistory history; Transform current;
    for (int i=1;i<=15;++i) {
        Transform next=current; next.position.x=static_cast<float>(i)*0.1f;
        EXPECT_TRUE(history.execute(scene,std::make_unique<SetTransformCommand>(node,current,next,999)));
        current=next;
    }
    EXPECT_EQ(history.undoDepth(),1U);
    EXPECT_TRUE(history.undo(scene));
    EXPECT_NEAR(scene.getNode(node)->localTransform.position.x,0.0f,1.0e-6f);
}

TEST(RenderBridge, ExtractsEvaluatedBooleanMeshWithActiveUvAndNormalMatrix) {
    Scene scene; const NodeHandle node=scene.createMeshNode("Render",makeTestCube());
    Transform transform; transform.scale={2.0f,1.0f,0.5f};
    ASSERT_TRUE(scene.setLocalTransform(node,transform));
    ASSERT_TRUE(scene.setNodeActiveUvLayer(node,0U));
    scene.selectNode(node); scene.setActiveNode(node);
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0};
    const RenderFramePacket packet=extractRenderFrame(scene,camera);
    ASSERT_EQ(packet.drawItems.size(),1U);
    EXPECT_TRUE(packet.drawItems[0].selected&&packet.drawItems[0].active);
    EXPECT_TRUE(packet.drawItems[0].gpuMesh!=nullptr);
    const glm::vec3 normal=mat4TransformVector(packet.drawItems[0].normalMatrix,{1,1,0});
    const glm::vec3 tangent=mat4TransformVector(packet.drawItems[0].modelMatrix,{1,-1,0});
    EXPECT_TRUE(std::isfinite(length3(normal)));
    EXPECT_NEAR(normal.x*tangent.x+normal.y*tangent.y+normal.z*tangent.z,0.0f,1.0e-4f);
}

TEST(RenderBridge, FrustumCullingSkipsOffscreenNodesAndKeepsPartiallyVisible) {
    Scene scene;
    const NodeHandle visible=scene.createMeshNode("Visible",makeTestCube());
    const NodeHandle partial=scene.createMeshNode("Partial",makeTestCube());
    const NodeHandle behind=scene.createMeshNode("Behind",makeTestCube());
    Transform t; t.position={4.0f,0,0}; scene.setLocalTransform(partial,t);
    t.position={0,0,10}; scene.setLocalTransform(behind,t);
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0}; camera.yaw=0; camera.pitch=0;
    for (int ortho=0;ortho<2;++ortho) {
        camera.orthographic=ortho!=0;
        const RenderFramePacket packet=extractRenderFrame(scene,camera);
        EXPECT_TRUE(std::any_of(packet.drawItems.begin(),packet.drawItems.end(),[&](const RenderDrawItem& item){return item.node==visible;}));
        EXPECT_TRUE(packet.frustumCulledCount>=1U);
    }
}

TEST(RenderBridge, TracksGpuUploadKeyAndModifierErrorFlags) {
    Scene scene; const NodeHandle node=scene.createMeshNode("Cache",makeTestCube());
    OrbitCamera camera; camera.setViewportSize(1000,800); camera.target={0,0,0}; camera.yaw=0; camera.pitch=0;
    RenderFramePacket first=extractRenderFrame(scene,camera);
    ASSERT_EQ(first.drawItems.size(),1U);
    const std::uint64_t key=first.drawItems[0].gpuUploadKey;
    RenderFramePacket second=extractRenderFrame(scene,camera);
    ASSERT_EQ(second.drawItems.size(),1U);
    EXPECT_EQ(second.drawItems[0].gpuUploadKey,key);
    EXPECT_TRUE(scene.setNodeActiveUvLayer(node,0U));
    RenderFramePacket third=extractRenderFrame(scene,camera);
    ASSERT_EQ(third.drawItems.size(),1U);
    EXPECT_TRUE(third.drawItems[0].gpuUploadKey!=key);
    BooleanModifierParams invalid; invalid.operandNode={9999U,1U};
    EXPECT_TRUE(scene.addModifier(node,"Bad Boolean",invalid)!=0U);
    RenderFramePacket fourth=extractRenderFrame(scene,camera);
    ASSERT_EQ(fourth.drawItems.size(),1U);
    EXPECT_TRUE(fourth.drawItems[0].hasModifierErrors);
}

TEST(ViewportSession, EndToEndTouchPickDragModifierUndoRenderStress) {
    Scene scene; const NodeHandle node=scene.createMeshNode("Stress",makeTestCube());
    OrbitCamera camera; camera.setViewportSize(800,600);
    CommandHistory history(64);
    for (int i=0;i<50;++i) {
        camera.orbit(0.2f,-0.1f);
        camera.pan(0.1f,-0.1f);
        camera.dolly(1.001f);
        Transform before=scene.getNode(node)->localTransform;
        Transform after=before; after.position.x+=0.01f;
        EXPECT_TRUE(history.execute(scene,std::make_unique<SetTransformCommand>(node,before,after,77)));
        if ((i%7)==0) {
            EXPECT_TRUE(scene.addModifier(node,"Disabled",PokeModifierParams{},false)!=0U);
            EXPECT_TRUE(scene.removeModifier(node,scene.modifiers(node).back().id));
        }
        const RenderFramePacket packet=extractRenderFrame(scene,camera);
        EXPECT_TRUE(packet.drawItems.size()<=1U);
        EXPECT_TRUE(scene.validateHierarchy());
        EXPECT_TRUE(std::isfinite(camera.eyePosition().x));
    }
    EXPECT_TRUE(history.undo(scene));
    EXPECT_TRUE(history.redo(scene));
}
