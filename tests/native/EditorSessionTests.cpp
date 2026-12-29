#include "aether/editor/EditorSession.hpp"
#include "aether/geometry/BooleanOps.hpp"
#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/ModifierStack.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <string>
#include <utility>
#include <vector>

using namespace aether::editor;
using namespace aether::geometry;
using namespace aether::scene;

namespace {
constexpr float kEpsilon=1.0e-4f;

float volume(const BMesh& mesh){
    double sum=0.0;
    for(const BMFace* face:mesh.faces()){
        if(!face||!face->loop||face->degree<3U)continue;
        std::vector<glm::dvec3> points;
        const BMLoop* loop=face->loop;
        for(std::uint32_t i=0;i<face->degree;++i,loop=loop->next)points.push_back(loop->vert->co);
        for(std::size_t i=1;i+1<points.size();++i){
            const glm::dvec3 cross=glm::cross(points[i],points[i+1U]);
            sum+=glm::dot(points[0],cross)/6.0;
        }
    }
    return static_cast<float>(sum);
}
bool finiteUvs(const BMesh& mesh){
    for(const BMFace* face:mesh.faces()){
        if(!face||!face->loop)return false;
        const BMLoop* loop=face->loop;
        for(std::uint32_t i=0;i<face->degree;++i,loop=loop->next){
            if(loop->uv.empty())return false;
            for(const glm::dvec2& uv:loop->uv){
                if(!std::isfinite(uv.x)||!std::isfinite(uv.y)||uv.x<0.0||uv.x>1.0||uv.y<0.0||uv.y>1.0)return false;
            }
        }
    }
    return true;
}
bool finiteOverlays(const OverlayDrawList& overlays){
    const auto check=[](const std::vector<OverlayVertex>& vertices){
        for(const auto& v:vertices){
            if(!std::isfinite(v.position.x)||!std::isfinite(v.position.y)||!std::isfinite(v.position.z)||
               !std::isfinite(v.color.x)||!std::isfinite(v.color.y)||!std::isfinite(v.color.z)||!std::isfinite(v.color.w))return false;
        }
        return true;
    };
    if(!check(overlays.depthTestedLines)||!check(overlays.xrayLines)||!check(overlays.xrayTriangles))return false;
    for(std::uint32_t index:overlays.xrayTriangleIndices)if(index>=overlays.xrayTriangles.size())return false;
    return true;
}
BMFace* topFace(BMesh& mesh){
    BMFace* best=nullptr;
    for(BMFace* face:mesh.faces())if(face->normal.y>0.9&&(best==nullptr||face->normal.y>best->normal.y))best=face;
    return best;
}
glm::vec3 faceCenterWorld(const BMFace& face,const glm::mat4& world){
    glm::vec3 center{0.0f};const BMLoop* loop=face.loop;
    for(std::uint32_t i=0;i<face.degree;++i,loop=loop->next){
        const glm::vec3 local{static_cast<float>(loop->vert->co.x),static_cast<float>(loop->vert->co.y),static_cast<float>(loop->vert->co.z)};
        const glm::vec3 p=mat4TransformPoint(world,local);center.x+=p.x;center.y+=p.y;center.z+=p.z;
    }
    const float inv=1.0f/static_cast<float>(face.degree);center.x*=inv;center.y*=inv;center.z*=inv;return center;
}
PointerEvent pointer(PointerAction action,float x,float y,std::int32_t id=0){
    PointerEvent event;event.action=action;event.pointers.push_back({id,x,y});return event;
}
void sendGizmoTranslateDrag(EditorSession& session,NodeHandle node){
    session.scene().updateWorldTransforms();
    const SceneNodeData* data=session.scene().getNode(node);
    const glm::vec3 pivot=mat4TransformPoint(session.scene().worldMatrix(node),data->localTransform.position);
    const float radius=session.gizmo().computeWorldRadius(session.camera(),pivot);
    glm::vec2 startScreen,endScreen;
    (void)session.camera().worldToScreen({pivot.x+radius*0.72f,pivot.y,pivot.z},startScreen);
    (void)session.camera().worldToScreen({pivot.x+radius*0.72f+0.45f,pivot.y,pivot.z},endScreen);
    (void)session.handlePointerEvent(pointer(PointerAction::Down,startScreen.x,startScreen.y));
    for(int i=1;i<=8;++i){
        const float t=static_cast<float>(i)/8.0f;
        const float x=startScreen.x+(endScreen.x-startScreen.x)*t;
        const float y=startScreen.y+(endScreen.y-startScreen.y)*t;
        (void)session.handlePointerEvent(pointer(PointerAction::Move,x,y));
    }
    (void)session.handlePointerEvent(pointer(PointerAction::Up,endScreen.x,endScreen.y));
}
}

TEST(PrimitiveFactory, AllClosedPrimitivesAreOutwardManifoldWithFiniteUVs){
    const BMesh cube=createCube();
    EXPECT_EQ(cube.vertices().size(),8U);EXPECT_EQ(cube.edges().size(),12U);EXPECT_EQ(cube.faces().size(),6U);
    std::array<BMesh,6> meshes{createCube(),createBox(1.5f,2.0f,0.75f),createCylinder(),
                               createUvSphere(),createCone(),createTorus()};
    for(const BMesh& mesh:meshes){
        const TopologyReport topology=mesh.validateTopology();
        EXPECT_TRUE(topology.is_valid);
        EXPECT_EQ(topology.boundary_edges,0U);
        EXPECT_EQ(topology.non_manifold_edges,0U);
        EXPECT_EQ(topology.winding_conflicts,0U);
        EXPECT_EQ(topology.degenerate_faces,0U);
        EXPECT_TRUE(volume(mesh)>0.0f);
        EXPECT_TRUE(finiteUvs(mesh));
    }
    const BMesh torus=createTorus();
    const auto topology=torus.validateTopology();
    EXPECT_EQ(static_cast<int>(torus.vertices().size())-static_cast<int>(torus.edges().size())+
              static_cast<int>(torus.faces().size()),0);
    EXPECT_EQ(topology.boundary_edges,0U);
    const BMesh plane=createPlane(2.0f,3);
    EXPECT_EQ(plane.faces().size(),9U);
    for(const BMFace* face:plane.faces())EXPECT_TRUE(face->normal.y>0.99);
}

TEST(PrimitiveFactory, PrimitivesWorkDirectlyInExactBooleanOps){
    BMesh sphere=createUvSphere(0.8f,8,12);
    BMesh cube=createCube(1.0f);
    const BooleanResult first=computeBoolean(sphere,cube,BooleanOperation::Difference);
    EXPECT_TRUE(first.ok);
    if(first.ok){
        const auto report=first.mesh.validateTopology();
        EXPECT_TRUE(report.is_valid);EXPECT_EQ(report.boundary_edges,0U);EXPECT_EQ(report.winding_conflicts,0U);
        EXPECT_TRUE(volume(first.mesh)>0.0f);
    }
    BMesh cylinder=createCylinder(0.55f,1.2f,12);
    BMesh box=createBox(0.8f,0.8f,0.8f);
    const BooleanResult second=computeBoolean(cylinder,box,BooleanOperation::Difference);
    EXPECT_TRUE(second.ok);
    if(second.ok){const auto report=second.mesh.validateTopology();EXPECT_TRUE(report.is_valid);EXPECT_EQ(report.boundary_edges,0U);}
}

TEST(ViewportOverlayBuilder, GeneratesWorldAxesWireframeAndSeamHighlights){
    Scene scene;BMesh mesh=createCube();
    ASSERT_EQ(mesh.edges().size(),12U);
    mesh.edges()[0]->seam=true;mesh.edges()[1]->crease=1.0f;
    const NodeHandle node=scene.createMeshNode("Overlay Cube",std::move(mesh));scene.selectNode(node,false);
    OrbitCamera camera;camera.setViewportSize(1000,800);TransformGizmo gizmo;
    OverlayState state;state.toolMode=ToolMode::Select;
    OverlayBuildOptions options;options.showGizmo=false;
    const OverlayDrawList overlays=buildViewportOverlays(scene,camera,gizmo,state,options);
    EXPECT_GE(overlays.depthTestedLines.size(),30U);
    EXPECT_TRUE(finiteOverlays(overlays));
    bool seam=false,crease=false;
    for(const auto& vertex:overlays.depthTestedLines){
        seam=seam||(vertex.color.x>0.9f&&vertex.color.y<0.3f&&vertex.color.z<0.2f);
        crease=crease||(vertex.color.x>0.8f&&vertex.color.z>0.8f&&vertex.color.y<0.4f);
    }
    EXPECT_TRUE(seam);EXPECT_TRUE(crease);
}

TEST(ViewportOverlayBuilder, GeneratesGizmoGeometryForAllThreeToolsAndHighlightsActive){
    Scene scene;const NodeHandle node=scene.createMeshNode("Gizmo Cube",createCube());scene.selectNode(node,false);
    OrbitCamera camera;camera.setViewportSize(1000,800);TransformGizmo gizmo;
    OverlayBuildOptions options;options.showWorldAxes=false;options.showSelectedWireframe=false;
    OverlayState state;state.activeAxis=GizmoAxis::X;
    state.toolMode=ToolMode::Translate;
    const auto translate=buildViewportOverlays(scene,camera,gizmo,state,options);
    EXPECT_TRUE(!translate.xrayLines.empty());EXPECT_TRUE(!translate.xrayTriangles.empty());
    EXPECT_EQ(translate.xrayTriangleIndices.size()%3U,0U);EXPECT_TRUE(finiteOverlays(translate));
    bool highlighted=false;for(const auto& v:translate.xrayLines)highlighted=highlighted||(v.color.x==1.0f&&v.color.y>0.9f&&v.color.z>0.1f);
    EXPECT_TRUE(highlighted);
    state.toolMode=ToolMode::Rotate;
    const auto rotate=buildViewportOverlays(scene,camera,gizmo,state,options);
    EXPECT_TRUE(rotate.xrayLines.size()>=288U);EXPECT_TRUE(finiteOverlays(rotate));
    state.toolMode=ToolMode::Scale;
    const auto scale=buildViewportOverlays(scene,camera,gizmo,state,options);
    EXPECT_TRUE(!scale.xrayLines.empty());EXPECT_TRUE(!scale.xrayTriangles.empty());EXPECT_TRUE(finiteOverlays(scale));
}

TEST(ViewportOverlayBuilder, WireframeReflectsEvaluatedLiveBooleanMesh){
    Scene scene;const NodeHandle target=scene.createMeshNode("Target",createCube(1.5f));
    const NodeHandle operand=scene.createMeshNode("Operand",createUvSphere(0.9f,8,12));
    BooleanModifierParams params;params.operation=BooleanOperation::Difference;params.operandNode=operand;
    EXPECT_TRUE(scene.addModifier(target,"Live Difference",params,true)!=0U);
    scene.selectNode(target,false);(void)scene.evaluateNode(target);
    const BMesh* evaluated=scene.evaluatedMesh(target);
    ASSERT_TRUE(evaluated!=nullptr);
    EXPECT_TRUE(evaluated->edges().size()>scene.getNode(target)->baseMesh->edges().size());
    OrbitCamera camera;camera.setViewportSize(1000,800);TransformGizmo gizmo;
    OverlayState state;state.toolMode=ToolMode::Select;OverlayBuildOptions options;options.showGizmo=false;options.showWorldAxes=false;
    const auto overlays=buildViewportOverlays(scene,camera,gizmo,state,options);
    EXPECT_EQ(overlays.depthTestedLines.size(),evaluated->edges().size()*2U);
}

TEST(EditorSession, TouchHudRectBlocksSceneOrbitAndPicking){
    EditorSession session;session.setViewportSize(1000,800);
    const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    session.scene().clearSelection();
    session.setHudRects({HudRect{1,800,600,1000,800,true}});
    const float yaw=session.camera().yaw,pitch=session.camera().pitch;
    EXPECT_EQ(session.handlePointerEvent(pointer(PointerAction::Down,900,700)),GestureResult::ConsumedByHud);
    EXPECT_EQ(session.handlePointerEvent(pointer(PointerAction::Move,500,300)),GestureResult::ConsumedByHud);
    EXPECT_EQ(session.handlePointerEvent(pointer(PointerAction::Up,500,300)),GestureResult::ConsumedByHud);
    EXPECT_NEAR(session.camera().yaw,yaw,kEpsilon);EXPECT_NEAR(session.camera().pitch,pitch,kEpsilon);
    EXPECT_TRUE(session.scene().selectedNodes().empty());EXPECT_TRUE(node.valid());
}

TEST(EditorSession, OneFingerTapSelectsNodeAndMissClearsSelection){
    EditorSession session;session.setViewportSize(1000,800);
    Transform left;left.position={-1.2f,0,0};const NodeHandle first=session.spawnPrimitive(PrimitiveKind::Cube,"Left",left);
    Transform right;right.position={1.2f,0,0};(void)session.spawnPrimitive(PrimitiveKind::Cube,"Right",right);
    session.scene().clearSelection();session.scene().updateWorldTransforms();
    glm::vec2 screen;ASSERT_TRUE(session.camera().worldToScreen({-1.2f,0,0},screen));
    (void)session.handlePointerEvent(pointer(PointerAction::Down,screen.x,screen.y));
    EXPECT_EQ(session.handlePointerEvent(pointer(PointerAction::Up,screen.x,screen.y)),GestureResult::SelectionPick);
    ASSERT_EQ(session.scene().selectedNodes().size(),1U);EXPECT_EQ(session.scene().activeNode(),first);
    (void)session.handlePointerEvent(pointer(PointerAction::Down,30,30));
    (void)session.handlePointerEvent(pointer(PointerAction::Up,30,30));
    EXPECT_TRUE(session.scene().selectedNodes().empty());
}

TEST(EditorSession, OneFingerDragOnEmptySpaceOrbitsCamera){
    EditorSession session;session.setViewportSize(1000,800);session.setToolMode(ToolMode::Select);
    const float yaw=session.camera().yaw,pitch=session.camera().pitch;
    (void)session.handlePointerEvent(pointer(PointerAction::Down,800,650));
    GestureResult result=GestureResult::Ignored;
    for(int i=1;i<=5;++i)result=session.handlePointerEvent(pointer(PointerAction::Move,800.0f+16.0f*i,650.0f+5.0f*i));
    (void)session.handlePointerEvent(pointer(PointerAction::Up,880,675));
    EXPECT_EQ(result,GestureResult::CameraOrbit);
    EXPECT_TRUE(std::abs(session.camera().yaw-yaw)>0.1f||std::abs(session.camera().pitch-pitch)>0.01f);
    EXPECT_TRUE(session.scene().selectedNodes().empty());
}

TEST(EditorSession, TwoFingerPinchAndDragDrivesPanAndDollyWithoutJump){
    EditorSession session;session.setViewportSize(1000,800);
    const float distance=session.camera().distance;const glm::vec3 target=session.camera().target;
    PointerEvent down;down.action=PointerAction::Down;down.pointers={{1,400,400},{2,600,400}};
    EXPECT_EQ(session.handlePointerEvent(down),GestureResult::CameraPanZoom);
    PointerEvent move;move.action=PointerAction::Move;move.pointers={{1,330,420},{2,670,420}};
    EXPECT_EQ(session.handlePointerEvent(move),GestureResult::CameraPanZoom);
    EXPECT_TRUE(session.camera().distance<distance);
    EXPECT_TRUE(std::abs(session.camera().target.x-target.x)>1.0e-4f||std::abs(session.camera().target.y-target.y)>1.0e-4f);
    const float yaw=session.camera().yaw;
    PointerEvent one;one.action=PointerAction::Up;one.pointers={{2,670,420}};one.changedIndex=0;
    (void)session.handlePointerEvent(one);
    (void)session.handlePointerEvent(pointer(PointerAction::Move,900,700,2));
    EXPECT_NEAR(session.camera().yaw,yaw,kEpsilon);
}

TEST(EditorSession, OneFingerGizmoTranslateDragCoalescesIntoSingleUndoStep){
    EditorSession session;session.setViewportSize(1000,800);session.gizmo().style.hitTolerancePx=40.0f;
    const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    const glm::vec3 before=session.scene().getNode(node)->localTransform.position;
    sendGizmoTranslateDrag(session,node);
    const glm::vec3 after=session.scene().getNode(node)->localTransform.position;
    EXPECT_TRUE(std::abs(after.x-before.x)>1.0e-3f);
    EXPECT_EQ(session.commandHistory().undoDepth(),1U);
    EXPECT_TRUE(session.undo());
    EXPECT_NEAR(session.scene().getNode(node)->localTransform.position.x,before.x,kEpsilon);
    EXPECT_TRUE(session.redo());
    EXPECT_NEAR(session.scene().getNode(node)->localTransform.position.x,after.x,kEpsilon);
}

TEST(EditorSession, TwoFingerInterruptsActiveGizmoDragSafely){
    EditorSession session;session.setViewportSize(1000,800);session.gizmo().style.hitTolerancePx=40.0f;
    const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    session.scene().updateWorldTransforms();const glm::vec3 pivot=mat4TransformPoint(session.scene().worldMatrix(node),{0,0,0});
    const float radius=session.gizmo().computeWorldRadius(session.camera(),pivot);glm::vec2 start;
    ASSERT_TRUE(session.camera().worldToScreen({pivot.x+radius*0.72f,pivot.y,pivot.z},start));
    (void)session.handlePointerEvent(pointer(PointerAction::Down,start.x,start.y));
    EXPECT_TRUE(session.gizmo().isDragging());
    PointerEvent second;second.action=PointerAction::Move;second.pointers={{0,start.x,start.y},{1,start.x+30,start.y}};
    EXPECT_EQ(session.handlePointerEvent(second),GestureResult::CameraPanZoom);
    EXPECT_FALSE(session.gizmo().isDragging());
    EXPECT_TRUE(session.commandHistory().undoDepth()<=1U);
}

TEST(EditorSession, EditModeFacePickExtrudeInsetPokeAndUndoRedo){
    EditorSession session;session.setViewportSize(1000,800);const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    session.setInteractionMode(InteractionMode::Edit);
    SceneNodeData* data=session.scene().getNode(node);ASSERT_TRUE(data&&data->baseMesh);
    BMFace* face=topFace(*data->baseMesh);ASSERT_TRUE(face!=nullptr);
    glm::vec2 screen;ASSERT_TRUE(session.camera().worldToScreen(faceCenterWorld(*face,data->worldMatrix),screen));
    EXPECT_TRUE(session.editSelection().pickSubElement(session.scene(),session.camera(),SubElementMode::Face,screen.x,screen.y,false));
    EXPECT_EQ(session.editSelection().faces().size(),1U);
    EXPECT_TRUE(session.editExtrudeSelectedFaces(0.5f));
    data=session.scene().getNode(node);ASSERT_TRUE(data&&data->baseMesh);
    face=topFace(*data->baseMesh);ASSERT_TRUE(face!=nullptr);session.editSelection().selectFace(data->baseMesh->handle(face));
    EXPECT_TRUE(session.editInsetSelectedFaces(0.1f,0.0f));
    data=session.scene().getNode(node);face=topFace(*data->baseMesh);ASSERT_TRUE(face!=nullptr);
    session.editSelection().selectFace(data->baseMesh->handle(face));
    EXPECT_TRUE(session.editPokeSelectedFaces(0.1f));
    EXPECT_EQ(session.commandHistory().undoDepth(),3U);
    EXPECT_TRUE(session.undo());EXPECT_TRUE(session.undo());EXPECT_TRUE(session.undo());
    data=session.scene().getNode(node);ASSERT_TRUE(data&&data->baseMesh);
    EXPECT_EQ(data->baseMesh->faces().size(),6U);EXPECT_NEAR(volume(*data->baseMesh),1.0f,1.0e-3f);
    EXPECT_TRUE(session.redo());EXPECT_TRUE(session.redo());EXPECT_TRUE(session.redo());
}

TEST(EditorSession, EditModeEdgePickAndUndoableBevel){
    EditorSession session;session.setViewportSize(1000,800);const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    session.setInteractionMode(InteractionMode::Edit);session.setSubElementMode(SubElementMode::Edge);
    SceneNodeData* data=session.scene().getNode(node);ASSERT_TRUE(data&&data->baseMesh);
    BMEdge* edge=data->baseMesh->edges().front();
    const glm::vec3 local{static_cast<float>((edge->v0->co.x+edge->v1->co.x)*0.5),
                          static_cast<float>((edge->v0->co.y+edge->v1->co.y)*0.5),
                          static_cast<float>((edge->v0->co.z+edge->v1->co.z)*0.5)};
    glm::vec2 screen;ASSERT_TRUE(session.camera().worldToScreen(mat4TransformPoint(data->worldMatrix,local),screen));
    EXPECT_TRUE(session.editSelection().pickSubElement(session.scene(),session.camera(),SubElementMode::Edge,screen.x,screen.y,false,16.0f));
    const std::size_t before=data->baseMesh->faces().size();
    EXPECT_TRUE(session.editBevelSelectedEdges(0.12f,2));
    data=session.scene().getNode(node);EXPECT_TRUE(data->baseMesh->faces().size()>before);
    EXPECT_TRUE(data->baseMesh->validateTopology().is_valid);
    EXPECT_TRUE(session.undo());EXPECT_EQ(session.scene().getNode(node)->baseMesh->faces().size(),6U);
}

TEST(EditorSession, EditModeVertexDragTranslatesVertexWithSingleUndo){
    EditorSession session;session.setViewportSize(1000,800);const NodeHandle node=session.spawnPrimitive(PrimitiveKind::Cube);
    session.setInteractionMode(InteractionMode::Edit);
    SceneNodeData* data=session.scene().getNode(node);ASSERT_TRUE(data&&data->baseMesh);
    BMVert* vertex=data->baseMesh->vertices().front();const VertHandle vertexHandle=data->baseMesh->handle(vertex);const glm::dvec3 before=vertex->co;
    session.editSelection().selectVertex(vertexHandle);
    EXPECT_TRUE(session.editTranslateSelectedVertices({0.25f,0.0f,0.0f}));
    data=session.scene().getNode(node);BMVert* moved=data->baseMesh->resolve(vertexHandle);
    EXPECT_NEAR(moved->co.x,before.x+0.25,1.0e-5);
    EXPECT_EQ(session.commandHistory().undoDepth(),1U);
    EXPECT_TRUE(session.undo());
    data=session.scene().getNode(node);EXPECT_NEAR(data->baseMesh->vertices().front()->co.x,before.x,1.0e-5);
}

TEST(EditorSession, BuildRenderFrameCombinesSceneOverlaysGridAndHudSnapshot){
    EditorSession session;session.setViewportSize(1000,800);
    const NodeHandle target=session.spawnPrimitive(PrimitiveKind::Cube);
    Transform operandTransform;operandTransform.scale={0.7f,0.7f,0.7f};
    const NodeHandle operand=session.spawnPrimitive(PrimitiveKind::UvSphere,"Operand",operandTransform);
    BooleanModifierParams params;params.operation=BooleanOperation::Difference;params.operandNode=operand;
    EXPECT_TRUE(session.addModifierUndoable(target,"Live Boolean",params)!=0U);
    session.scene().selectNode(target,false);
    const ViewportRenderPacket packet=session.buildRenderFrame();
    EXPECT_TRUE(!packet.scenePacket.drawItems.empty());EXPECT_TRUE(!packet.overlays.depthTestedLines.empty());
    EXPECT_TRUE(packet.grid.visible);EXPECT_TRUE(packet.hud.canUndo);EXPECT_EQ(packet.hud.selectedNodeCount,1U);
    EXPECT_EQ(packet.hud.modifierErrorCount,0U);
}

TEST(EditorSession, EndToEndMobileSculptAndModelingStress50Steps){
    EditorSession session;session.setViewportSize(960,720);
    const NodeHandle cube=session.spawnPrimitive(PrimitiveKind::Cube);
    Transform cylinderTransform;cylinderTransform.position={1.2f,0.0f,0.0f};
    const NodeHandle cylinder=session.spawnPrimitive(PrimitiveKind::Cylinder,"Cylinder",cylinderTransform);
    Transform sphereTransform;sphereTransform.position={-1.2f,0.0f,0.0f};
    const NodeHandle sphere=session.spawnPrimitive(PrimitiveKind::UvSphere,"Sphere",sphereTransform);
    EXPECT_TRUE(cube.valid()&&cylinder.valid()&&sphere.valid());
    BooleanModifierParams booleanParams;booleanParams.operation=BooleanOperation::Difference;booleanParams.operandNode=cylinder;
    EXPECT_TRUE(session.addModifierUndoable(cube,"Live Difference",booleanParams)!=0U);
    session.camera().orbit(12.0f,-6.0f);session.camera().pan(8.0f,-4.0f);session.camera().dolly(1.1f);
    session.setInteractionMode(InteractionMode::Edit);
    SceneNodeData* data=session.scene().getNode(cube);ASSERT_TRUE(data&&data->baseMesh);
    BMFace* face=topFace(*data->baseMesh);ASSERT_TRUE(face!=nullptr);
    session.editSelection().selectFace(data->baseMesh->handle(face));
    EXPECT_TRUE(session.editExtrudeSelectedFaces(0.12f));
    for(int i=0;i<12;++i){
        if(i%3==0) (void)session.buildRenderFrame();
        if(i%4==0) (void)session.undo();
        if(i%4==1) (void)session.redo();
    }
    session.setInteractionMode(InteractionMode::Object);
    EXPECT_TRUE(session.applyAllModifiersUndoable(cube));
    for(int i=0;i<20;++i){
        const auto packet=session.buildRenderFrame();EXPECT_TRUE(finiteOverlays(packet.overlays));
        session.camera().orbit(0.1f,-0.05f);
    }
    EXPECT_TRUE(session.scene().validateHierarchy());
    for(const NodeHandle handle:session.scene().nodes()){
        const SceneNodeData* node=session.scene().getNode(handle);
        if(node&&node->baseMesh){
            EXPECT_TRUE(node->baseMesh->validate().valid);
            for(const BMVert* vertex:node->baseMesh->vertices())
                EXPECT_TRUE(std::isfinite(vertex->co.x)&&std::isfinite(vertex->co.y)&&std::isfinite(vertex->co.z));
        }
    }
}
