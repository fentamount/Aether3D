#include "aether/editor/EditorSession.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "aether/geometry/MeshCleanupOps.hpp"
#include "aether/geometry/ModelingOps.hpp"
#include "aether/scene/Transform.hpp"

namespace aether::editor {
namespace {
float lengthSquared2(glm::vec2 a,glm::vec2 b){const float x=a.x-b.x,y=a.y-b.y;return x*x+y*y;}
glm::vec3 subtract3(glm::vec3 a,glm::vec3 b){return {a.x-b.x,a.y-b.y,a.z-b.z};}
float distance2(glm::vec2 a,glm::vec2 b){return std::sqrt(lengthSquared2(a,b));}
std::string defaultPrimitiveName(PrimitiveKind kind){
    switch(kind){
        case PrimitiveKind::Cube:return "Cube";
        case PrimitiveKind::Box:return "Box";
        case PrimitiveKind::Plane:return "Plane";
        case PrimitiveKind::Cylinder:return "Cylinder";
        case PrimitiveKind::UvSphere:return "UV Sphere";
        case PrimitiveKind::Cone:return "Cone";
        case PrimitiveKind::Torus:return "Torus";
    }
    return "Mesh";
}
}

bool HudRect::contains(float x,float y) const {
    return enabled&&std::isfinite(x)&&std::isfinite(y)&&
        x>=std::min(minX,maxX)&&x<=std::max(minX,maxX)&&
        y>=std::min(minY,maxY)&&y<=std::max(minY,maxY);
}

EditorSession::EditorSession(std::size_t maxUndoDepth):history_(maxUndoDepth){}

void EditorSession::setViewportSize(std::uint32_t width,std::uint32_t height){camera_.setViewportSize(width,height);}
void EditorSession::setHudRects(std::vector<HudRect> rects){hudRects_=std::move(rects);}
void EditorSession::setInteractionMode(InteractionMode mode){
    if(mode==InteractionMode::Edit){
        const scene::SceneNodeData* node=scene_.getNode(scene_.activeNode());
        if(!node||node->kind!=scene::NodeKind::Mesh||!node->baseMesh){interactionMode_=InteractionMode::Object;return;}
        interactionMode_=InteractionMode::Edit;
        editSelection_.setTargetNode(node->handle);
        editSelection_.pruneStale(*node->baseMesh);
    }else{
        interactionMode_=InteractionMode::Object;
        editSelection_.clear();
        editSelection_.setTargetNode({});
    }
}
void EditorSession::setToolMode(ToolMode tool){toolMode_=tool;}
void EditorSession::setGizmoSpace(scene::GizmoSpace space){gizmoSpace_=space;}
void EditorSession::setSubElementMode(SubElementMode sub){subElementMode_=sub;}
void EditorSession::setSnapSettings(float translateStep,float rotateRadiansStep,float scaleStep){
    gizmo_.style.snapTranslate=std::isfinite(translateStep)?std::max(0.0f,translateStep):0.0f;
    gizmo_.style.snapRotateRadians=std::isfinite(rotateRadiansStep)?std::max(0.0f,rotateRadiansStep):0.0f;
    gizmo_.style.snapScale=std::isfinite(scaleStep)?std::max(0.0f,scaleStep):0.0f;
}

scene::NodeHandle EditorSession::spawnPrimitive(PrimitiveKind kind,const std::string& name,
                                                 const scene::Transform& transform){
    geometry::BMesh mesh=createPrimitive(kind);
    const std::string nodeName=name.empty()?defaultPrimitiveName(kind):name;
    const scene::NodeHandle handle=scene_.createMeshNode(nodeName,std::move(mesh));
    if(!handle.valid())return {};
    if(!scene_.setLocalTransform(handle,transform)){(void)scene_.destroyNode(handle,true);return {};}
    scene_.selectNode(handle,false);
    if(interactionMode_==InteractionMode::Edit)setInteractionMode(InteractionMode::Edit);
    return handle;
}

bool EditorSession::setNodeTransformUndoable(scene::NodeHandle node,const scene::Transform& after,
                                              std::uint64_t mergeGroupId){
    const scene::SceneNodeData* data=scene_.getNode(node);
    if(!data)return false;
    return history_.execute(scene_,std::make_unique<scene::SetTransformCommand>(
        node,data->localTransform,after,mergeGroupId));
}
bool EditorSession::setNodeParentUndoable(scene::NodeHandle child,scene::NodeHandle newParent,bool keepWorld){
    if(!scene_.getNode(child)||(newParent.valid()&&!scene_.getNode(newParent)))return false;
    return history_.execute(scene_,std::make_unique<scene::SetParentCommand>(child,newParent,keepWorld));
}
std::uint64_t EditorSession::addModifierUndoable(scene::NodeHandle node,const std::string& name,
                                                  const scene::ModifierParams& params,bool enabled){
    if(!scene_.getNode(node))return 0;
    std::unordered_set<std::uint64_t> existing;
    for(const scene::ModifierEntry& entry:scene_.modifiers(node))existing.insert(entry.id);
    auto command=std::make_unique<scene::AddModifierCommand>(node,name,params,enabled);
    if(!history_.execute(scene_,std::move(command)))return 0;
    for(const scene::ModifierEntry& entry:scene_.modifiers(node))
        if(existing.find(entry.id)==existing.end())return entry.id;
    return 0;
}
bool EditorSession::updateModifierParamsUndoable(scene::NodeHandle node,std::uint64_t modId,
                                                   const scene::ModifierParams& after,
                                                   std::uint64_t mergeGroupId){
    if(!scene_.getNode(node))return false;
    const auto& modifiers=scene_.modifiers(node);
    const auto it=std::find_if(modifiers.begin(),modifiers.end(),[modId](const scene::ModifierEntry& entry){return entry.id==modId;});
    if(it==modifiers.end())return false;
    return history_.execute(scene_,std::make_unique<scene::UpdateModifierParamsCommand>(
        node,modId,it->params,after,mergeGroupId));
}
bool EditorSession::removeModifierUndoable(scene::NodeHandle node,std::uint64_t modId){
    if(!scene_.getNode(node))return false;
    return history_.execute(scene_,std::make_unique<scene::RemoveModifierCommand>(node,modId));
}
bool EditorSession::applyAllModifiersUndoable(scene::NodeHandle node){
    if(!scene_.getNode(node))return false;
    return history_.execute(scene_,std::make_unique<scene::ApplyModifiersCommand>(node,true));
}

bool EditorSession::applyEditOperation(const std::string& label,
                                       const std::function<bool(geometry::BMesh&)>& operation){
    scene::SceneNodeData* node=scene_.getNode(scene_.activeNode());
    if(interactionMode_!=InteractionMode::Edit||!node||node->kind!=scene::NodeKind::Mesh||!node->baseMesh||!operation)return false;
    geometry::BMesh before=node->baseMesh->clone();
    geometry::BMesh after=before.clone();
    if(!operation(after))return false;
    if(!after.validate().valid||!after.validateTopology().is_valid)return false;
    if(!history_.execute(scene_,std::make_unique<scene::EditMeshSnapshotCommand>(
        node->handle,label,std::move(before),std::move(after))))return false;
    const scene::SceneNodeData* updated=scene_.getNode(node->handle);
    if(updated&&updated->baseMesh)editSelection_.pruneStale(*updated->baseMesh);
    return true;
}

bool EditorSession::editExtrudeSelectedFaces(float distance){
    const std::vector<geometry::FaceHandle> faces=editSelection_.faces();
    if(faces.empty()||!std::isfinite(distance)||std::abs(distance)<1.0e-8f)return false;
    return applyEditOperation("Extrude Faces",[faces,distance](geometry::BMesh& mesh){
        geometry::ExtrudeOptions options;options.distance=distance;
        return geometry::ModelingOps::extrudeFaces(mesh,faces,options).ok;
    });
}
bool EditorSession::editInsetSelectedFaces(float thickness,float depth){
    const std::vector<geometry::FaceHandle> faces=editSelection_.faces();
    if(faces.empty()||!std::isfinite(thickness)||!std::isfinite(depth))return false;
    return applyEditOperation("Inset Faces",[faces,thickness,depth](geometry::BMesh& mesh){
        geometry::InsetOptions options;options.thickness=thickness;options.depth=depth;
        return geometry::ModelingOps::insetFaces(mesh,faces,options).ok;
    });
}
bool EditorSession::editBevelSelectedEdges(float width,std::uint32_t segments){
    const std::vector<geometry::EdgeHandle> edges=editSelection_.edges();
    if(edges.empty()||!std::isfinite(width)||width<=0.0f)return false;
    return applyEditOperation("Bevel Edges",[edges,width,segments](geometry::BMesh& mesh){
        geometry::BevelOptions options;options.width=width;options.segments=segments;
        return geometry::bevelEdges(mesh,edges,options).ok();
    });
}
bool EditorSession::editPokeSelectedFaces(float offset){
    const std::vector<geometry::FaceHandle> faces=editSelection_.faces();
    if(faces.empty()||!std::isfinite(offset))return false;
    return applyEditOperation("Poke Faces",[faces,offset](geometry::BMesh& mesh){
        geometry::PokeOptions options;options.offset=offset;
        return geometry::ModelingOps::pokeFaces(mesh,faces,options).ok;
    });
}

std::vector<geometry::VertHandle> EditorSession::selectedEditVertices() const{
    std::vector<geometry::VertHandle> vertices=editSelection_.vertices();
    const scene::SceneNodeData* node=scene_.getNode(editSelection_.targetNode());
    if(!node||!node->baseMesh)return vertices;
    for(const auto handle:editSelection_.edges()){
        const geometry::BMEdge* edge=node->baseMesh->resolve(handle);if(!edge)continue;
        const auto a=node->baseMesh->handle(edge->v0),b=node->baseMesh->handle(edge->v1);
        if(std::find(vertices.begin(),vertices.end(),a)==vertices.end())vertices.push_back(a);
        if(std::find(vertices.begin(),vertices.end(),b)==vertices.end())vertices.push_back(b);
    }
    for(const auto handle:editSelection_.faces()){
        const geometry::BMFace* face=node->baseMesh->resolve(handle);if(!face||!face->loop)continue;
        const geometry::BMLoop* loop=face->loop;
        for(std::uint32_t i=0;i<face->degree;++i,loop=loop->next){
            const auto vertex=node->baseMesh->handle(loop->vert);
            if(std::find(vertices.begin(),vertices.end(),vertex)==vertices.end())vertices.push_back(vertex);
        }
    }
    return vertices;
}
bool EditorSession::translateMeshVertices(geometry::BMesh& mesh,
                                          const std::vector<geometry::VertHandle>& vertices,
                                          const glm::vec3& localDelta){
    if(!std::isfinite(localDelta.x)||!std::isfinite(localDelta.y)||!std::isfinite(localDelta.z))return false;
    bool changed=false;
    for(const auto handle:vertices){
        geometry::BMVert* vertex=mesh.resolve(handle);if(!vertex)continue;
        const glm::dvec3 position{vertex->co.x+static_cast<double>(localDelta.x),
                                  vertex->co.y+static_cast<double>(localDelta.y),
                                  vertex->co.z+static_cast<double>(localDelta.z)};
        mesh.setVertex(*vertex,position);changed=true;
    }
    return changed;
}
bool EditorSession::editTranslateSelectedVertices(const glm::vec3& worldDelta,std::uint64_t mergeGroupId){
    (void)mergeGroupId;
    const std::vector<geometry::VertHandle> vertices=selectedEditVertices();
    if(vertices.empty())return false;
    scene_.updateWorldTransforms();
    const scene::SceneNodeData* node=scene_.getNode(editSelection_.targetNode());
    if(!node)return false;
    glm::mat4 inverse(1.0f);
    if(!scene::mat4TryInverse(node->worldMatrix,inverse))return false;
    const glm::vec3 localDelta=scene::mat4TransformVector(inverse,worldDelta);
    return applyEditOperation("Translate Selected Elements",[vertices,localDelta,this](geometry::BMesh& mesh){
        return translateMeshVertices(mesh,vertices,localDelta);
    });
}

bool EditorSession::undo(){const bool result=history_.undo(scene_);if(result){const auto* node=scene_.getNode(editSelection_.targetNode());if(node&&node->baseMesh)editSelection_.pruneStale(*node->baseMesh);}return result;}
bool EditorSession::redo(){const bool result=history_.redo(scene_);if(result){const auto* node=scene_.getNode(editSelection_.targetNode());if(node&&node->baseMesh)editSelection_.pruneStale(*node->baseMesh);}return result;}

void EditorSession::frameSelection(){
    scene_.updateWorldTransforms();
    scene::Aabb bounds;
    const auto includeNode=[&](scene::NodeHandle handle){
        if(!scene_.getNode(handle))return;
        const scene::Aabb& nodeBounds=scene_.worldBounds(handle);
        if(nodeBounds.valid){bounds.expand(nodeBounds.min);bounds.expand(nodeBounds.max);}
    };
    if(scene_.selectedNodes().empty()){
        for(const auto handle:scene_.nodes())includeNode(handle);
    }else for(const auto handle:scene_.selectedNodes())includeNode(handle);
    if(bounds.valid)camera_.frameAabb(bounds);
}

scene::GizmoMode EditorSession::currentGizmoMode() const{
    if(toolMode_==ToolMode::Rotate)return scene::GizmoMode::Rotate;
    if(toolMode_==ToolMode::Scale)return scene::GizmoMode::Scale;
    return scene::GizmoMode::Translate;
}
glm::mat4 EditorSession::parentWorldMatrix(scene::NodeHandle nodeHandle){
    scene_.updateWorldTransforms();
    const scene::SceneNodeData* node=scene_.getNode(nodeHandle);
    if(!node||!node->parent.valid())return glm::mat4(1.0f);
    const scene::SceneNodeData* parent=scene_.getNode(node->parent);
    return parent?parent->worldMatrix:glm::mat4(1.0f);
}

void EditorSession::updateTouchInput(const PointerEvent& event){
    std::array<core::Pointer,10> pointers{};
    const std::size_t count=std::min<std::size_t>(event.pointers.size(),pointers.size());
    for(std::size_t i=0;i<count;++i){pointers[i].id=event.pointers[i].id;pointers[i].x=event.pointers[i].x;pointers[i].y=event.pointers[i].y;}
    const bool ended=event.action==PointerAction::Up||event.action==PointerAction::Cancel;
    (void)touchInput_.update(pointers.data(),static_cast<std::uint32_t>(count),ended);
}

void EditorSession::beginTwoFingerGesture(const PointerEvent& event){
    if(pointerState_!=PointerState::TwoFingerPanZoom){
        if(pointerState_==PointerState::GizmoDragging){
            if(interactionMode_==InteractionMode::Edit)cancelEditGizmoPreview();
            gizmo_.endDrag();activeMergeGroupId_=0;
        }
        pointerState_=PointerState::TwoFingerPanZoom;
        if(event.pointers.size()>=2U){
            const PointerPoint& a=event.pointers[0];const PointerPoint& b=event.pointers[1];
            twoFingerCentroid_={(a.x+b.x)*0.5f,(a.y+b.y)*0.5f};
            twoFingerDistance_=distance2({a.x,a.y},{b.x,b.y});
        }
        return;
    }
    if(event.pointers.size()<2U)return;
    const PointerPoint& a=event.pointers[0];const PointerPoint& b=event.pointers[1];
    const glm::vec2 centroid{(a.x+b.x)*0.5f,(a.y+b.y)*0.5f};
    const float distance=distance2({a.x,a.y},{b.x,b.y});
    camera_.pan(twoFingerCentroid_.x-centroid.x,twoFingerCentroid_.y-centroid.y);
    if(twoFingerDistance_>1.0e-3f&&distance>1.0e-3f)camera_.dolly(distance/twoFingerDistance_);
    twoFingerCentroid_=centroid;twoFingerDistance_=distance;
}

void EditorSession::cancelEditGizmoPreview(){
    if(editDragBefore_){
        geometry::BMesh restore=editDragBefore_->clone();
        (void)scene_.replaceBaseMesh(dragNode_,std::move(restore));
    }
    editDragBefore_.reset();editDragVertices_.clear();
}
void EditorSession::finishEditGizmoPreview(){
    if(!editDragBefore_){editDragVertices_.clear();return;}
    const scene::SceneNodeData* node=scene_.getNode(dragNode_);
    if(!node||!node->baseMesh){cancelEditGizmoPreview();return;}
    geometry::BMesh before=std::move(*editDragBefore_);
    geometry::BMesh after=node->baseMesh->clone();
    geometry::BMesh restore=before.clone();
    (void)scene_.replaceBaseMesh(dragNode_,std::move(restore));
    editDragBefore_.reset();editDragVertices_.clear();
    (void)history_.execute(scene_,std::make_unique<scene::EditMeshSnapshotCommand>(
        dragNode_,"Translate Selected Elements",std::move(before),std::move(after)));
}

GestureResult EditorSession::handlePointerEvent(const PointerEvent& event){
    updateTouchInput(event);
    auto changedPointer=[&]() -> PointerPoint {
        if(event.pointers.empty())return {};
        const std::size_t index=event.changedIndex>=0?static_cast<std::size_t>(event.changedIndex):0U;
        return event.pointers[std::min(index,event.pointers.size()-1U)];
    };

    if(pointerState_==PointerState::HudCaptured){
        for(const auto& pointer:event.pointers)hudCapturedPointerIds_.insert(pointer.id);
        if(event.action==PointerAction::Cancel){hudCapturedPointerIds_.clear();pointerState_=PointerState::Idle;}
        else if(event.action==PointerAction::Up){
            const PointerPoint point=changedPointer();
            hudCapturedPointerIds_.erase(point.id);
            if(hudCapturedPointerIds_.empty())pointerState_=PointerState::Idle;
        }
        return GestureResult::ConsumedByHud;
    }

    if(event.action==PointerAction::Cancel){
        if(pointerState_==PointerState::GizmoDragging&&interactionMode_==InteractionMode::Edit)cancelEditGizmoPreview();
        gizmo_.endDrag();pointerState_=PointerState::Idle;activeMergeGroupId_=0;twoFingerDistance_=0.0f;
        return GestureResult::Ignored;
    }

    std::vector<PointerPoint> activePointers=event.pointers;
    if(event.action==PointerAction::Up&&!activePointers.empty()){
        const std::size_t changed=event.changedIndex>=0?static_cast<std::size_t>(event.changedIndex):0U;
        if(changed<activePointers.size())activePointers.erase(activePointers.begin()+static_cast<std::ptrdiff_t>(changed));
    }
    if(activePointers.size()>=2U){
        PointerEvent activeEvent=event;
        activeEvent.pointers=activePointers;
        activeEvent.changedIndex=0;
        beginTwoFingerGesture(activeEvent);
        return GestureResult::CameraPanZoom;
    }
    if(pointerState_==PointerState::TwoFingerPanZoom){
        if(event.action==PointerAction::Up||activePointers.size()<2U){
            pointerState_=PointerState::Idle;twoFingerDistance_=0.0f;
        }
        return GestureResult::CameraPanZoom;
    }

    const PointerPoint point=changedPointer();
    if(event.action==PointerAction::Down){
        for(const HudRect& rect:hudRects_){
            if(rect.contains(point.x,point.y)){
                pointerState_=PointerState::HudCaptured;hudCapturedPointerIds_.clear();
                hudCapturedPointerIds_.insert(point.id);return GestureResult::ConsumedByHud;
            }
        }
        downX_=lastX_=point.x;downY_=lastY_=point.y;
        dragNode_=scene_.activeNode();
        const scene::SceneNodeData* node=scene_.getNode(dragNode_);
        if(node&&toolMode_!=ToolMode::Select){
            const scene::Transform initial=node->localTransform;
            scene::Transform gizmoInitial=initial;
            glm::mat4 parent=parentWorldMatrix(dragNode_);
            bool canBegin=true;
            if(interactionMode_==InteractionMode::Edit){
                if(toolMode_!=ToolMode::Translate||editSelection_.empty())canBegin=false;
                else{
                    glm::vec3 centroid;
                    scene_.updateWorldTransforms();
                    if(!editSelection_.computeSelectionWorldCentroid(scene_,centroid))canBegin=false;
                    else{
                        glm::mat4 inverseParent(1.0f);
                        if(!scene::mat4TryInverse(parent,inverseParent))canBegin=false;
                        else{
                            gizmoInitial.position=scene::mat4TransformPoint(inverseParent,centroid);
                            editGizmoInitial_=gizmoInitial;editGizmoParentWorld_=parent;
                            const scene::SceneNodeData* editable=scene_.getNode(dragNode_);
                            if(editable&&editable->baseMesh){
                                editDragBefore_.emplace(editable->baseMesh->clone());
                                editDragVertices_=selectedEditVertices();
                            }
                        }
                    }
                }
            }
            if(canBegin&&gizmo_.beginDrag(camera_,dragNode_,gizmoInitial,parent,currentGizmoMode(),
                                          gizmoSpace_,point.x,point.y)){
                pointerState_=PointerState::GizmoDragging;
                activeMergeGroupId_=nextMergeGroupId_++;
                return GestureResult::GizmoDrag;
            }
            if(interactionMode_==InteractionMode::Edit)cancelEditGizmoPreview();
        }
        pointerState_=PointerState::PendingTapOrOrbit;
        return GestureResult::Ignored;
    }

    if(event.action==PointerAction::Move){
        if(pointerState_==PointerState::PendingTapOrOrbit||pointerState_==PointerState::Orbiting){
            const float total=distance2({downX_,downY_},{point.x,point.y});
            if(pointerState_==PointerState::PendingTapOrOrbit&&total>8.0f)pointerState_=PointerState::Orbiting;
            if(pointerState_==PointerState::Orbiting){
                camera_.orbit(point.x-lastX_,point.y-lastY_);
                lastX_=point.x;lastY_=point.y;return GestureResult::CameraOrbit;
            }
            return GestureResult::Ignored;
        }
        if(pointerState_==PointerState::GizmoDragging){
            const scene::Transform next=gizmo_.updateDrag(camera_,point.x,point.y);
            if(interactionMode_==InteractionMode::Edit){
                const glm::vec3 localDelta=subtract3(next.position,editGizmoInitial_.position);
                const glm::vec3 worldDelta=scene::mat4TransformVector(editGizmoParentWorld_,localDelta);
                const scene::SceneNodeData* node=scene_.getNode(dragNode_);
                if(node&&node->baseMesh&&editDragBefore_){
                    glm::mat4 inverseWorld(1.0f);
                    if(scene::mat4TryInverse(node->worldMatrix,inverseWorld)){
                        const glm::vec3 localMeshDelta=scene::mat4TransformVector(inverseWorld,worldDelta);
                        geometry::BMesh preview=editDragBefore_->clone();
                        if(translateMeshVertices(preview,editDragVertices_,localMeshDelta))
                            (void)scene_.replaceBaseMesh(dragNode_,std::move(preview));
                    }
                }
            }else{
                (void)setNodeTransformUndoable(dragNode_,next,activeMergeGroupId_);
            }
            lastX_=point.x;lastY_=point.y;return GestureResult::GizmoDrag;
        }
        return GestureResult::Ignored;
    }

    if(event.action==PointerAction::Up){
        if(pointerState_==PointerState::GizmoDragging){
            if(interactionMode_==InteractionMode::Edit)finishEditGizmoPreview();
            gizmo_.endDrag();pointerState_=PointerState::Idle;activeMergeGroupId_=0;
            return GestureResult::GizmoDrag;
        }
        if(pointerState_==PointerState::Orbiting){pointerState_=PointerState::Idle;return GestureResult::CameraOrbit;}
        if(pointerState_==PointerState::PendingTapOrOrbit){
            pointerState_=PointerState::Idle;
            if(interactionMode_==InteractionMode::Edit){
                (void)editSelection_.pickSubElement(scene_,camera_,subElementMode_,point.x,point.y,false);
                return GestureResult::EditPick;
            }
            glm::vec3 origin,direction;
            if(camera_.screenToWorldRay(point.x,point.y,origin,direction)){
                const scene::SceneRaycastHit hit=scene_.raycast(origin,direction);
                if(hit.hit)scene_.selectNode(hit.node,false);else scene_.clearSelection();
            }else scene_.clearSelection();
            return GestureResult::SelectionPick;
        }
        pointerState_=PointerState::Idle;
    }
    return GestureResult::Ignored;
}

ViewportRenderPacket EditorSession::buildRenderFrame(const scene::RenderExtractOptions& options){
    ViewportRenderPacket packet;
    packet.scenePacket=scene::extractRenderFrame(scene_,camera_,options);
    OverlayState overlayState;
    overlayState.interactionMode=interactionMode_;overlayState.toolMode=toolMode_;
    overlayState.gizmoSpace=gizmoSpace_;overlayState.subElementMode=subElementMode_;
    overlayState.activeAxis=gizmo_.activeAxis();overlayState.editSelection=&editSelection_;
    packet.overlays=buildViewportOverlays(scene_,camera_,gizmo_,overlayState);
    packet.grid=grid_;
    packet.hud.mode=interactionMode_;packet.hud.tool=toolMode_;packet.hud.space=gizmoSpace_;
    packet.hud.subElement=subElementMode_;packet.hud.canUndo=history_.canUndo();packet.hud.canRedo=history_.canRedo();
    packet.hud.nextUndoLabel=history_.nextUndoName();packet.hud.nextRedoLabel=history_.nextRedoName();
    packet.hud.selectedNodeCount=static_cast<std::uint32_t>(scene_.selectedNodes().size());
    packet.hud.activeNode=scene_.activeNode();packet.hud.selectedEditElements=static_cast<std::uint32_t>(editSelection_.size());
    packet.hud.isGizmoDragging=gizmo_.isDragging();
    for(const scene::NodeHandle handle:scene_.nodes()){
        const scene::SceneNodeData* node=scene_.getNode(handle);
        if(node)packet.hud.modifierErrorCount+=static_cast<std::uint32_t>(node->evalResult.errors.size());
    }
    return packet;
}

ui::RadialPlacement EditorSession::thumbSafePlacement(bool rightHanded,float safeInset,float radius) const{
    return ui::thumbFriendlyPlacement({static_cast<float>(camera_.viewportWidth),
                                       static_cast<float>(camera_.viewportHeight)},
                                      rightHanded,safeInset,radius);
}

}  // namespace aether::editor
