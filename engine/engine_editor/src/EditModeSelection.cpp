#include "aether/editor/EditModeSelection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "aether/geometry/Triangulation.hpp"
#include "aether/scene/Transform.hpp"

namespace aether::editor {
namespace {
float dot3(glm::vec3 a, glm::vec3 b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
glm::vec3 sub3(glm::vec3 a, glm::vec3 b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
glm::vec3 cross3(glm::vec3 a, glm::vec3 b) {
    return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};
}
float length2(glm::vec2 a, glm::vec2 b) {
    const float dx = a.x-b.x, dy = a.y-b.y;
    return dx*dx+dy*dy;
}
float pointSegmentDistanceSquared(glm::vec2 p, glm::vec2 a, glm::vec2 b) {
    const float dx=b.x-a.x, dy=b.y-a.y;
    const float denominator=dx*dx+dy*dy;
    const float t=denominator>1.0e-12f
        ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/denominator,0.0f,1.0f) : 0.0f;
    return length2(p,{a.x+t*dx,a.y+t*dy});
}
bool rayTriangle(const glm::vec3& origin, const glm::vec3& direction,
                 const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
                 float& tOut) {
    const glm::vec3 edge1=sub3(b,a), edge2=sub3(c,a);
    const glm::vec3 p=cross3(direction,edge2);
    const float determinant=dot3(edge1,p);
    if (std::abs(determinant)<1.0e-8f) return false;
    const float inverse=1.0f/determinant;
    const glm::vec3 tvec=sub3(origin,a);
    const float u=dot3(tvec,p)*inverse;
    if (u<0.0f || u>1.0f) return false;
    const glm::vec3 q=cross3(tvec,edge1);
    const float v=dot3(direction,q)*inverse;
    if (v<0.0f || u+v>1.0f) return false;
    const float t=dot3(edge2,q)*inverse;
    if (!(t>1.0e-6f) || !std::isfinite(t)) return false;
    tOut=t;
    return true;
}
void appendUnique(std::vector<geometry::VertHandle>& out, geometry::VertHandle value) {
    if (std::find(out.begin(),out.end(),value)==out.end()) out.push_back(value);
}
std::vector<geometry::VertHandle> selectedVertices(const EditModeSelection& selection,
                                                   const geometry::BMesh& mesh) {
    std::vector<geometry::VertHandle> out=selection.vertices();
    for (const auto handle : selection.edges()) {
        const geometry::BMEdge* edge=mesh.resolve(handle);
        if (edge) { appendUnique(out,mesh.handle(edge->v0)); appendUnique(out,mesh.handle(edge->v1)); }
    }
    for (const auto handle : selection.faces()) {
        const geometry::BMFace* face=mesh.resolve(handle);
        if (!face || !face->loop) continue;
        const geometry::BMLoop* loop=face->loop;
        for (std::uint32_t i=0;i<face->degree;++i,loop=loop->next) appendUnique(out,mesh.handle(loop->vert));
    }
    return out;
}
}  // namespace

template <class Handle>
bool EditModeSelection::insertSorted(std::vector<Handle>& values, Handle value) {
    const auto less=[](Handle a, Handle b) {
        return a.index<b.index || (a.index==b.index && a.generation<b.generation);
    };
    const auto it=std::lower_bound(values.begin(),values.end(),value,less);
    if (it!=values.end() && *it==value) return false;
    values.insert(it,value);
    return true;
}

template <class Handle>
bool EditModeSelection::eraseSorted(std::vector<Handle>& values, Handle value) {
    const auto less=[](Handle a, Handle b) {
        return a.index<b.index || (a.index==b.index && a.generation<b.generation);
    };
    const auto it=std::lower_bound(values.begin(),values.end(),value,less);
    if (it==values.end() || !(*it==value)) return false;
    values.erase(it);
    return true;
}

void EditModeSelection::setTargetNode(scene::NodeHandle node) {
    if (targetNode_==node) return;
    targetNode_=node;
    clear();
}
void EditModeSelection::clear() {
    vertices_.clear(); edges_.clear(); faces_.clear();
}
void EditModeSelection::pruneStale(const geometry::BMesh& mesh) {
    vertices_.erase(std::remove_if(vertices_.begin(),vertices_.end(),
        [&mesh](geometry::VertHandle h){return !mesh.isAlive(h);}),vertices_.end());
    edges_.erase(std::remove_if(edges_.begin(),edges_.end(),
        [&mesh](geometry::EdgeHandle h){return !mesh.isAlive(h);}),edges_.end());
    faces_.erase(std::remove_if(faces_.begin(),faces_.end(),
        [&mesh](geometry::FaceHandle h){return !mesh.isAlive(h);}),faces_.end());
}

bool EditModeSelection::selectVertex(geometry::VertHandle value,bool additive) {
    if (!additive) { vertices_.clear(); edges_.clear(); faces_.clear(); }
    return insertSorted(vertices_,value);
}
bool EditModeSelection::selectEdge(geometry::EdgeHandle value,bool additive) {
    if (!additive) { vertices_.clear(); edges_.clear(); faces_.clear(); }
    return insertSorted(edges_,value);
}
bool EditModeSelection::selectFace(geometry::FaceHandle value,bool additive) {
    if (!additive) { vertices_.clear(); edges_.clear(); faces_.clear(); }
    return insertSorted(faces_,value);
}
bool EditModeSelection::toggleVertex(geometry::VertHandle value) {
    return std::find(vertices_.begin(),vertices_.end(),value)!=vertices_.end()
        ? eraseSorted(vertices_,value) : insertSorted(vertices_,value);
}
bool EditModeSelection::toggleEdge(geometry::EdgeHandle value) {
    return std::find(edges_.begin(),edges_.end(),value)!=edges_.end()
        ? eraseSorted(edges_,value) : insertSorted(edges_,value);
}
bool EditModeSelection::toggleFace(geometry::FaceHandle value) {
    return std::find(faces_.begin(),faces_.end(),value)!=faces_.end()
        ? eraseSorted(faces_,value) : insertSorted(faces_,value);
}

bool EditModeSelection::computeSelectionWorldCentroid(const scene::Scene& scene,
                                                        glm::vec3& outCentroid) const {
    (void)const_cast<scene::Scene&>(scene).updateWorldTransforms();
    const scene::SceneNodeData* node=scene.getNode(targetNode_);
    if (!node || !node->baseMesh) return false;
    const std::vector<geometry::VertHandle> selected=selectedVertices(*this,*node->baseMesh);
    if (selected.empty()) return false;
    glm::vec3 sum{0.0f};
    std::size_t count=0;
    for (const auto handle : selected) {
        const geometry::BMVert* vertex=node->baseMesh->resolve(handle);
        if (!vertex) continue;
        const glm::vec3 local{static_cast<float>(vertex->co.x),static_cast<float>(vertex->co.y),static_cast<float>(vertex->co.z)};
        const glm::vec3 world=scene::mat4TransformPoint(node->worldMatrix,local);
        sum.x+=world.x; sum.y+=world.y; sum.z+=world.z; ++count;
    }
    if (count==0U) return false;
    const float reciprocal=1.0f/static_cast<float>(count);
    outCentroid={sum.x*reciprocal,sum.y*reciprocal,sum.z*reciprocal};
    return std::isfinite(outCentroid.x)&&std::isfinite(outCentroid.y)&&std::isfinite(outCentroid.z);
}

bool EditModeSelection::pickSubElement(scene::Scene& scene,const scene::OrbitCamera& camera,
                                       SubElementMode mode,float screenX,float screenY,
                                       bool additive,float pickRadiusPx) {
    scene::SceneNodeData* node=scene.getNode(targetNode_);
    if (!node || node->kind!=scene::NodeKind::Mesh || !node->baseMesh) return false;
    scene.updateWorldTransforms();
    const float radius=std::max(0.0f,std::isfinite(pickRadiusPx)?pickRadiusPx:28.0f);
    const float radiusSquared=radius*radius;
    const glm::vec2 cursor{screenX,screenY};
    geometry::BMesh& mesh=*node->baseMesh;

    if (mode==SubElementMode::Vertex) {
        geometry::VertHandle best{}; float bestDistance=radiusSquared;
        float bestDepth=std::numeric_limits<float>::infinity();
        for (geometry::BMVert* vertex : mesh.vertices()) {
            const glm::vec3 local{static_cast<float>(vertex->co.x),static_cast<float>(vertex->co.y),static_cast<float>(vertex->co.z)};
            const glm::vec3 world=scene::mat4TransformPoint(node->worldMatrix,local);
            glm::vec2 screen; float depth=0.0f;
            if (!camera.worldToScreen(world,screen,&depth)) continue;
            const float distance=length2(cursor,screen);
            if (distance>radiusSquared) continue;
            if (distance<bestDistance-1.0e-4f || (std::abs(distance-bestDistance)<=1.0e-4f && depth<bestDepth)) {
                best=mesh.handle(vertex); bestDistance=distance; bestDepth=depth;
            }
        }
        if (!best) return false;
        return selectVertex(best,additive);
    }

    if (mode==SubElementMode::Edge) {
        geometry::EdgeHandle best{}; float bestDistance=radiusSquared;
        float bestDepth=std::numeric_limits<float>::infinity();
        for (geometry::BMEdge* edge : mesh.edges()) {
            const glm::vec3 p0=scene::mat4TransformPoint(node->worldMatrix,
                {static_cast<float>(edge->v0->co.x),static_cast<float>(edge->v0->co.y),static_cast<float>(edge->v0->co.z)});
            const glm::vec3 p1=scene::mat4TransformPoint(node->worldMatrix,
                {static_cast<float>(edge->v1->co.x),static_cast<float>(edge->v1->co.y),static_cast<float>(edge->v1->co.z)});
            glm::vec2 s0,s1; float d0=0.0f,d1=0.0f;
            if (!camera.worldToScreen(p0,s0,&d0)||!camera.worldToScreen(p1,s1,&d1)) continue;
            const float distance=pointSegmentDistanceSquared(cursor,s0,s1);
            if (distance>radiusSquared) continue;
            const float depth=0.5f*(d0+d1);
            if (distance<bestDistance-1.0e-4f || (std::abs(distance-bestDistance)<=1.0e-4f && depth<bestDepth)) {
                best=mesh.handle(edge); bestDistance=distance; bestDepth=depth;
            }
        }
        if (!best) return false;
        return selectEdge(best,additive);
    }

    glm::vec3 rayOriginWorld,rayDirectionWorld;
    if (!camera.screenToWorldRay(screenX,screenY,rayOriginWorld,rayDirectionWorld)) return false;
    const glm::vec3 rayOrigin=scene::mat4TransformPoint(node->inverseWorldMatrix,rayOriginWorld);
    const glm::vec3 rayDirection=scene::mat4TransformVector(node->inverseWorldMatrix,rayDirectionWorld);
    geometry::FaceHandle best{}; float bestT=std::numeric_limits<float>::infinity();
    for (geometry::BMFace* face : mesh.faces()) {
        std::vector<std::array<geometry::BMVert*,3>> triangles;
        if (!geometry::triangulateFaceEarClip(*face,triangles)) continue;
        for (const auto& triangle : triangles) {
            const auto toVec=[](const geometry::BMVert* v) {
                return glm::vec3{static_cast<float>(v->co.x),static_cast<float>(v->co.y),static_cast<float>(v->co.z)};
            };
            float t=0.0f;
            if (rayTriangle(rayOrigin,rayDirection,toVec(triangle[0]),toVec(triangle[1]),toVec(triangle[2]),t) && t<bestT) {
                bestT=t; best=mesh.handle(face);
            }
        }
    }
    if (!best) return false;
    return selectFace(best,additive);
}

// Explicit instantiations keep implementation details out of the public header.
template bool EditModeSelection::insertSorted(std::vector<geometry::VertHandle>&,geometry::VertHandle);
template bool EditModeSelection::insertSorted(std::vector<geometry::EdgeHandle>&,geometry::EdgeHandle);
template bool EditModeSelection::insertSorted(std::vector<geometry::FaceHandle>&,geometry::FaceHandle);
template bool EditModeSelection::eraseSorted(std::vector<geometry::VertHandle>&,geometry::VertHandle);
template bool EditModeSelection::eraseSorted(std::vector<geometry::EdgeHandle>&,geometry::EdgeHandle);
template bool EditModeSelection::eraseSorted(std::vector<geometry::FaceHandle>&,geometry::FaceHandle);

}  // namespace aether::editor
