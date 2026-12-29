#include "aether/scene/RenderSceneBridge.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace aether::scene {
namespace {
glm::vec3 row3(const glm::mat4& matrix, std::uint32_t row) {
    return {mat4Get(matrix,0,row),mat4Get(matrix,1,row),mat4Get(matrix,2,row)};
}
float rowW(const glm::mat4& matrix, std::uint32_t row) { return mat4Get(matrix,3,row); }
float dot3(glm::vec3 a, glm::vec3 b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
FrustumPlane makePlane(glm::vec3 normal, float d) {
    const float length=std::sqrt(dot3(normal,normal));
    if (!(length>1.0e-12f) || !std::isfinite(length)) return {};
    return {normal*(1.0f/length),d/length};
}
std::uint64_t combineHash(std::uint64_t seed,std::uint64_t value) {
    return seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed<<6U) + (seed>>2U));
}
glm::mat4 normalMatrixFor(const glm::mat4& model) {
    glm::mat4 inverse(1.0f);
    if (!mat4TryInverse(model,inverse)) return glm::mat4(1.0f);
    glm::mat4 result(1.0f);
    for (std::uint32_t column=0;column<3;++column)
        for (std::uint32_t row=0;row<3;++row)
            mat4Set(result,column,row,mat4Get(inverse,row,column));
    return result;
}
}  // namespace

ViewFrustum extractFrustumFromViewProj(const glm::mat4& matrix, bool depthZeroToOne) {
    ViewFrustum frustum;
    const glm::vec3 r0=row3(matrix,0),r1=row3(matrix,1),r2=row3(matrix,2),r3=row3(matrix,3);
    const float w0=rowW(matrix,0),w1=rowW(matrix,1),w2=rowW(matrix,2),w3=rowW(matrix,3);
    frustum.planes[0]=makePlane(r3+r0,w3+w0);
    frustum.planes[1]=makePlane(r3-r0,w3-w0);
    frustum.planes[2]=makePlane(r3+r1,w3+w1);
    frustum.planes[3]=makePlane(r3-r1,w3-w1);
    if (depthZeroToOne) frustum.planes[4]=makePlane(r2,w2);
    else frustum.planes[4]=makePlane(r3+r2,w3+w2);
    frustum.planes[5]=makePlane(r3-r2,w3-w2);
    frustum.valid=true;
    for (const FrustumPlane& plane:frustum.planes) {
        if (!std::isfinite(plane.normal.x)||!std::isfinite(plane.normal.y)||
            !std::isfinite(plane.normal.z)||!std::isfinite(plane.d)||
            dot3(plane.normal,plane.normal)<0.5f) { frustum.valid=false; break; }
    }
    return frustum;
}

bool intersectsFrustum(const ViewFrustum& frustum,const Aabb& bounds) {
    if (!frustum.valid || !bounds.valid) return true;
    for (const FrustumPlane& plane:frustum.planes) {
        const glm::vec3 positive{
            plane.normal.x>=0.0f?bounds.max.x:bounds.min.x,
            plane.normal.y>=0.0f?bounds.max.y:bounds.min.y,
            plane.normal.z>=0.0f?bounds.max.z:bounds.min.z};
        if (dot3(plane.normal,positive)+plane.d<0.0f) return false;
    }
    return true;
}

RenderFramePacket extractRenderFrame(Scene& scene,const OrbitCamera& camera,
                                     const RenderExtractOptions& options) {
    RenderFramePacket packet;
    packet.viewMatrix=camera.viewMatrix();
    packet.projMatrix=camera.projectionMatrix();
    packet.viewProjMatrix=mat4Mul(packet.projMatrix,packet.viewMatrix);
    packet.cameraWorldPos=camera.eyePosition();
    packet.viewportWidth=camera.viewportWidth;
    packet.viewportHeight=camera.viewportHeight;
    (void)scene.updateWorldTransforms();
    if (options.evaluateDirtyModifiers) {
        const SceneEvalStats stats=scene.evaluateAllDirtyNodes();
        packet.evaluatedDirtyNodes=stats.evaluatedNodes;
    }
    const ViewFrustum frustum=extractFrustumFromViewProj(packet.viewProjMatrix,true);
    std::vector<NodeHandle> handles=scene.nodes();
    std::sort(handles.begin(),handles.end(),[](NodeHandle a,NodeHandle b) {
        if (a.index!=b.index) return a.index<b.index;
        return a.generation<b.generation;
    });
    packet.drawItems.reserve(handles.size());
    for (NodeHandle handle:handles) {
        SceneNodeData* node=scene.getNode(handle);
        if (node==nullptr || node->kind!=NodeKind::Mesh || !node->visible || !node->hasValidInverse)
            continue;
        const geometry::BMesh* mesh=scene.evaluatedMesh(handle);
        if (mesh==nullptr) continue;
        const std::uint64_t oldSyncedRevision=node->gpuCache.syncedRevision();
        node->gpuCache.setActiveUvLayer(node->activeUvLayer);
        const geometry::GpuCacheStats syncStats=node->gpuCache.sync(*mesh);
        if (syncStats.fullRebuild || syncStats.retriangulatedFaces>0 || syncStats.removedFaces>0 ||
            oldSyncedRevision!=node->gpuCache.syncedRevision()) ++packet.syncedGpuMeshes;
        if (node->gpuCache.indices().empty()) continue;
        Aabb localBounds;
        for (const geometry::BMVert* vertex:mesh->vertices()) {
            localBounds.expand({static_cast<float>(vertex->co.x),static_cast<float>(vertex->co.y),
                                static_cast<float>(vertex->co.z)});
        }
        node->localBounds=localBounds;
        node->cachedBoundsMesh=mesh;
        node->cachedBoundsRevision=mesh->revision();
        node->worldBounds=localBounds.transformAabb(node->worldMatrix);
        const Aabb bounds=node->worldBounds;
        if (options.enableFrustumCulling && !intersectsFrustum(frustum,bounds)) {
            ++packet.frustumCulledCount;
            continue;
        }
        RenderDrawItem item;
        item.node=handle;
        item.modelMatrix=node->worldMatrix;
        item.normalMatrix=normalMatrixFor(item.modelMatrix);
        item.worldBounds=bounds;
        item.selected=scene.isSelected(handle);
        item.active=scene.activeNode()==handle;
        item.hasModifierErrors=scene.lastEvalResult(handle).hasErrors;
        std::uint64_t key=0xcbf29ce484222325ULL;
        key=combineHash(key,node->evaluationRevision);
        key=combineHash(key,node->gpuCache.syncedRevision());
        key=combineHash(key,node->activeUvLayer.has_value()?static_cast<std::uint64_t>(*node->activeUvLayer)+1U:0U);
        item.gpuUploadKey=key;
        item.gpuMesh=&node->gpuCache.meshData();
        packet.drawItems.push_back(item);
    }
    packet.sceneRevision=scene.sceneRevision();
    return packet;
}

}  // namespace aether::scene
