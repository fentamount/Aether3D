#include "aether/geometry/GpuMeshCache.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <optional>
#include <unordered_set>
#include <utility>

namespace aether::geometry {
namespace {
std::size_t meshUvLayerCount(const BMesh& mesh) noexcept {
    std::size_t count = 0;
    for (const BMFace* face : mesh.faces()) {
        const BMLoop* loop = face ? face->loop : nullptr;
        for (std::uint32_t i = 0; face && i < face->degree && loop; ++i, loop = loop->next)
            count = std::max(count, loop->uv.size());
    }
    return count;
}

void hashCombine(std::uint64_t& seed, std::uint64_t value) noexcept {
    seed ^= value + 0x9e3779b97f4a7c15ULL + (seed << 6U) + (seed >> 2U);
}

std::uint64_t bits(double value) noexcept { return std::bit_cast<std::uint64_t>(value); }

}  // namespace

std::uint64_t GpuMeshCache::faceSignature(const BMesh& mesh, const BMFace& face) noexcept {
    std::uint64_t signature = 0xcbf29ce484222325ULL;
    hashCombine(signature, face.slot);
    hashCombine(signature, face.generation);
    hashCombine(signature, face.degree);
    hashCombine(signature, bits(face.normal.x));
    hashCombine(signature, bits(face.normal.y));
    hashCombine(signature, bits(face.normal.z));

    const BMLoop* loop = face.loop;
    for (std::uint32_t i = 0; i < face.degree && loop != nullptr; ++i, loop = loop->next) {
        const VertHandle vertexHandle = mesh.handle(loop->vert);
        hashCombine(signature, vertexHandle.index);
        hashCombine(signature, vertexHandle.generation);
        hashCombine(signature, bits(loop->vert->co.x));
        hashCombine(signature, bits(loop->vert->co.y));
        hashCombine(signature, bits(loop->vert->co.z));
        hashCombine(signature, loop->uv.size());
        for (const glm::dvec2& uv : loop->uv) {
            hashCombine(signature, bits(uv.x));
            hashCombine(signature, bits(uv.y));
        }
    }
    return signature;
}

GpuMeshCache::FaceRecord GpuMeshCache::buildFaceRecord(const BMesh& mesh, const BMFace& face,
                                                       std::uint64_t signature) {
    FaceRecord record;
    record.handle = FaceHandle{face.slot, face.generation};
    record.signature = signature;

    std::vector<std::array<BMVert*, 3>> triangles;
    if (!triangulateFaceEarClip(face, triangles)) return record;
    record.vertices.reserve(triangles.size() * 3U);
    record.indices.reserve(triangles.size() * 3U);
    for (const auto& triangle : triangles) {
        for (BMVert* vertex : triangle) {
            GPUVertex gpuVertex{};
            gpuVertex.position = glm::vec3(vertex->co);
            gpuVertex.normal = glm::vec3(face.normal);
            // UV emission is opt-in to preserve the historical all-zero GPU layout.
            if (activeUvLayer_.has_value() && *activeUvLayer_ < meshUvLayerCount(mesh)) {
                const BMLoop* corner = face.loop;
                for (std::uint32_t index = 0; index < face.degree && corner != nullptr; ++index) {
                    if (corner->vert == vertex) {
                        if (*activeUvLayer_ < corner->uv.size()) {
                            const glm::dvec2 uv = corner->uv[*activeUvLayer_];
                            if (std::isfinite(uv.x) && std::isfinite(uv.y)) {
                                gpuVertex.uv = glm::vec2(static_cast<float>(uv.x), static_cast<float>(uv.y));
                            }
                        }
                        break;
                    }
                    corner = corner->next;
                }
            }
            record.vertices.push_back(gpuVertex);
            record.indices.push_back(static_cast<std::uint32_t>(record.indices.size()));
        }
    }
    return record;
}

void GpuMeshCache::repack() {
    packed_.vertices.clear();
    packed_.indices.clear();
    packed_.vertices.reserve(order_.size() * 6U);
    packed_.indices.reserve(order_.size() * 6U);
    for (FaceHandle handle : order_) {
        const auto it = records_.find(handle.index);
        if (it == records_.end() || it->second.handle.generation != handle.generation) continue;
        FaceRecord& record = it->second;
        record.firstIndex = static_cast<std::uint32_t>(packed_.indices.size());
        const std::uint32_t vertexBase = static_cast<std::uint32_t>(packed_.vertices.size());
        packed_.vertices.insert(packed_.vertices.end(), record.vertices.begin(), record.vertices.end());
        for (std::uint32_t index : record.indices) packed_.indices.push_back(vertexBase + index);
    }
}

GpuCacheStats GpuMeshCache::sync(const BMesh& mesh) {
    GpuCacheStats stats;
    stats.fullRebuild = !initialized_ || invalidated_;
    if (stats.fullRebuild) records_.clear();

    std::unordered_set<std::uint32_t> liveSlots;
    const std::vector<BMFace*> faces = mesh.faces();
    liveSlots.reserve(faces.size());
    order_.clear();
    order_.reserve(faces.size());

    for (BMFace* face : faces) {
        const FaceHandle handle = mesh.handle(face);
        liveSlots.insert(handle.index);
        order_.push_back(handle);
        const std::uint64_t signature = faceSignature(mesh, *face);
        auto it = records_.find(handle.index);
        if (it != records_.end() && it->second.handle.generation == handle.generation &&
            it->second.signature == signature) {
            ++stats.reusedFaces;
            continue;
        }
        if (it != records_.end()) {
            if (it->second.handle.generation != handle.generation) ++stats.removedFaces;
            it->second = buildFaceRecord(mesh, *face, signature);
        } else {
            records_.emplace(handle.index, buildFaceRecord(mesh, *face, signature));
        }
        ++stats.retriangulatedFaces;
    }

    for (auto it = records_.begin(); it != records_.end();) {
        if (!liveSlots.contains(it->first)) {
            ++stats.removedFaces;
            it = records_.erase(it);
        } else {
            ++it;
        }
    }

    stats.totalFaces = static_cast<std::uint32_t>(faces.size());
    repack();
    lastSyncedRevision_ = mesh.revision();
    lastTopologyRevision_ = mesh.topologyRevision();
    initialized_ = true;
    invalidated_ = false;
    return stats;
}

GpuCacheStats GpuMeshCache::syncMarkedDirty(const BMesh& mesh,
                                           const std::vector<FaceHandle>& dirtyFaces) {
    if (!initialized_ || invalidated_ || mesh.topologyRevision() != lastTopologyRevision_) {
        return sync(mesh);
    }

    GpuCacheStats stats;
    stats.totalFaces = static_cast<std::uint32_t>(order_.size());
    std::unordered_set<std::uint32_t> updated;
    updated.reserve(dirtyFaces.size());
    bool needsRepack = false;
    for (FaceHandle handle : dirtyFaces) {
        const BMFace* face = mesh.resolve(handle);
        if (face == nullptr) return sync(mesh);
        if (!updated.insert(handle.index).second) continue;
        const auto it = records_.find(handle.index);
        if (it == records_.end() || it->second.handle.generation != handle.generation) return sync(mesh);
        const std::uint64_t signature = faceSignature(mesh, *face);
        if (it->second.signature != signature) {
            FaceRecord refreshed = buildFaceRecord(mesh, *face, signature);
            const std::size_t oldCount = it->second.vertices.size();
            const std::size_t newCount = refreshed.vertices.size();
            const std::size_t first = it->second.firstIndex;
            if (oldCount == newCount && first + oldCount <= packed_.vertices.size() &&
                first + oldCount <= packed_.indices.size()) {
                refreshed.firstIndex = it->second.firstIndex;
                std::copy(refreshed.vertices.begin(), refreshed.vertices.end(),
                          packed_.vertices.begin() + static_cast<std::ptrdiff_t>(first));
                for (std::size_t i = 0; i < refreshed.indices.size(); ++i) {
                    packed_.indices[first + i] = static_cast<std::uint32_t>(first + i);
                }
                it->second = std::move(refreshed);
            } else {
                it->second = std::move(refreshed);
                needsRepack = true;
            }
            ++stats.retriangulatedFaces;
        }
    }
    stats.reusedFaces = stats.totalFaces - stats.retriangulatedFaces;
    if (needsRepack) repack();
    lastSyncedRevision_ = mesh.revision();
    lastTopologyRevision_ = mesh.topologyRevision();
    return stats;
}

void GpuMeshCache::invalidate() noexcept {
    invalidated_ = true;
}

void GpuMeshCache::setActiveUvLayer(std::optional<std::uint32_t> layerIndex) noexcept {
    if (activeUvLayer_ == layerIndex) return;
    activeUvLayer_ = layerIndex;
    invalidate();
}

std::optional<GpuFaceTriangleRange> GpuMeshCache::faceTriangleRange(FaceHandle face) const noexcept {
    const auto it = records_.find(face.index);
    if (it == records_.end() || it->second.handle.generation != face.generation) return std::nullopt;
    return GpuFaceTriangleRange{it->second.firstIndex,
                                static_cast<std::uint32_t>(it->second.indices.size()), true};
}

}  // namespace aether::geometry
