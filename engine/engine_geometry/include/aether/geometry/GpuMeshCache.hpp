#pragma once

#include "aether/geometry/Triangulation.hpp"

#include <cstdint>
#include <optional>
#include <optional>
#include <unordered_map>
#include <vector>

namespace aether::geometry {

struct GpuCacheStats {
    std::uint32_t totalFaces{0};
    std::uint32_t retriangulatedFaces{0};
    std::uint32_t reusedFaces{0};
    std::uint32_t removedFaces{0};
    bool fullRebuild{false};
};

struct GpuFaceTriangleRange {
    std::uint32_t firstIndex{0};
    std::uint32_t indexCount{0};
    bool valid{false};
};

// Incremental CPU-side staging cache. The packed output follows DirtyMeshCache's
// triangle order. UV emission defaults to zero for compatibility and can opt in
// to one active BMesh UV layer.
class GpuMeshCache {
public:
    GpuCacheStats sync(const BMesh& mesh);
    GpuCacheStats syncMarkedDirty(const BMesh& mesh, const std::vector<FaceHandle>& dirtyFaces);
    void invalidate() noexcept;
    void setActiveUvLayer(std::optional<std::uint32_t> layerIndex) noexcept;
    std::optional<std::uint32_t> activeUvLayer() const noexcept { return activeUvLayer_; }

    std::uint64_t syncedRevision() const noexcept { return lastSyncedRevision_; }
    const std::vector<GPUVertex>& vertices() const noexcept { return packed_.vertices; }
    const std::vector<std::uint32_t>& indices() const noexcept { return packed_.indices; }
    const GPUIndexedMesh& meshData() const noexcept { return packed_; }
    std::optional<GpuFaceTriangleRange> faceTriangleRange(FaceHandle face) const noexcept;

private:
    struct FaceRecord {
        FaceHandle handle{};
        std::uint64_t signature{0};
        std::vector<GPUVertex> vertices;
        std::vector<std::uint32_t> indices;
        std::uint32_t firstIndex{0};
    };

    std::unordered_map<std::uint32_t, FaceRecord> records_;
    std::vector<FaceHandle> order_;
    GPUIndexedMesh packed_;
    std::uint64_t lastSyncedRevision_{0};
    std::uint64_t lastTopologyRevision_{0};
    bool initialized_{false};
    bool invalidated_{true};
    std::optional<std::uint32_t> activeUvLayer_{};

    static std::uint64_t faceSignature(const BMesh& mesh, const BMFace& face) noexcept;
    FaceRecord buildFaceRecord(const BMesh& mesh, const BMFace& face, std::uint64_t signature);
    void repack();
};

}  // namespace aether::geometry
