#pragma once
#include "BMesh.hpp"
#include <array>
#include <cstdint>
#include <unordered_map>
#include <vector>
namespace aether::geometry {
struct GPUVertex { glm::vec3 position; glm::vec3 normal; glm::vec2 uv; };
struct GPUFaceChunk { std::uint64_t faceRevision{}; std::vector<GPUVertex> vertices; std::vector<std::uint32_t> indices; };
struct GPUIndexedMesh { std::vector<GPUVertex> vertices; std::vector<std::uint32_t> indices; };
bool triangulateFaceEarClip(const BMFace& face,std::vector<std::array<BMVert*,3>>& triangles);
class DirtyMeshCache {
public:
 const GPUIndexedMesh& update(const BMesh& mesh);
 void invalidateAll() noexcept { builtRevision_=0; }
private:
 std::uint64_t builtRevision_{}; GPUIndexedMesh data_;
};
}
