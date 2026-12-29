#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "aether/editor/ViewportOverlayBuilder.hpp"
#include "aether/geometry/BMesh.hpp"
#include "aether/scene/SceneGraph.hpp"
#include "aether/scene/ViewportCamera.hpp"

namespace aether::editor {

class EditModeSelection {
public:
    void setTargetNode(scene::NodeHandle node);
    scene::NodeHandle targetNode() const noexcept { return targetNode_; }
    void clear();
    void pruneStale(const geometry::BMesh& mesh);

    bool selectVertex(geometry::VertHandle vertex, bool additive = false);
    bool selectEdge(geometry::EdgeHandle edge, bool additive = false);
    bool selectFace(geometry::FaceHandle face, bool additive = false);
    bool toggleVertex(geometry::VertHandle vertex);
    bool toggleEdge(geometry::EdgeHandle edge);
    bool toggleFace(geometry::FaceHandle face);

    const std::vector<geometry::VertHandle>& vertices() const noexcept { return vertices_; }
    const std::vector<geometry::EdgeHandle>& edges() const noexcept { return edges_; }
    const std::vector<geometry::FaceHandle>& faces() const noexcept { return faces_; }
    std::size_t size() const noexcept { return vertices_.size() + edges_.size() + faces_.size(); }
    bool empty() const noexcept { return size() == 0U; }

    bool computeSelectionWorldCentroid(const scene::Scene& scene,
                                       glm::vec3& outCentroid) const;
    bool pickSubElement(scene::Scene& scene, const scene::OrbitCamera& camera,
                        SubElementMode mode, float screenX, float screenY,
                        bool additive = false, float pickRadiusPx = 28.0f);

private:
    scene::NodeHandle targetNode_{};
    std::vector<geometry::VertHandle> vertices_;
    std::vector<geometry::EdgeHandle> edges_;
    std::vector<geometry::FaceHandle> faces_;

    template <class Handle>
    static bool insertSorted(std::vector<Handle>& values, Handle value);
    template <class Handle>
    static bool eraseSorted(std::vector<Handle>& values, Handle value);
};

}  // namespace aether::editor
