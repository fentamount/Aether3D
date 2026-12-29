#include "aether/io/AethProjectFormat.hpp"

#include "aether/io/BinaryStream.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace aether::io {
namespace {
constexpr std::array<std::uint8_t, 8U> kMagic{{'A', 'E', 'T', 'H', '3', 'D', 0U, 0U}};
constexpr std::uint32_t kVersion = 1U;
constexpr std::size_t kHeaderSize = 24U;
constexpr std::uint32_t kInvalidId = UINT32_MAX;
constexpr std::uint32_t kMaxNodes = 100000U;
constexpr std::uint32_t kMaxVertices = 2000000U;
constexpr std::uint32_t kMaxEdges = 4000000U;
constexpr std::uint32_t kMaxFaces = 2000000U;
constexpr std::uint32_t kMaxModifiers = 4096U;
constexpr std::uint32_t kMaxWeights = 4096U;
constexpr std::uint32_t kMaxUvLayers = 64U;
constexpr std::size_t kMaxPayload = 512U * 1024U * 1024U;

std::uint64_t nodeKey(scene::NodeHandle handle) noexcept {
    return (static_cast<std::uint64_t>(handle.generation) << 32U) | handle.index;
}
std::uint64_t edgeKey(std::uint32_t a, std::uint32_t b) noexcept {
    if (a > b) std::swap(a, b);
    return (static_cast<std::uint64_t>(a) << 32U) | b;
}

bool writeVec3d(BinaryWriter& writer, const glm::dvec3& value) {
    writer.writeF64(value.x); writer.writeF64(value.y); writer.writeF64(value.z);
    return writer.ok();
}
bool readVec3d(BinaryReader& reader, glm::dvec3& value) {
    return reader.readF64(value.x) && reader.readF64(value.y) && reader.readF64(value.z);
}
bool writeVec2d(BinaryWriter& writer, const glm::dvec2& value) {
    writer.writeF64(value.x); writer.writeF64(value.y);
    return writer.ok();
}
bool readVec2d(BinaryReader& reader, glm::dvec2& value) {
    return reader.readF64(value.x) && reader.readF64(value.y);
}

bool writeMesh(BinaryWriter& writer, const geometry::BMesh& mesh) {
    std::vector<geometry::BMVert*> vertices = mesh.vertices();
    std::vector<geometry::BMEdge*> edges = mesh.edges();
    std::vector<geometry::BMFace*> faces = mesh.faces();
    const auto bySlot = [](const auto* a, const auto* b) { return a->slot < b->slot; };
    std::sort(vertices.begin(), vertices.end(), bySlot);
    std::sort(edges.begin(), edges.end(), bySlot);
    std::sort(faces.begin(), faces.end(), bySlot);
    if (vertices.size() > kMaxVertices || edges.size() > kMaxEdges || faces.size() > kMaxFaces)
        return false;

    std::unordered_map<const geometry::BMVert*, std::uint32_t> vertexMap;
    vertexMap.reserve(vertices.size());
    for (std::uint32_t i = 0U; i < vertices.size(); ++i) vertexMap.emplace(vertices[i], i);

    std::uint32_t uvLayerCount = 0U;
    for (const geometry::BMFace* face : faces) {
        const geometry::BMLoop* loop = face->loop;
        for (std::uint32_t i = 0U; i < face->degree; ++i) {
            if (loop == nullptr) return false;
            uvLayerCount = std::max(uvLayerCount, static_cast<std::uint32_t>(loop->uv.size()));
            loop = loop->next;
        }
    }
    if (uvLayerCount > kMaxUvLayers) return false;

    writer.writeU32(static_cast<std::uint32_t>(vertices.size()));
    for (const geometry::BMVert* vertex : vertices) {
        if (!writeVec3d(writer, vertex->co) || vertex->weights.size() > kMaxWeights) return false;
        writer.writeU32(static_cast<std::uint32_t>(vertex->weights.size()));
        for (float weight : vertex->weights) writer.writeF32(weight);
    }
    writer.writeU32(uvLayerCount);

    writer.writeU32(static_cast<std::uint32_t>(faces.size()));
    for (const geometry::BMFace* face : faces) {
        if (face->degree < 3U || face->degree > kMaxVertices) return false;
        writer.writeU32(face->degree);
        writer.writeBool(face->selected);
        const geometry::BMLoop* loop = face->loop;
        for (std::uint32_t corner = 0U; corner < face->degree; ++corner) {
            if (loop == nullptr) return false;
            const auto found = vertexMap.find(loop->vert);
            if (found == vertexMap.end()) return false;
            writer.writeU32(found->second);
            if (loop->uv.size() > kMaxUvLayers) return false;
            writer.writeU32(static_cast<std::uint32_t>(loop->uv.size()));
            for (const glm::dvec2& uv : loop->uv)
                if (!writeVec2d(writer, uv)) return false;
            loop = loop->next;
        }
    }

    writer.writeU32(static_cast<std::uint32_t>(edges.size()));
    for (const geometry::BMEdge* edge : edges) {
        const auto a = vertexMap.find(edge->v0);
        const auto b = vertexMap.find(edge->v1);
        if (a == vertexMap.end() || b == vertexMap.end()) return false;
        writer.writeU32(a->second);
        writer.writeU32(b->second);
        writer.writeBool(edge->seam);
        writer.writeF32(edge->crease);
        writer.writeF32(edge->bevelWeight);
    }
    return writer.ok();
}

bool readMesh(BinaryReader& reader, geometry::BMesh& mesh) {
    std::uint32_t vertexCount = 0U;
    if (!reader.readU32(vertexCount) || vertexCount > kMaxVertices) return false;
    std::vector<geometry::BMVert*> vertices;
    vertices.reserve(vertexCount);
    for (std::uint32_t i = 0U; i < vertexCount; ++i) {
        glm::dvec3 position{};
        std::uint32_t weightCount = 0U;
        if (!readVec3d(reader, position) || !reader.readU32(weightCount) || weightCount > kMaxWeights)
            return false;
        geometry::BMVert* vertex = mesh.addVertex(position);
        if (vertex == nullptr) return false;
        vertex->weights.resize(weightCount);
        for (float& weight : vertex->weights)
            if (!reader.readF32(weight)) return false;
        vertices.push_back(vertex);
    }

    std::uint32_t uvLayerCount = 0U;
    if (!reader.readU32(uvLayerCount) || uvLayerCount > kMaxUvLayers) return false;
    std::uint32_t faceCount = 0U;
    if (!reader.readU32(faceCount) || faceCount > kMaxFaces) return false;
    for (std::uint32_t faceIndex = 0U; faceIndex < faceCount; ++faceIndex) {
        std::uint32_t degree = 0U;
        bool selected = false;
        if (!reader.readU32(degree) || degree < 3U || degree > vertexCount ||
            !reader.readBool(selected)) return false;
        std::vector<geometry::BMVert*> faceVertices;
        std::vector<std::vector<glm::dvec2>> faceUvs;
        faceVertices.reserve(degree);
        faceUvs.reserve(degree);
        std::vector<bool> seen(vertexCount, false);
        for (std::uint32_t corner = 0U; corner < degree; ++corner) {
            std::uint32_t vertexIndex = 0U;
            std::uint32_t loopUvCount = 0U;
            if (!reader.readU32(vertexIndex) || vertexIndex >= vertexCount || seen[vertexIndex] ||
                !reader.readU32(loopUvCount) || loopUvCount > uvLayerCount) return false;
            seen[vertexIndex] = true;
            faceVertices.push_back(vertices[vertexIndex]);
            faceUvs.emplace_back(loopUvCount);
            for (glm::dvec2& uv : faceUvs.back())
                if (!readVec2d(reader, uv)) return false;
        }
        geometry::BMFace* face = mesh.addFace(faceVertices);
        if (face == nullptr || face->degree != degree) return false;
        face->selected = selected;
        geometry::BMLoop* loop = face->loop;
        for (std::uint32_t corner = 0U; corner < degree; ++corner) {
            loop->uv = std::move(faceUvs[corner]);
            loop = loop->next;
        }
    }

    std::uint32_t edgeCount = 0U;
    if (!reader.readU32(edgeCount) || edgeCount > kMaxEdges) return false;
    std::unordered_map<const geometry::BMVert*, std::uint32_t> vertexIndices;
    vertexIndices.reserve(vertices.size());
    for (std::uint32_t i = 0U; i < vertices.size(); ++i) vertexIndices.emplace(vertices[i], i);
    std::unordered_map<std::uint64_t, bool> seenEdges;
    seenEdges.reserve(edgeCount);
    for (std::uint32_t i = 0U; i < edgeCount; ++i) {
        std::uint32_t a = 0U, b = 0U;
        bool seam = false;
        float crease = 0.0f, bevelWeight = 0.0f;
        if (!reader.readU32(a) || !reader.readU32(b) || a >= vertexCount || b >= vertexCount || a == b ||
            !reader.readBool(seam) || !reader.readF32(crease) || !reader.readF32(bevelWeight)) return false;
        const std::uint64_t key = edgeKey(a, b);
        if (seenEdges.contains(key)) return false;
        seenEdges.emplace(key, true);
        geometry::EdgeHandle handle = mesh.findEdge(mesh.handle(vertices[a]), mesh.handle(vertices[b]));
        if (!handle) handle = mesh.createEdge(mesh.handle(vertices[a]), mesh.handle(vertices[b]));
        geometry::BMEdge* edge = mesh.resolve(handle);
        if (edge == nullptr) return false;
        edge->seam = seam;
        edge->crease = crease;
        edge->bevelWeight = bevelWeight;
    }
    const geometry::TopologyReport topology = mesh.validateTopology();
    return topology.is_valid;
}

void writeBevelOptions(BinaryWriter& w, const geometry::BevelOptions& o) {
    w.writeF64(o.width); w.writeU32(o.segments); w.writeF64(o.profile); w.writeBool(o.clampOverlap);
    w.writeU32(static_cast<std::uint32_t>(o.outer)); w.writeU32(static_cast<std::uint32_t>(o.inner));
    w.writeU32(static_cast<std::uint32_t>(o.offsetType));
}
bool readBevelOptions(BinaryReader& r, geometry::BevelOptions& o) {
    std::uint32_t outer = 0U, inner = 0U, offset = 0U;
    return r.readF64(o.width) && r.readU32(o.segments) && r.readF64(o.profile) &&
        r.readBool(o.clampOverlap) && r.readU32(outer) && r.readU32(inner) && r.readU32(offset) &&
        outer <= static_cast<std::uint32_t>(geometry::BevelMiter::Arc) &&
        inner <= static_cast<std::uint32_t>(geometry::BevelMiter::Arc) &&
        offset <= static_cast<std::uint32_t>(geometry::BevelOffsetType::WIDTH) &&
        ((o.outer = static_cast<geometry::BevelMiter>(outer)), true) &&
        ((o.inner = static_cast<geometry::BevelMiter>(inner)), true) &&
        ((o.offsetType = static_cast<geometry::BevelOffsetType>(offset)), true);
}

void writeModifierParams(BinaryWriter& w, const scene::ModifierEntry& entry,
                         const std::unordered_map<std::uint64_t, std::uint32_t>& ids,
                         const scene::Scene& source) {
    w.writeU64(entry.id); (void)w.writeString(entry.name); w.writeBool(entry.enabled);
    w.writeU32(static_cast<std::uint32_t>(entry.params.index()));
    std::visit([&](const auto& params) {
        using T = std::decay_t<decltype(params)>;
        if constexpr (std::is_same_v<T, scene::BevelModifierParams>) {
            w.writeU32(static_cast<std::uint32_t>(params.filter)); w.writeF32(params.sharpAngleRadians);
            writeBevelOptions(w, params.options);
        } else if constexpr (std::is_same_v<T, scene::InsetModifierParams>) {
            w.writeU32(static_cast<std::uint32_t>(params.filter)); w.writeVec3(params.normalTarget);
            w.writeF32(params.minNormalDot); w.writeF32(params.options.thickness); w.writeF32(params.options.depth);
            w.writeBool(params.options.individual); w.writeBool(params.options.useBoundary);
            w.writeBool(params.options.outset); w.writeBool(params.options.offsetEven); w.writeBool(params.options.clamp);
        } else if constexpr (std::is_same_v<T, scene::ExtrudeModifierParams>) {
            w.writeU32(static_cast<std::uint32_t>(params.filter)); w.writeVec3(params.normalTarget);
            w.writeF32(params.minNormalDot); w.writeU32(static_cast<std::uint32_t>(params.options.mode));
            w.writeVec3(params.options.direction); w.writeBool(params.options.useCustomDirection);
            w.writeF32(params.options.distance); w.writeBool(params.options.offsetEven);
            w.writeBool(params.options.closeOpenSheet);
        } else if constexpr (std::is_same_v<T, scene::PokeModifierParams>) {
            w.writeU32(static_cast<std::uint32_t>(params.filter)); w.writeVec3(params.normalTarget);
            w.writeF32(params.minNormalDot); w.writeF32(params.options.offset);
            w.writeBool(params.options.relativeOffset);
            w.writeU32(static_cast<std::uint32_t>(params.options.centerMode));
        } else if constexpr (std::is_same_v<T, scene::BisectModifierParams>) {
            w.writeVec3(params.options.planeOrigin); w.writeVec3(params.options.planeNormal);
            w.writeF32(params.options.planeEpsilon); w.writeBool(params.options.clearInner);
            w.writeBool(params.options.clearOuter); w.writeBool(params.options.fillCut);
            w.writeBool(params.options.splitUncutNeighbors);
        } else if constexpr (std::is_same_v<T, scene::SpinModifierParams>) {
            w.writeU32(params.options.steps); w.writeF32(params.options.angleRadians);
            w.writeVec3(params.options.center); w.writeVec3(params.options.axis);
            w.writeBool(params.options.autoMerge360); w.writeF32(params.options.mergeTolerance);
        } else if constexpr (std::is_same_v<T, scene::BooleanModifierParams>) {
            w.writeU32(static_cast<std::uint32_t>(params.operation));
            const auto found = ids.find(nodeKey(params.operandNode));
            const std::uint32_t operandId = source.getNode(params.operandNode) != nullptr && found != ids.end()
                ? found->second : kInvalidId;
            w.writeU32(operandId); w.writeBool(params.options.allowEmptyResult);
            w.writeBool(params.options.validateClosedManifoldInput); w.writeBool(params.useWorldSpaceTransform);
        }
    }, entry.params);
}

bool readModifierParams(BinaryReader& r, scene::ModifierEntry& entry, std::uint32_t nodeCount,
                        std::uint32_t& booleanOperandId) {
    std::uint32_t type = 0U;
    if (!r.readU64(entry.id) || entry.id == 0U || !r.readString(entry.name) ||
        !r.readBool(entry.enabled) || !r.readU32(type) || type > 6U) return false;
    booleanOperandId = kInvalidId;
    if (type == 0U) {
        scene::BevelModifierParams p; std::uint32_t filter = 0U;
        if (!r.readU32(filter) || filter > 1U || !r.readF32(p.sharpAngleRadians) ||
            !readBevelOptions(r, p.options)) return false;
        p.filter = static_cast<scene::EdgeFilterMode>(filter); entry.params = p;
    } else if (type == 1U) {
        scene::InsetModifierParams p; std::uint32_t filter = 0U;
        if (!r.readU32(filter) || filter > 1U || !r.readVec3(p.normalTarget) || !r.readF32(p.minNormalDot) ||
            !r.readF32(p.options.thickness) || !r.readF32(p.options.depth) ||
            !r.readBool(p.options.individual) || !r.readBool(p.options.useBoundary) ||
            !r.readBool(p.options.outset) || !r.readBool(p.options.offsetEven) ||
            !r.readBool(p.options.clamp)) return false;
        p.filter = static_cast<scene::FaceFilterMode>(filter); entry.params = p;
    } else if (type == 2U) {
        scene::ExtrudeModifierParams p; std::uint32_t filter = 0U, mode = 0U;
        if (!r.readU32(filter) || filter > 1U || !r.readVec3(p.normalTarget) || !r.readF32(p.minNormalDot) ||
            !r.readU32(mode) || mode > static_cast<std::uint32_t>(geometry::ExtrudeMode::AlongNormals) ||
            !r.readVec3(p.options.direction) || !r.readBool(p.options.useCustomDirection) ||
            !r.readF32(p.options.distance) || !r.readBool(p.options.offsetEven) ||
            !r.readBool(p.options.closeOpenSheet)) return false;
        p.filter = static_cast<scene::FaceFilterMode>(filter);
        p.options.mode = static_cast<geometry::ExtrudeMode>(mode); entry.params = p;
    } else if (type == 3U) {
        scene::PokeModifierParams p; std::uint32_t filter = 0U, center = 0U;
        if (!r.readU32(filter) || filter > 1U || !r.readVec3(p.normalTarget) || !r.readF32(p.minNormalDot) ||
            !r.readF32(p.options.offset) || !r.readBool(p.options.relativeOffset) ||
            !r.readU32(center) || center > static_cast<std::uint32_t>(geometry::PokeCenterMode::BoundsCenter)) return false;
        p.filter = static_cast<scene::FaceFilterMode>(filter);
        p.options.centerMode = static_cast<geometry::PokeCenterMode>(center); entry.params = p;
    } else if (type == 4U) {
        scene::BisectModifierParams p;
        if (!r.readVec3(p.options.planeOrigin) || !r.readVec3(p.options.planeNormal) ||
            !r.readF32(p.options.planeEpsilon) || !r.readBool(p.options.clearInner) ||
            !r.readBool(p.options.clearOuter) || !r.readBool(p.options.fillCut) ||
            !r.readBool(p.options.splitUncutNeighbors)) return false;
        entry.params = p;
    } else if (type == 5U) {
        scene::SpinModifierParams p;
        if (!r.readU32(p.options.steps) || !r.readF32(p.options.angleRadians) ||
            !r.readVec3(p.options.center) || !r.readVec3(p.options.axis) ||
            !r.readBool(p.options.autoMerge360) || !r.readF32(p.options.mergeTolerance)) return false;
        entry.params = p;
    } else {
        scene::BooleanModifierParams p; std::uint32_t operation = 0U;
        if (!r.readU32(operation) || operation > static_cast<std::uint32_t>(geometry::BooleanOperation::Intersection) ||
            !r.readU32(booleanOperandId) ||
            (booleanOperandId != kInvalidId && booleanOperandId >= nodeCount) ||
            !r.readBool(p.options.allowEmptyResult) ||
            !r.readBool(p.options.validateClosedManifoldInput) || !r.readBool(p.useWorldSpaceTransform)) return false;
        p.operation = static_cast<geometry::BooleanOperation>(operation); entry.params = p;
    }
    return true;
}

struct NodeRecord {
    std::uint32_t parent = kInvalidId;
    std::string name;
    scene::NodeKind kind = scene::NodeKind::Empty;
    scene::Transform transform{};
    bool visible = true;
    bool selected = false;
    bool active = false;
    bool hasActiveUv = false;
    std::uint32_t activeUv = 0U;
    std::unique_ptr<geometry::BMesh> mesh;
    std::vector<scene::ModifierEntry> modifiers;
    std::vector<std::uint32_t> booleanOperands;
};

bool noParentCycle(const std::vector<NodeRecord>& records) {
    std::vector<std::uint8_t> state(records.size(), 0U);
    for (std::uint32_t start = 0U; start < records.size(); ++start) {
        std::uint32_t current = start;
        std::vector<std::uint32_t> path;
        while (current != kInvalidId) {
            if (current >= records.size()) return false;
            if (state[current] == 1U) return false;
            if (state[current] == 2U) break;
            state[current] = 1U;
            path.push_back(current);
            current = records[current].parent;
        }
        for (std::uint32_t id : path) state[id] = 2U;
    }
    return true;
}

}  // namespace

IoResult serializeProjectToBytes(const scene::Scene& sourceScene, const scene::OrbitCamera& camera,
                                 std::vector<std::uint8_t>& outBytes) {
    std::vector<scene::NodeHandle> handles = sourceScene.nodes();
    std::sort(handles.begin(), handles.end(), [](scene::NodeHandle a, scene::NodeHandle b) {
        return a.index < b.index;
    });
    if (handles.size() > kMaxNodes) return {false, "Scene exceeds the maximum node count", 0U};
    std::unordered_map<std::uint64_t, std::uint32_t> ids;
    ids.reserve(handles.size());
    for (std::uint32_t i = 0U; i < handles.size(); ++i) ids.emplace(nodeKey(handles[i]), i);

    BinaryWriter payload;
    payload.writeVec3(camera.target); payload.writeF32(camera.distance); payload.writeF32(camera.yaw);
    payload.writeF32(camera.pitch); payload.writeF32(camera.fovYRadians); payload.writeF32(camera.nearPlane);
    payload.writeF32(camera.farPlane); payload.writeBool(camera.orthographic);
    payload.writeF32(camera.orthoHalfHeight); payload.writeBool(camera.vulkanClipY);
    payload.writeU32(camera.viewportWidth); payload.writeU32(camera.viewportHeight);
    payload.writeU32(static_cast<std::uint32_t>(handles.size()));

    for (std::uint32_t id = 0U; id < handles.size(); ++id) {
        const scene::SceneNodeData* node = sourceScene.getNode(handles[id]);
        if (node == nullptr) return {false, "Scene contains a stale node handle", 0U};
        if (node->kind != scene::NodeKind::Empty && node->kind != scene::NodeKind::Mesh)
            return {false, "AETH version 1 supports Empty and Mesh scene nodes only", 0U};
        const auto parent = ids.find(nodeKey(node->parent));
        const std::uint32_t parentId = node->parent.valid() && parent != ids.end() ? parent->second : kInvalidId;
        payload.writeU32(id); payload.writeU32(parentId);
        if (!payload.writeString(node->name)) return {false, "Node name exceeds the safe string limit", 0U};
        payload.writeU32(node->kind == scene::NodeKind::Mesh ? 1U : 0U);
        payload.writeVec3(node->localTransform.position);
        payload.writeQuat(node->localTransform.rotation);
        payload.writeVec3(node->localTransform.scale);
        payload.writeBool(node->visible); payload.writeBool(sourceScene.isSelected(handles[id]));
        payload.writeBool(sourceScene.activeNode() == handles[id]);
        payload.writeBool(node->activeUvLayer.has_value());
        payload.writeU32(node->activeUvLayer.value_or(0U));
        if (node->kind == scene::NodeKind::Mesh) {
            if (!node->baseMesh || !writeMesh(payload, *node->baseMesh))
                return {false, "Mesh serialization failed topology or size validation", 0U};
        }
    }

    for (scene::NodeHandle handle : handles) {
        const scene::SceneNodeData* node = sourceScene.getNode(handle);
        if (node == nullptr || node->modifierStack.size() > kMaxModifiers)
            return {false, "Modifier stack exceeds the safe maximum", 0U};
        payload.writeU32(static_cast<std::uint32_t>(node->modifierStack.size()));
        for (const scene::ModifierEntry& entry : node->modifierStack)
            writeModifierParams(payload, entry, ids, sourceScene);
    }
    if (!payload.ok() || payload.bytes().size() > kMaxPayload ||
        payload.bytes().size() > std::numeric_limits<std::uint32_t>::max())
        return {false, "Serialized project exceeds the payload size limit", 0U};

    BinaryWriter file;
    file.writeBytes(kMagic.data(), kMagic.size());
    file.writeU32(kVersion); file.writeU32(0U);
    file.writeU32(static_cast<std::uint32_t>(payload.bytes().size()));
    file.writeU32(computeCrc32(payload.bytes().data(), payload.bytes().size()));
    file.writeBytes(payload.bytes());
    if (!file.ok() || file.bytes().size() != kHeaderSize + payload.bytes().size())
        return {false, "Failed to assemble AETH file header", 0U};
    outBytes = file.takeBytes();
    return {true, {}, 0U};
}

IoResult deserializeProjectFromBytes(const std::vector<std::uint8_t>& bytes,
                                     scene::Scene& outScene, scene::OrbitCamera& outCamera) {
    if (bytes.size() < kHeaderSize) return {false, "AETH header is truncated or missing", 0U};
    if (bytes.size() > kMaxPayload + kHeaderSize) return {false, "AETH file exceeds the maximum size", 0U};
    BinaryReader header(bytes.data(), kHeaderSize);
    std::array<std::uint8_t, 8U> magic{};
    std::uint32_t version = 0U, flags = 0U, payloadSize = 0U, payloadCrc = 0U;
    if (!header.readBytes(magic.data(), magic.size()) || magic != kMagic)
        return {false, "Invalid AETH magic signature", 0U};
    if (!header.readU32(version) || version != kVersion)
        return {false, "Unsupported AETH version (expected version 1)", 0U};
    if (!header.readU32(flags) || !header.readU32(payloadSize) || !header.readU32(payloadCrc))
        return {false, "Malformed AETH header fields", 0U};
    (void)flags;
    if (payloadSize != bytes.size() - kHeaderSize)
        return {false, "AETH payload size does not match the file length", 0U};
    const std::uint8_t* payloadData = bytes.data() + kHeaderSize;
    if (computeCrc32(payloadData, payloadSize) != payloadCrc)
        return {false, "AETH payload CRC32 mismatch", 0U};

    BinaryReader reader(payloadData, payloadSize);
    scene::OrbitCamera camera;
    if (!reader.readVec3(camera.target) || !reader.readF32(camera.distance) ||
        !reader.readF32(camera.yaw) || !reader.readF32(camera.pitch) ||
        !reader.readF32(camera.fovYRadians) || !reader.readF32(camera.nearPlane) ||
        !reader.readF32(camera.farPlane) || !reader.readBool(camera.orthographic) ||
        !reader.readF32(camera.orthoHalfHeight) || !reader.readBool(camera.vulkanClipY) ||
        !reader.readU32(camera.viewportWidth) || !reader.readU32(camera.viewportHeight))
        return {false, "Invalid or truncated OrbitCamera data", 0U};
    if (!(camera.distance > 0.0f) || !(camera.nearPlane > 0.0f) ||
        !(camera.farPlane > camera.nearPlane) || !(camera.fovYRadians > 0.0f) ||
        !(camera.orthoHalfHeight > 0.0f))
        return {false, "OrbitCamera contains out-of-range projection parameters", 0U};

    std::uint32_t nodeCount = 0U;
    if (!reader.readU32(nodeCount) || nodeCount > kMaxNodes)
        return {false, "Invalid or excessive scene node count", 0U};
    std::vector<NodeRecord> records;
    records.reserve(nodeCount);
    for (std::uint32_t i = 0U; i < nodeCount; ++i) {
        NodeRecord record;
        std::uint32_t serializedId = 0U, kind = 0U;
        if (!reader.readU32(serializedId) || serializedId != i || !reader.readU32(record.parent) ||
            !reader.readString(record.name) || !reader.readU32(kind) || kind > 1U ||
            !reader.readVec3(record.transform.position) || !reader.readQuat(record.transform.rotation) ||
            !reader.readVec3(record.transform.scale) || !reader.readBool(record.visible) ||
            !reader.readBool(record.selected) || !reader.readBool(record.active) ||
            !reader.readBool(record.hasActiveUv) || !reader.readU32(record.activeUv))
            return {false, "Invalid scene node record", 0U};
        if (record.parent != kInvalidId && record.parent >= nodeCount)
            return {false, "Scene node references an out-of-range parent ID", 0U};
        record.kind = kind == 1U ? scene::NodeKind::Mesh : scene::NodeKind::Empty;
        if (record.kind == scene::NodeKind::Mesh) {
            record.mesh = std::make_unique<geometry::BMesh>();
            if (!readMesh(reader, *record.mesh))
                return {false, "Mesh data failed bounds or topology validation", 0U};
        }
        records.push_back(std::move(record));
    }
    if (!noParentCycle(records)) return {false, "Scene hierarchy contains a parent cycle", 0U};

    for (std::uint32_t nodeId = 0U; nodeId < nodeCount; ++nodeId) {
        std::uint32_t modifierCount = 0U;
        if (!reader.readU32(modifierCount) || modifierCount > kMaxModifiers)
            return {false, "Invalid or excessive modifier count", 0U};
        records[nodeId].modifiers.reserve(modifierCount);
        records[nodeId].booleanOperands.reserve(modifierCount);
        for (std::uint32_t i = 0U; i < modifierCount; ++i) {
            scene::ModifierEntry entry;
            std::uint32_t operandId = kInvalidId;
            if (!readModifierParams(reader, entry, nodeCount, operandId))
                return {false, "Invalid modifier data or parameter enum", 0U};
            records[nodeId].modifiers.push_back(std::move(entry));
            records[nodeId].booleanOperands.push_back(operandId);
        }
    }
    if (!reader.ok() || reader.remaining() != 0U)
        return {false, "AETH payload contains truncated or trailing data", 0U};

    scene::Scene tempScene;
    std::vector<scene::NodeHandle> newHandles;
    newHandles.reserve(nodeCount);
    for (NodeRecord& record : records) {
        scene::NodeHandle handle;
        if (record.kind == scene::NodeKind::Mesh) {
            if (!record.mesh) return {false, "Mesh record has no mesh data", 0U};
            handle = tempScene.createMeshNode(record.name, std::move(*record.mesh));
        } else {
            handle = tempScene.createNode(record.name, scene::NodeKind::Empty);
        }
        if (!handle.valid()) return {false, "Unable to allocate scene node during load", 0U};
        scene::SceneNodeData* node = tempScene.getNode(handle);
        node->localTransform = record.transform;
        node->visible = record.visible;
        newHandles.push_back(handle);
    }
    for (std::uint32_t i = 0U; i < nodeCount; ++i) {
        NodeRecord& record = records[i];
        if (record.parent != kInvalidId && !tempScene.setParent(newHandles[i], newHandles[record.parent], false))
            return {false, "Unable to restore scene hierarchy", 0U};
        if (record.kind == scene::NodeKind::Mesh && record.hasActiveUv &&
            !tempScene.setNodeActiveUvLayer(newHandles[i], record.activeUv))
            return {false, "Unable to restore active UV layer", 0U};
    }
    for (std::uint32_t nodeId = 0U; nodeId < nodeCount; ++nodeId) {
        NodeRecord& record = records[nodeId];
        for (std::size_t i = 0U; i < record.modifiers.size(); ++i) {
            if (auto* boolean = std::get_if<scene::BooleanModifierParams>(&record.modifiers[i].params)) {
                const std::uint32_t operandId = record.booleanOperands[i];
                boolean->operandNode = operandId == kInvalidId ? scene::NodeHandle{} : newHandles[operandId];
            }
        }
        if (!record.modifiers.empty()) {
            if (record.kind != scene::NodeKind::Mesh ||
                !tempScene.replaceModifierStack(newHandles[nodeId], record.modifiers))
                return {false, "Unable to restore a modifier stack on its scene node", 0U};
        }
    }
    for (std::uint32_t i = 0U; i < nodeCount; ++i)
        if (records[i].selected) tempScene.selectNode(newHandles[i], true);
    for (std::uint32_t i = 0U; i < nodeCount; ++i)
        if (records[i].active) tempScene.setActiveNode(newHandles[i]);

    if (!tempScene.validateHierarchy()) return {false, "Restored scene hierarchy failed validation", 0U};
    tempScene.updateWorldTransforms();
    (void)tempScene.evaluateAllDirtyNodes();

    // Commit only after every structural and semantic check has passed. Scene intentionally
    // has no public move-assignment API, so rebuild the destination from the validated temporary.
    std::vector<scene::NodeHandle> oldHandles = outScene.nodes();
    for (scene::NodeHandle oldHandle : oldHandles) {
        const scene::SceneNodeData* oldNode = outScene.getNode(oldHandle);
        if (oldNode != nullptr && !oldNode->parent.valid()) (void)outScene.destroyNode(oldHandle, true);
    }
    const std::vector<scene::NodeHandle> tempHandles = tempScene.nodes();
    std::unordered_map<std::uint64_t, scene::NodeHandle> remapped;
    std::vector<scene::NodeHandle> committedHandles;
    committedHandles.reserve(tempHandles.size());
    for (scene::NodeHandle tempHandle : tempHandles) {
        const scene::SceneNodeData* sourceNode = tempScene.getNode(tempHandle);
        if (sourceNode == nullptr) return {false, "Validated scene changed during commit", 0U};
        scene::NodeHandle newHandle;
        if (sourceNode->kind == scene::NodeKind::Mesh) {
            if (!sourceNode->baseMesh) return {false, "Validated mesh disappeared during commit", 0U};
            newHandle = outScene.createMeshNode(sourceNode->name, sourceNode->baseMesh->clone());
        } else {
            newHandle = outScene.createNode(sourceNode->name, scene::NodeKind::Empty);
        }
        if (!newHandle.valid()) return {false, "Unable to commit validated scene node", 0U};
        scene::SceneNodeData* destinationNode = outScene.getNode(newHandle);
        destinationNode->localTransform = sourceNode->localTransform;
        destinationNode->visible = sourceNode->visible;
        remapped.emplace(nodeKey(tempHandle), newHandle);
        committedHandles.push_back(newHandle);
    }
    for (std::size_t i = 0U; i < tempHandles.size(); ++i) {
        const scene::SceneNodeData* sourceNode = tempScene.getNode(tempHandles[i]);
        if (sourceNode->parent.valid()) {
            const auto parent = remapped.find(nodeKey(sourceNode->parent));
            if (parent == remapped.end() || !outScene.setParent(committedHandles[i], parent->second, false))
                return {false, "Unable to commit validated scene hierarchy", 0U};
        }
        if (sourceNode->activeUvLayer.has_value())
            (void)outScene.setNodeActiveUvLayer(committedHandles[i], sourceNode->activeUvLayer);
    }
    for (std::size_t i = 0U; i < tempHandles.size(); ++i) {
        const scene::SceneNodeData* sourceNode = tempScene.getNode(tempHandles[i]);
        if (sourceNode->modifierStack.empty()) continue;
        std::vector<scene::ModifierEntry> modifiers = sourceNode->modifierStack;
        for (scene::ModifierEntry& modifier : modifiers) {
            if (auto* boolean = std::get_if<scene::BooleanModifierParams>(&modifier.params)) {
                const auto operand = remapped.find(nodeKey(boolean->operandNode));
                boolean->operandNode = operand == remapped.end() ? scene::NodeHandle{} : operand->second;
            }
        }
        if (!outScene.replaceModifierStack(committedHandles[i], modifiers))
            return {false, "Unable to commit validated modifier stack", 0U};
    }
    for (std::size_t i = 0U; i < tempHandles.size(); ++i)
        if (tempScene.isSelected(tempHandles[i])) outScene.selectNode(committedHandles[i], true);
    const scene::NodeHandle tempActive = tempScene.activeNode();
    if (tempActive.valid()) {
        const auto active = remapped.find(nodeKey(tempActive));
        if (active != remapped.end()) outScene.setActiveNode(active->second);
    }
    outScene.updateWorldTransforms();
    (void)outScene.evaluateAllDirtyNodes();
    outCamera = camera;
    return {true, {}, 0U};
}

}  // namespace aether::io
