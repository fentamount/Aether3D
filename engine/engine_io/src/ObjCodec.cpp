#include "aether/io/ObjCodec.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace aether::io {
namespace {

std::string safeObjectName(const std::string& input) {
    std::string output;
    output.reserve(input.size());
    for (char c : input) output.push_back((c == '\n' || c == '\r' || c == '\t' || c == ' ') ? '_' : c);
    return output.empty() ? "Object" : output;
}

float dot3(const glm::vec3& a, const glm::vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
glm::vec3 normalize3(const glm::vec3& value) {
    const float len2 = dot3(value, value);
    if (!(len2 > 1.0e-30f) || !std::isfinite(len2)) return {0.0f, 0.0f, 1.0f};
    const float inv = 1.0f / std::sqrt(len2);
    return {value.x * inv, value.y * inv, value.z * inv};
}
glm::vec3 toVec3(const glm::dvec3& value) {
    return {static_cast<float>(value.x), static_cast<float>(value.y), static_cast<float>(value.z)};
}

struct ObjOffsets {
    std::uint64_t vertex = 0U;
    std::uint64_t uv = 0U;
    std::uint64_t normal = 0U;
};

bool writeOneMesh(const geometry::BMesh& mesh, const std::string& objectName,
                  std::ostringstream& output, const ObjExportOptions& options,
                  ObjOffsets& offsets, const glm::mat4* worldMatrix, std::optional<std::uint32_t> activeUv) {
    const std::vector<geometry::BMVert*> vertices = mesh.vertices();
    const std::vector<geometry::BMFace*> faces = mesh.faces();
    std::unordered_map<const geometry::BMVert*, std::uint64_t> vertexIndices;
    vertexIndices.reserve(vertices.size());
    output << "o " << safeObjectName(objectName) << '\n';
    for (const geometry::BMVert* vertex : vertices) {
        glm::vec3 position = toVec3(vertex->co);
        if (worldMatrix != nullptr) position = scene::mat4TransformPoint(*worldMatrix, position);
        if (!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z)) return false;
        ++offsets.vertex;
        vertexIndices.emplace(vertex, offsets.vertex);
        output << "v " << position.x << ' ' << position.y << ' ' << position.z << '\n';
    }

    std::optional<glm::mat4> normalMatrix;
    if (worldMatrix != nullptr) {
        glm::mat4 inverse(1.0f);
        if (!scene::mat4TryInverse(*worldMatrix, inverse)) return false;
        normalMatrix = scene::mat4Transpose(inverse);
    }

    const std::uint32_t uvLayer = options.uvLayerOverride.value_or(activeUv.value_or(0U));
    for (const geometry::BMFace* face : faces) {
        std::vector<const geometry::BMLoop*> corners;
        corners.reserve(face->degree);
        const geometry::BMLoop* loop = face->loop;
        for (std::uint32_t corner = 0U; corner < face->degree; ++corner) {
            if (loop == nullptr) return false;
            corners.push_back(loop);
            loop = loop->next;
        }
        const bool faceHasUvs = options.exportUvs && std::all_of(corners.begin(), corners.end(),
            [uvLayer](const geometry::BMLoop* corner) { return corner->uv.size() > uvLayer; });
        std::vector<std::uint64_t> uvIndices;
        uvIndices.reserve(corners.size());
        if (faceHasUvs) {
            for (const geometry::BMLoop* corner : corners) {
                const glm::dvec2& uv = corner->uv[uvLayer];
                if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
                ++offsets.uv;
                uvIndices.push_back(offsets.uv);
                output << "vt " << uv.x << ' ' << uv.y << '\n';
            }
        }

        std::uint64_t normalIndex = 0U;
        if (options.exportNormals) {
            glm::vec3 normal = toVec3(face->normal);
            if (normalMatrix.has_value()) normal = scene::mat4TransformVector(*normalMatrix, normal);
            normal = normalize3(normal);
            if (!std::isfinite(normal.x) || !std::isfinite(normal.y) || !std::isfinite(normal.z)) return false;
            ++offsets.normal;
            normalIndex = offsets.normal;
            output << "vn " << normal.x << ' ' << normal.y << ' ' << normal.z << '\n';
        }

        output << "f";
        for (std::size_t cornerIndex = 0U; cornerIndex < corners.size(); ++cornerIndex) {
            const auto vertex = vertexIndices.find(corners[cornerIndex]->vert);
            if (vertex == vertexIndices.end()) return false;
            output << ' ' << vertex->second;
            if (faceHasUvs && options.exportNormals)
                output << '/' << uvIndices[cornerIndex] << '/' << normalIndex;
            else if (faceHasUvs) output << '/' << uvIndices[cornerIndex];
            else if (options.exportNormals) output << "//" << normalIndex;
        }
        output << '\n';
    }
    return static_cast<bool>(output);
}

struct ObjFaceCorner {
    std::uint32_t vertex = 0U;
    std::optional<std::uint32_t> uv;
    std::optional<std::uint32_t> normal;
};
struct ObjFaceRecord { std::vector<ObjFaceCorner> corners; };
struct ObjObjectRecord { std::string name = "Object"; std::vector<ObjFaceRecord> faces; };

bool parseFloatToken(const std::string& token, float& value, bool rejectNonFinite) {
    std::istringstream stream(token);
    stream.imbue(std::locale::classic());
    stream >> value;
    if (!stream || !stream.eof()) return false;
    return !rejectNonFinite || std::isfinite(value);
}

bool resolveObjIndex(const std::string& token, std::size_t currentCount, std::uint32_t& output) {
    if (token.empty()) return false;
    std::int64_t raw = 0;
    try {
        std::size_t consumed = 0U;
        raw = std::stoll(token, &consumed, 10);
        if (consumed != token.size()) return false;
    } catch (...) { return false; }
    if (raw == 0) return false;
    const std::int64_t resolved = raw > 0 ? raw - 1 : static_cast<std::int64_t>(currentCount) + raw;
    if (resolved < 0 || static_cast<std::uint64_t>(resolved) >= currentCount ||
        resolved > std::numeric_limits<std::uint32_t>::max()) return false;
    output = static_cast<std::uint32_t>(resolved);
    return true;
}

}  // namespace

IoResult exportMeshToObjString(const geometry::BMesh& mesh, const std::string& objectName,
                               std::string& outObj, const ObjExportOptions& options) {
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    ObjOffsets offsets;
    if (!writeOneMesh(mesh, objectName, output, options, offsets, nullptr, std::nullopt))
        return {false, "Mesh contains invalid topology or non-finite attributes", 0U};
    outObj = output.str();
    return {true, {}, 0U};
}

IoResult exportSceneToObjString(scene::Scene& scene, std::string& outObj,
                                const ObjExportOptions& options) {
    scene.updateWorldTransforms();
    if (options.useEvaluatedMesh) (void)scene.evaluateAllDirtyNodes();
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    ObjOffsets offsets;
    std::vector<scene::NodeHandle> handles = scene.nodes();
    std::sort(handles.begin(), handles.end(), [](scene::NodeHandle a, scene::NodeHandle b) { return a.index < b.index; });
    for (scene::NodeHandle handle : handles) {
        const scene::SceneNodeData* node = scene.getNode(handle);
        if (node == nullptr || !node->baseMesh) continue;
        if (options.onlySelected && !scene.isSelected(handle)) continue;
        const geometry::BMesh* mesh = options.useEvaluatedMesh ? scene.evaluatedMesh(handle) : node->baseMesh.get();
        if (mesh == nullptr) return {false, "Unable to evaluate mesh node for OBJ export", 0U};
        const glm::mat4* world = options.applyWorldTransform ? &scene.worldMatrix(handle) : nullptr;
        if (!writeOneMesh(*mesh, node->name, output, options, offsets, world, node->activeUvLayer))
            return {false, "Scene mesh contains invalid topology or non-finite attributes", 0U};
    }
    outObj = output.str();
    return {true, {}, 0U};
}

IoResult importObjFromString(const std::string& objText, std::vector<ObjImportedMesh>& outMeshes,
                             const ObjImportOptions& options) {
    if (!std::isfinite(options.scale) || (options.rejectNonFinite && !std::isfinite(options.scale)))
        return {false, "OBJ import scale must be finite", 0U};
    std::vector<glm::dvec3> positions;
    std::vector<glm::dvec2> uvs;
    std::vector<glm::vec3> normals;
    std::vector<ObjObjectRecord> objects(1U);
    std::istringstream input(objText);
    input.imbue(std::locale::classic());
    std::string line;
    std::size_t lineNumber = 0U;
    while (std::getline(input, line)) {
        ++lineNumber;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::size_t comment = line.find('#');
        if (comment != std::string::npos) line.resize(comment);
        std::istringstream row(line);
        row.imbue(std::locale::classic());
        std::string command;
        if (!(row >> command)) continue;
        if (command == "o" || command == "g") {
            std::string name;
            std::getline(row >> std::ws, name);
            if (!objects.back().faces.empty()) objects.emplace_back();
            objects.back().name = name.empty() ? "Object" : name;
        } else if (command == "v") {
            std::array<std::string, 3U> tokens{};
            if (!(row >> tokens[0] >> tokens[1] >> tokens[2]))
                return {false, "Malformed vertex at line " + std::to_string(lineNumber), 0U};
            std::array<double, 3U> value{};
            for (std::size_t i = 0U; i < 3U; ++i) {
                float parsed = 0.0f;
                if (!parseFloatToken(tokens[i], parsed, options.rejectNonFinite))
                    return {false, "Invalid or non-finite vertex at line " + std::to_string(lineNumber), 0U};
                value[i] = static_cast<double>(parsed) * options.scale;
            }
            if (!std::isfinite(value[0]) || !std::isfinite(value[1]) || !std::isfinite(value[2]))
                return {false, "Scaled vertex is non-finite at line " + std::to_string(lineNumber), 0U};
            positions.emplace_back(value[0], value[1], value[2]);
        } else if (command == "vt") {
            std::string uToken, vToken;
            if (!(row >> uToken >> vToken)) return {false, "Malformed texture coordinate at line " + std::to_string(lineNumber), 0U};
            float u = 0.0f, v = 0.0f;
            if (!parseFloatToken(uToken, u, options.rejectNonFinite) || !parseFloatToken(vToken, v, options.rejectNonFinite))
                return {false, "Invalid texture coordinate at line " + std::to_string(lineNumber), 0U};
            uvs.emplace_back(static_cast<double>(u), static_cast<double>(v));
        } else if (command == "vn") {
            std::string xToken, yToken, zToken;
            if (!(row >> xToken >> yToken >> zToken)) return {false, "Malformed normal at line " + std::to_string(lineNumber), 0U};
            float x = 0.0f, y = 0.0f, z = 0.0f;
            if (!parseFloatToken(xToken, x, options.rejectNonFinite) || !parseFloatToken(yToken, y, options.rejectNonFinite) ||
                !parseFloatToken(zToken, z, options.rejectNonFinite))
                return {false, "Invalid normal at line " + std::to_string(lineNumber), 0U};
            normals.push_back({x, y, z});
        } else if (command == "f") {
            ObjFaceRecord face;
            std::string token;
            while (row >> token) {
                std::array<std::string, 3U> parts{};
                std::size_t part = 0U;
                std::size_t begin = 0U;
                for (std::size_t i = 0U; i <= token.size(); ++i) {
                    if (i == token.size() || token[i] == '/') {
                        if (part >= parts.size()) return {false, "Malformed face index at line " + std::to_string(lineNumber), 0U};
                        parts[part++] = token.substr(begin, i - begin);
                        begin = i + 1U;
                    }
                }
                ObjFaceCorner corner;
                if (parts[0].empty() || !resolveObjIndex(parts[0], positions.size(), corner.vertex))
                    return {false, "Face vertex index is zero or out of range at line " + std::to_string(lineNumber), 0U};
                if (part >= 2U && !parts[1].empty()) {
                    std::uint32_t index = 0U;
                    if (!resolveObjIndex(parts[1], uvs.size(), index))
                        return {false, "Face UV index is zero or out of range at line " + std::to_string(lineNumber), 0U};
                    corner.uv = index;
                }
                if (part >= 3U && !parts[2].empty()) {
                    std::uint32_t index = 0U;
                    if (!resolveObjIndex(parts[2], normals.size(), index))
                        return {false, "Face normal index is zero or out of range at line " + std::to_string(lineNumber), 0U};
                    corner.normal = index;
                }
                face.corners.push_back(corner);
            }
            if (face.corners.size() < 3U)
                return {false, "Face has fewer than three vertices at line " + std::to_string(lineNumber), 0U};
            std::vector<std::uint32_t> unique;
            unique.reserve(face.corners.size());
            for (const ObjFaceCorner& corner : face.corners) unique.push_back(corner.vertex);
            std::sort(unique.begin(), unique.end());
            if (std::adjacent_find(unique.begin(), unique.end()) != unique.end())
                return {false, "Face has fewer than three unique vertices at line " + std::to_string(lineNumber), 0U};
            objects.back().faces.push_back(std::move(face));
        }
    }

    std::vector<ObjImportedMesh> parsedMeshes;
    for (ObjObjectRecord& object : objects) {
        if (object.faces.empty()) continue;
        ObjImportedMesh imported;
        imported.name = object.name;
        std::unordered_map<std::uint32_t, geometry::BMVert*> localVertices;
        bool hasAnyUv = false;
        for (const ObjFaceRecord& face : object.faces)
            for (const ObjFaceCorner& corner : face.corners) hasAnyUv = hasAnyUv || corner.uv.has_value();
        for (const ObjFaceRecord& face : object.faces) {
            std::vector<geometry::BMVert*> faceVertices;
            faceVertices.reserve(face.corners.size());
            for (const ObjFaceCorner& corner : face.corners) {
                auto found = localVertices.find(corner.vertex);
                if (found == localVertices.end()) {
                    geometry::BMVert* vertex = imported.mesh.addVertex(positions[corner.vertex]);
                    if (vertex == nullptr) return {false, "Unable to allocate OBJ vertex", 0U};
                    found = localVertices.emplace(corner.vertex, vertex).first;
                }
                faceVertices.push_back(found->second);
            }
            geometry::BMFace* builtFace = imported.mesh.addFace(faceVertices);
            if (builtFace == nullptr) return {false, "OBJ face could not be represented by BMesh", 0U};
            geometry::BMLoop* loop = builtFace->loop;
            for (const ObjFaceCorner& corner : face.corners) {
                if (hasAnyUv) {
                    const glm::dvec2 uv = corner.uv.has_value() ? uvs[*corner.uv] : glm::dvec2(0.0, 0.0);
                    loop->uv = {uv};
                }
                loop = loop->next;
            }
        }
        if (!imported.mesh.validateTopology().is_valid)
            return {false, "Imported OBJ mesh failed BMesh topology validation", 0U};
        parsedMeshes.push_back(std::move(imported));
    }
    outMeshes = std::move(parsedMeshes);
    return {true, {}, 0U};
}

}  // namespace aether::io
