#include "aether/io/GlbExporter.hpp"

#include "aether/io/BinaryStream.hpp"
#include "aether/geometry/GpuMeshCache.hpp"
#include "aether/scene/Transform.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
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
constexpr std::uint32_t kGlbMagic = 0x46546C67U;
constexpr std::uint32_t kJsonChunk = 0x4E4F534AU;
constexpr std::uint32_t kBinChunk = 0x004E4942U;
constexpr std::uint32_t kArrayBuffer = 34962U;
constexpr std::uint32_t kElementArrayBuffer = 34963U;
constexpr std::uint32_t kFloat = 5126U;
constexpr std::uint32_t kUnsignedInt = 5125U;

std::string jsonEscape(const std::string& input) {
    static constexpr char hex[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(input.size() + 8U);
    for (unsigned char c : input) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20U) {
                    out += "\\u00";
                    out.push_back(hex[(c >> 4U) & 0x0FU]);
                    out.push_back(hex[c & 0x0FU]);
                } else out.push_back(static_cast<char>(c));
                break;
        }
    }
    return out;
}

void padVector(std::vector<std::uint8_t>& bytes, std::uint8_t pad) {
    while ((bytes.size() & 3U) != 0U) bytes.push_back(pad);
}

struct ViewRecord { std::uint32_t offset = 0U; std::uint32_t length = 0U; std::uint32_t target = 0U; };
struct AccessorRecord {
    std::uint32_t view = 0U;
    std::uint32_t component = 0U;
    std::uint32_t count = 0U;
    std::string type;
    std::array<float, 3U> min{{0.0f, 0.0f, 0.0f}};
    std::array<float, 3U> max{{0.0f, 0.0f, 0.0f}};
    bool hasBounds = false;
};
struct MeshRecord { std::uint32_t position = 0U, normal = 0U, uv = 0U, indices = 0U; };

std::uint32_t appendFloatAccessor(const std::vector<float>& values, std::uint32_t components,
                                  const char* type, std::uint32_t target,
                                  std::vector<std::uint8_t>& bin, std::vector<ViewRecord>& views,
                                  std::vector<AccessorRecord>& accessors,
                                  const std::array<float, 3U>* minimum = nullptr,
                                  const std::array<float, 3U>* maximum = nullptr) {
    padVector(bin, 0U);
    ViewRecord view;
    view.offset = static_cast<std::uint32_t>(bin.size());
    BinaryWriter writer;
    for (float value : values) writer.writeF32(value);
    const auto& data = writer.bytes();
    bin.insert(bin.end(), data.begin(), data.end());
    view.length = static_cast<std::uint32_t>(data.size());
    view.target = target;
    views.push_back(view);
    AccessorRecord accessor;
    accessor.view = static_cast<std::uint32_t>(views.size() - 1U);
    accessor.component = kFloat;
    accessor.count = static_cast<std::uint32_t>(values.size() / components);
    accessor.type = type;
    if (minimum != nullptr && maximum != nullptr) {
        accessor.min = *minimum; accessor.max = *maximum; accessor.hasBounds = true;
    }
    accessors.push_back(accessor);
    return static_cast<std::uint32_t>(accessors.size() - 1U);
}
std::uint32_t appendIndexAccessor(const std::vector<std::uint32_t>& values,
                                  std::vector<std::uint8_t>& bin, std::vector<ViewRecord>& views,
                                  std::vector<AccessorRecord>& accessors) {
    padVector(bin, 0U);
    ViewRecord view;
    view.offset = static_cast<std::uint32_t>(bin.size());
    BinaryWriter writer;
    for (std::uint32_t value : values) writer.writeU32(value);
    const auto& data = writer.bytes();
    bin.insert(bin.end(), data.begin(), data.end());
    view.length = static_cast<std::uint32_t>(data.size());
    view.target = kElementArrayBuffer;
    views.push_back(view);
    AccessorRecord accessor;
    accessor.view = static_cast<std::uint32_t>(views.size() - 1U);
    accessor.component = kUnsignedInt;
    accessor.count = static_cast<std::uint32_t>(values.size());
    accessor.type = "SCALAR";
    accessors.push_back(accessor);
    return static_cast<std::uint32_t>(accessors.size() - 1U);
}

// Strict JSON value/parser used by the binary validator; it rejects trailing tokens and malformed numbers.
struct JsonValue {
    enum class Type { Null, Boolean, Number, String, Array, Object } type = Type::Null;
    bool boolean = false;
    double number = 0.0;
    std::string string;
    std::vector<JsonValue> array;
    std::unordered_map<std::string, JsonValue> object;
};

class JsonParser {
public:
    explicit JsonParser(const std::string& source) : source_(source) {}
    bool parse(JsonValue& output) {
        skipWhitespace();
        if (!parseValue(output, 0U)) return false;
        skipWhitespace();
        return position_ == source_.size();
    }
private:
    const std::string& source_;
    std::size_t position_ = 0U;
    void skipWhitespace() {
        while (position_ < source_.size() && (source_[position_] == ' ' || source_[position_] == '\t' ||
            source_[position_] == '\r' || source_[position_] == '\n')) ++position_;
    }
    bool consume(char c) {
        if (position_ >= source_.size() || source_[position_] != c) return false;
        ++position_; return true;
    }
    bool parseString(std::string& out) {
        if (!consume('"')) return false;
        while (position_ < source_.size()) {
            const unsigned char c = static_cast<unsigned char>(source_[position_++]);
            if (c == '"') return true;
            if (c < 0x20U) return false;
            if (c != '\\') { out.push_back(static_cast<char>(c)); continue; }
            if (position_ >= source_.size()) return false;
            const char esc = source_[position_++];
            switch (esc) {
                case '"': out.push_back('"'); break;
                case '\\': out.push_back('\\'); break;
                case '/': out.push_back('/'); break;
                case 'b': out.push_back('\b'); break;
                case 'f': out.push_back('\f'); break;
                case 'n': out.push_back('\n'); break;
                case 'r': out.push_back('\r'); break;
                case 't': out.push_back('\t'); break;
                case 'u': {
                    if (position_ + 4U > source_.size()) return false;
                    unsigned code = 0U;
                    for (unsigned i = 0U; i < 4U; ++i) {
                        const char h = source_[position_++];
                        code <<= 4U;
                        if (h >= '0' && h <= '9') code |= static_cast<unsigned>(h - '0');
                        else if (h >= 'a' && h <= 'f') code |= static_cast<unsigned>(h - 'a' + 10);
                        else if (h >= 'A' && h <= 'F') code |= static_cast<unsigned>(h - 'A' + 10);
                        else return false;
                    }
                    if (code >= 0xD800U && code <= 0xDFFFU) return false;
                    if (code < 0x80U) out.push_back(static_cast<char>(code));
                    else if (code < 0x800U) {
                        out.push_back(static_cast<char>(0xC0U | (code >> 6U)));
                        out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
                    } else {
                        out.push_back(static_cast<char>(0xE0U | (code >> 12U)));
                        out.push_back(static_cast<char>(0x80U | ((code >> 6U) & 0x3FU)));
                        out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
                    }
                    break;
                }
                default: return false;
            }
        }
        return false;
    }
    bool parseNumber(JsonValue& out) {
        const std::size_t start = position_;
        if (position_ < source_.size() && source_[position_] == '-') ++position_;
        if (position_ >= source_.size()) return false;
        if (source_[position_] == '0') ++position_;
        else {
            if (source_[position_] < '1' || source_[position_] > '9') return false;
            while (position_ < source_.size() && source_[position_] >= '0' && source_[position_] <= '9') ++position_;
        }
        if (position_ < source_.size() && source_[position_] == '.') {
            ++position_;
            const std::size_t digits = position_;
            while (position_ < source_.size() && source_[position_] >= '0' && source_[position_] <= '9') ++position_;
            if (digits == position_) return false;
        }
        if (position_ < source_.size() && (source_[position_] == 'e' || source_[position_] == 'E')) {
            ++position_;
            if (position_ < source_.size() && (source_[position_] == '+' || source_[position_] == '-')) ++position_;
            const std::size_t digits = position_;
            while (position_ < source_.size() && source_[position_] >= '0' && source_[position_] <= '9') ++position_;
            if (digits == position_) return false;
        }
        try {
            std::size_t consumed = 0U;
            out.number = std::stod(source_.substr(start, position_ - start), &consumed);
            if (consumed != position_ - start || !std::isfinite(out.number)) return false;
        } catch (...) { return false; }
        out.type = JsonValue::Type::Number;
        return true;
    }
    bool parseValue(JsonValue& out, unsigned depth) {
        if (depth > 128U) return false;
        skipWhitespace();
        if (position_ >= source_.size()) return false;
        const char c = source_[position_];
        if (c == '"') { out.type = JsonValue::Type::String; return parseString(out.string); }
        if (c == '{') {
            ++position_; out.type = JsonValue::Type::Object; skipWhitespace();
            if (consume('}')) return true;
            while (position_ < source_.size()) {
                skipWhitespace(); std::string key;
                if (!parseString(key)) return false;
                skipWhitespace(); if (!consume(':')) return false;
                JsonValue value;
                if (!parseValue(value, depth + 1U) || out.object.contains(key)) return false;
                out.object.emplace(std::move(key), std::move(value));
                skipWhitespace(); if (consume('}')) return true;
                if (!consume(',')) return false;
            }
            return false;
        }
        if (c == '[') {
            ++position_; out.type = JsonValue::Type::Array; skipWhitespace();
            if (consume(']')) return true;
            while (position_ < source_.size()) {
                JsonValue value;
                if (!parseValue(value, depth + 1U)) return false;
                out.array.push_back(std::move(value));
                skipWhitespace(); if (consume(']')) return true;
                if (!consume(',')) return false;
            }
            return false;
        }
        if (source_.compare(position_, 4U, "true") == 0) { position_ += 4U; out.type = JsonValue::Type::Boolean; out.boolean = true; return true; }
        if (source_.compare(position_, 5U, "false") == 0) { position_ += 5U; out.type = JsonValue::Type::Boolean; out.boolean = false; return true; }
        if (source_.compare(position_, 4U, "null") == 0) { position_ += 4U; out.type = JsonValue::Type::Null; return true; }
        return parseNumber(out);
    }
};

const JsonValue* member(const JsonValue& value, const char* key) {
    if (value.type != JsonValue::Type::Object) return nullptr;
    const auto found = value.object.find(key);
    return found == value.object.end() ? nullptr : &found->second;
}
bool asUnsigned(const JsonValue* value, std::uint32_t& out) {
    if (value == nullptr || value->type != JsonValue::Type::Number || value->number < 0.0 ||
        value->number > static_cast<double>(UINT32_MAX) || std::floor(value->number) != value->number) return false;
    out = static_cast<std::uint32_t>(value->number); return true;
}
std::uint32_t componentsForType(const std::string& type) {
    if (type == "SCALAR") return 1U;
    if (type == "VEC2") return 2U;
    if (type == "VEC3") return 3U;
    if (type == "VEC4") return 4U;
    if (type == "MAT2") return 4U;
    if (type == "MAT3") return 9U;
    if (type == "MAT4") return 16U;
    return 0U;
}

}  // namespace

IoResult exportSceneToGlbBytes(scene::Scene& scene, std::vector<std::uint8_t>& outGlb,
                               const GlbExportOptions& options) {
    std::vector<scene::NodeHandle> handles = scene.nodes();
    std::sort(handles.begin(), handles.end(), [](scene::NodeHandle a, scene::NodeHandle b) { return a.index < b.index; });
    if (options.useEvaluatedMesh) {
        scene.updateWorldTransforms();
        const scene::SceneEvalStats stats = scene.evaluateAllDirtyNodes();
        if (stats.cycleErrors != 0U) return {false, "Scene modifier dependency graph contains a cycle", 0U};
    }

    std::vector<std::uint8_t> bin;
    std::vector<ViewRecord> views;
    std::vector<AccessorRecord> accessors;
    std::vector<MeshRecord> meshes;
    std::vector<std::optional<MeshRecord>> nodeMeshes(handles.size());

    for (std::uint32_t nodeIndex = 0U; nodeIndex < handles.size(); ++nodeIndex) {
        const scene::SceneNodeData* node = scene.getNode(handles[nodeIndex]);
        if (node == nullptr || !node->baseMesh) continue;
        if (options.onlySelected && !scene.isSelected(handles[nodeIndex])) continue;
        if (!options.includeInvisible && !node->visible) continue;
        const geometry::BMesh* mesh = options.useEvaluatedMesh ? scene.evaluatedMesh(handles[nodeIndex]) : node->baseMesh.get();
        if (mesh == nullptr) return {false, "Unable to obtain mesh for glTF export", 0U};
        geometry::GpuMeshCache cache;
        cache.setActiveUvLayer(node->activeUvLayer);
        (void)cache.sync(*mesh);
        const geometry::GPUIndexedMesh& staged = cache.meshData();
        if (staged.vertices.empty() || staged.indices.empty()) continue;
        if (staged.indices.size() > UINT32_MAX || staged.vertices.size() > UINT32_MAX)
            return {false, "Mesh exceeds glTF 32-bit accessor limits", 0U};

        std::vector<float> positions;
        std::vector<float> normals;
        std::vector<float> uvs;
        positions.reserve(staged.vertices.size() * 3U);
        normals.reserve(staged.vertices.size() * 3U);
        uvs.reserve(staged.vertices.size() * 2U);
        std::array<float, 3U> minimum{{std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()}};
        std::array<float, 3U> maximum{{-std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()}};
        for (const geometry::GPUVertex& vertex : staged.vertices) {
            const float p[3]{vertex.position.x, vertex.position.y, vertex.position.z};
            const float n[3]{vertex.normal.x, vertex.normal.y, vertex.normal.z};
            const float uv[2]{vertex.uv.x, vertex.uv.y};
            for (unsigned c = 0U; c < 3U; ++c) {
                if (!std::isfinite(p[c]) || !std::isfinite(n[c])) return {false, "Mesh has non-finite POSITION/NORMAL data", 0U};
                positions.push_back(p[c]); normals.push_back(n[c]);
                minimum[c] = std::min(minimum[c], p[c]); maximum[c] = std::max(maximum[c], p[c]);
            }
            if (!std::isfinite(uv[0]) || !std::isfinite(uv[1])) return {false, "Mesh has non-finite TEXCOORD_0 data", 0U};
            uvs.push_back(uv[0]); uvs.push_back(uv[1]);
        }
        for (std::uint32_t index : staged.indices)
            if (index >= staged.vertices.size()) return {false, "Mesh index is out of range", 0U};

        MeshRecord record;
        record.position = appendFloatAccessor(positions, 3U, "VEC3", kArrayBuffer, bin, views, accessors, &minimum, &maximum);
        record.normal = appendFloatAccessor(normals, 3U, "VEC3", kArrayBuffer, bin, views, accessors);
        record.uv = appendFloatAccessor(uvs, 2U, "VEC2", kArrayBuffer, bin, views, accessors);
        record.indices = appendIndexAccessor(staged.indices, bin, views, accessors);
        nodeMeshes[nodeIndex] = record;
        meshes.push_back(record);
    }

    // Mesh index is the order in which node geometry records were emitted.
    std::vector<std::optional<std::uint32_t>> meshIndexByNode(handles.size());
    for (std::uint32_t i = 0U, meshIndex = 0U; i < nodeMeshes.size(); ++i)
        if (nodeMeshes[i].has_value()) meshIndexByNode[i] = meshIndex++;

    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(std::numeric_limits<float>::max_digits10);
    json << "{\"asset\":{\"version\":\"2.0\",\"generator\":\"" << jsonEscape(options.generatorName)
         << "\"},\"scene\":0,\"scenes\":[{\"nodes\":[";
    bool firstRoot = true;
    for (std::uint32_t i = 0U; i < handles.size(); ++i) {
        const scene::SceneNodeData* node = scene.getNode(handles[i]);
        if (node != nullptr && !node->parent.valid()) {
            if (!firstRoot) json << ',';
            json << i; firstRoot = false;
        }
    }
    json << "]}],\"nodes\":[";
    for (std::uint32_t i = 0U; i < handles.size(); ++i) {
        if (i != 0U) json << ',';
        const scene::SceneNodeData* node = scene.getNode(handles[i]);
        if (node == nullptr) { json << "{}"; continue; }
        const scene::Transform& t = node->localTransform;
        json << "{\"name\":\"" << jsonEscape(node->name) << "\",\"translation\":["
             << t.position.x << ',' << t.position.y << ',' << t.position.z << "],\"rotation\":["
             << t.rotation.x << ',' << t.rotation.y << ',' << t.rotation.z << ',' << t.rotation.w
             << "],\"scale\":[" << t.scale.x << ',' << t.scale.y << ',' << t.scale.z << ']';
        bool hasChildren = false;
        for (std::uint32_t child = 0U; child < handles.size(); ++child) {
            const scene::SceneNodeData* childNode = scene.getNode(handles[child]);
            if (childNode != nullptr && childNode->parent == handles[i]) { hasChildren = true; break; }
        }
        if (hasChildren) {
            json << ",\"children\":[";
            bool firstChild = true;
            for (std::uint32_t child = 0U; child < handles.size(); ++child) {
                const scene::SceneNodeData* childNode = scene.getNode(handles[child]);
                if (childNode != nullptr && childNode->parent == handles[i]) {
                    if (!firstChild) json << ',';
                    json << child; firstChild = false;
                }
            }
            json << ']';
        }
        if (meshIndexByNode[i].has_value()) json << ",\"mesh\":" << *meshIndexByNode[i];
        json << '}';
    }
    json << "],\"meshes\":[";
    for (std::uint32_t i = 0U; i < meshes.size(); ++i) {
        if (i != 0U) json << ',';
        const MeshRecord& mesh = meshes[i];
        json << "{\"name\":\"Mesh_" << i << "\",\"primitives\":[{\"attributes\":{\"POSITION\":"
             << mesh.position << ",\"NORMAL\":" << mesh.normal << ",\"TEXCOORD_0\":" << mesh.uv
             << "},\"indices\":" << mesh.indices << ",\"material\":0,\"mode\":4}]}";
    }
    json << "],\"materials\":[{\"name\":\"Aether Default PBR\",\"pbrMetallicRoughness\":{"
         << "\"baseColorFactor\":[0.78,0.80,0.84,1.0],\"metallicFactor\":0.05,\"roughnessFactor\":0.65}}]";
    if (!bin.empty()) {
        json << ",\"buffers\":[{\"byteLength\":" << bin.size() << "}],\"bufferViews\":[";
        for (std::uint32_t i = 0U; i < views.size(); ++i) {
            if (i != 0U) json << ',';
            json << "{\"buffer\":0,\"byteOffset\":" << views[i].offset << ",\"byteLength\":"
                 << views[i].length << ",\"target\":" << views[i].target << '}';
        }
        json << "],\"accessors\":[";
        for (std::uint32_t i = 0U; i < accessors.size(); ++i) {
            if (i != 0U) json << ',';
            const AccessorRecord& accessor = accessors[i];
            json << "{\"bufferView\":" << accessor.view << ",\"componentType\":" << accessor.component
                 << ",\"count\":" << accessor.count << ",\"type\":\"" << accessor.type << '\"';
            if (accessor.hasBounds) {
                json << ",\"min\":[" << accessor.min[0] << ',' << accessor.min[1] << ',' << accessor.min[2]
                     << "],\"max\":[" << accessor.max[0] << ',' << accessor.max[1] << ',' << accessor.max[2] << ']';
            }
            json << '}';
        }
        json << ']';
    }
    json << '}';
    std::string jsonText = json.str();
    std::vector<std::uint8_t> jsonBytes(jsonText.begin(), jsonText.end());
    padVector(jsonBytes, 0x20U);
    padVector(bin, 0U);

    const std::uint64_t totalLength64 = 12ULL + 8ULL + jsonBytes.size() + (bin.empty() ? 0ULL : 8ULL + bin.size());
    if (totalLength64 > UINT32_MAX || (totalLength64 & 3ULL) != 0ULL)
        return {false, "GLB exceeds the 32-bit length limit", 0U};
    BinaryWriter glb;
    glb.writeU32(kGlbMagic); glb.writeU32(2U); glb.writeU32(static_cast<std::uint32_t>(totalLength64));
    glb.writeU32(static_cast<std::uint32_t>(jsonBytes.size())); glb.writeU32(kJsonChunk);
    glb.writeBytes(jsonBytes);
    if (!bin.empty()) {
        glb.writeU32(static_cast<std::uint32_t>(bin.size())); glb.writeU32(kBinChunk);
        glb.writeBytes(bin);
    }
    if (!glb.ok() || glb.bytes().size() != totalLength64) return {false, "Failed to assemble GLB chunks", 0U};
    outGlb = glb.takeBytes();
    return {true, {}, 0U};
}

GlbValidationReport validateGlbBinary(const std::vector<std::uint8_t>& glbBytes) {
    GlbValidationReport report;
    auto fail = [&](const std::string& message) { report.errors.push_back(message); };
    if (glbBytes.size() < 12U) { fail("GLB header is shorter than 12 bytes"); return report; }
    const auto read32 = [&](std::size_t offset, std::uint32_t& value) -> bool {
        if (offset > glbBytes.size() || glbBytes.size() - offset < 4U) return false;
        value = static_cast<std::uint32_t>(glbBytes[offset]) |
            (static_cast<std::uint32_t>(glbBytes[offset + 1U]) << 8U) |
            (static_cast<std::uint32_t>(glbBytes[offset + 2U]) << 16U) |
            (static_cast<std::uint32_t>(glbBytes[offset + 3U]) << 24U);
        return true;
    };
    std::uint32_t magic = 0U, version = 0U, totalLength = 0U;
    if (!read32(0U, magic) || !read32(4U, version) || !read32(8U, totalLength)) {
        fail("GLB header fields are truncated"); return report;
    }
    report.version = version;
    report.totalLength = totalLength;
    if (magic != kGlbMagic) fail("Invalid GLB magic; expected glTF");
    if (version != 2U) fail("Unsupported GLB version; expected 2");
    if (totalLength != glbBytes.size()) fail("GLB totalLength does not match actual bytes");
    if ((totalLength & 3U) != 0U) fail("GLB totalLength is not 4-byte aligned");
    if (!report.errors.empty()) return report;

    std::size_t offset = 12U;
    std::uint32_t jsonLength = 0U, jsonType = 0U;
    if (!read32(offset, jsonLength) || !read32(offset + 4U, jsonType)) {
        fail("GLB JSON chunk header is truncated"); return report;
    }
    offset += 8U;
    report.jsonChunkLength = jsonLength;
    if (jsonType != kJsonChunk) fail("First GLB chunk is not JSON");
    if ((jsonLength & 3U) != 0U) fail("JSON chunk length is not 4-byte aligned");
    if (jsonLength > glbBytes.size() - offset) fail("JSON chunk exceeds GLB file bounds");
    if (!report.errors.empty()) return report;
    const std::string jsonText(reinterpret_cast<const char*>(glbBytes.data() + offset), jsonLength);
    offset += jsonLength;
    JsonValue root;
    JsonParser parser(jsonText);
    if (!parser.parse(root) || root.type != JsonValue::Type::Object) {
        fail("GLB JSON chunk is not valid strict JSON"); return report;
    }
    const JsonValue* asset = member(root, "asset");
    const JsonValue* assetVersion = asset == nullptr ? nullptr : member(*asset, "version");
    if (assetVersion == nullptr || assetVersion->type != JsonValue::Type::String || assetVersion->string != "2.0")
        fail("glTF asset.version must be 2.0");
    const JsonValue* nodes = member(root, "nodes");
    const JsonValue* meshes = member(root, "meshes");
    const JsonValue* accessorsValue = member(root, "accessors");
    const JsonValue* viewsValue = member(root, "bufferViews");
    const JsonValue* scenesValue = member(root, "scenes");
    const JsonValue* buffersValue = member(root, "buffers");
    if (nodes == nullptr || nodes->type != JsonValue::Type::Array) fail("glTF nodes array is missing or invalid");
    if (meshes == nullptr || meshes->type != JsonValue::Type::Array) fail("glTF meshes array is missing or invalid");
    if (scenesValue == nullptr || scenesValue->type != JsonValue::Type::Array) fail("glTF scenes array is missing or invalid");
    if (nodes != nullptr && nodes->type == JsonValue::Type::Array) report.nodeCount = static_cast<std::uint32_t>(nodes->array.size());
    if (meshes != nullptr && meshes->type == JsonValue::Type::Array) report.meshCount = static_cast<std::uint32_t>(meshes->array.size());
    if (accessorsValue != nullptr && accessorsValue->type == JsonValue::Type::Array) report.accessorCount = static_cast<std::uint32_t>(accessorsValue->array.size());

    std::uint32_t binLength = 0U;
    std::size_t binOffset = offset;
    if (offset < glbBytes.size()) {
        std::uint32_t chunkLength = 0U, chunkType = 0U;
        if (!read32(offset, chunkLength) || !read32(offset + 4U, chunkType)) {
            fail("GLB BIN chunk header is truncated"); return report;
        }
        offset += 8U;
        if (chunkType != kBinChunk) fail("Second GLB chunk is not BIN");
        if ((chunkLength & 3U) != 0U) fail("BIN chunk length is not 4-byte aligned");
        if (chunkLength > glbBytes.size() - offset) fail("BIN chunk exceeds GLB file bounds");
        binLength = chunkLength;
        binOffset = offset;
        offset += chunkLength;
    }
    report.binChunkLength = binLength;
    if (offset != glbBytes.size()) fail("GLB contains unsupported trailing or extra chunks");

    std::uint32_t declaredBufferLength = 0U;
    if (buffersValue != nullptr) {
        if (buffersValue->type != JsonValue::Type::Array || buffersValue->array.size() > 1U) fail("GLB buffers must be an array with at most one buffer");
        else if (!buffersValue->array.empty()) {
            if (!asUnsigned(member(buffersValue->array[0], "byteLength"), declaredBufferLength)) fail("GLB buffer byteLength is missing or invalid");
        }
    }
    if (declaredBufferLength > binLength) fail("Declared glTF buffer exceeds actual BIN chunk length");
    if (declaredBufferLength > 0U && binLength == 0U) fail("glTF buffer is present but BIN chunk is missing");

    std::vector<std::pair<std::uint32_t, std::uint32_t>> viewRanges;
    if (viewsValue != nullptr) {
        if (viewsValue->type != JsonValue::Type::Array) fail("glTF bufferViews is not an array");
        else {
            viewRanges.reserve(viewsValue->array.size());
            for (const JsonValue& view : viewsValue->array) {
                std::uint32_t buffer = 0U, byteOffset = 0U, byteLength = 0U;
                const bool hasOffset = member(view, "byteOffset") != nullptr;
                if (!asUnsigned(member(view, "buffer"), buffer) || buffer != 0U ||
                    (hasOffset && !asUnsigned(member(view, "byteOffset"), byteOffset)) ||
                    !asUnsigned(member(view, "byteLength"), byteLength)) {
                    fail("A glTF bufferView has invalid buffer/offset/length fields"); continue;
                }
                if ((byteOffset & 3U) != 0U || (byteLength & 3U) != 0U) fail("bufferView offset/length is not 4-byte aligned");
                if (byteOffset > binLength || byteLength > binLength - byteOffset) fail("bufferView exceeds actual BIN chunk bounds");
                viewRanges.emplace_back(byteOffset, byteLength);
            }
        }
    } else if (declaredBufferLength > 0U) fail("GLB bufferViews are missing");

    std::vector<std::uint32_t> accessorView;
    std::vector<std::uint32_t> accessorCounts;
    std::vector<std::uint32_t> accessorComponents;
    std::vector<std::string> accessorTypes;
    if (accessorsValue != nullptr) {
        if (accessorsValue->type != JsonValue::Type::Array) fail("glTF accessors is not an array");
        else {
            for (const JsonValue& accessor : accessorsValue->array) {
                std::uint32_t viewIndex = 0U, count = 0U, componentType = 0U, byteOffset = 0U;
                const JsonValue* typeValue = member(accessor, "type");
                if (!asUnsigned(member(accessor, "bufferView"), viewIndex) ||
                    !asUnsigned(member(accessor, "count"), count) || count == 0U ||
                    !asUnsigned(member(accessor, "componentType"), componentType) ||
                    typeValue == nullptr || typeValue->type != JsonValue::Type::String ||
                    viewIndex >= viewRanges.size()) {
                    fail("A glTF accessor has invalid fields or references a missing bufferView");
                    accessorView.push_back(UINT32_MAX); accessorCounts.push_back(0U); accessorComponents.push_back(0U); accessorTypes.emplace_back();
                    continue;
                }
                if (member(accessor, "byteOffset") != nullptr && !asUnsigned(member(accessor, "byteOffset"), byteOffset)) {
                    fail("Accessor byteOffset is invalid");
                }
                const std::uint32_t components = componentsForType(typeValue->string);
                const std::uint32_t componentSize = componentType == kFloat || componentType == kUnsignedInt ? 4U :
                    (componentType == 5123U ? 2U : (componentType == 5121U ? 1U : 0U));
                if (components == 0U || componentSize == 0U) fail("Accessor has unsupported componentType or type");
                else {
                    const std::uint64_t elementSize = static_cast<std::uint64_t>(components) * componentSize;
                    const std::uint64_t used = static_cast<std::uint64_t>(byteOffset) + static_cast<std::uint64_t>(count) * elementSize;
                    if (used > viewRanges[viewIndex].second) fail("Accessor byte range exceeds its bufferView");
                }
                accessorView.push_back(viewIndex); accessorCounts.push_back(count);
                accessorComponents.push_back(componentType); accessorTypes.push_back(typeValue->string);
            }
        }
    }

    // Every primitive POSITION accessor must be float VEC3 with in-range finite values.
    if (meshes != nullptr && meshes->type == JsonValue::Type::Array) {
        for (const JsonValue& mesh : meshes->array) {
            const JsonValue* primitives = member(mesh, "primitives");
            if (primitives == nullptr || primitives->type != JsonValue::Type::Array) { fail("Mesh primitives array is missing"); continue; }
            for (const JsonValue& primitive : primitives->array) {
                const JsonValue* attributes = member(primitive, "attributes");
                std::uint32_t positionAccessor = 0U;
                if (attributes == nullptr || !asUnsigned(member(*attributes, "POSITION"), positionAccessor) ||
                    positionAccessor >= accessorView.size()) { fail("Primitive POSITION accessor is invalid"); continue; }
                if (accessorComponents[positionAccessor] != kFloat || accessorTypes[positionAccessor] != "VEC3") {
                    fail("POSITION accessor must be FLOAT VEC3"); continue;
                }
                const std::uint32_t viewIndex = accessorView[positionAccessor];
                if (viewIndex == UINT32_MAX || viewIndex >= viewRanges.size()) continue;
                const std::uint32_t accessorByteOffset = member(accessorsValue->array[positionAccessor], "byteOffset") == nullptr ? 0U :
                    [&]() { std::uint32_t result = 0U; (void)asUnsigned(member(accessorsValue->array[positionAccessor], "byteOffset"), result); return result; }();
                const std::size_t dataStart = binOffset + viewRanges[viewIndex].first + accessorByteOffset;
                const std::uint64_t floatCount = static_cast<std::uint64_t>(accessorCounts[positionAccessor]) * 3ULL;
                if (dataStart > glbBytes.size() || floatCount * 4ULL > glbBytes.size() - dataStart) {
                    fail("POSITION data exceeds BIN chunk bounds"); continue;
                }
                for (std::uint64_t item = 0U; item < floatCount; ++item) {
                    std::uint32_t bits = 0U;
                    if (!read32(dataStart + static_cast<std::size_t>(item * 4ULL), bits)) { fail("POSITION float is truncated"); break; }
                    float value = 0.0f;
                    std::memcpy(&value, &bits, sizeof(value));
                    if (!std::isfinite(value)) { fail("POSITION accessor contains a non-finite value"); break; }
                }
                const JsonValue* minValue = member(accessorsValue->array[positionAccessor], "min");
                const JsonValue* maxValue = member(accessorsValue->array[positionAccessor], "max");
                if (minValue == nullptr || maxValue == nullptr || minValue->type != JsonValue::Type::Array ||
                    maxValue->type != JsonValue::Type::Array || minValue->array.size() != 3U || maxValue->array.size() != 3U)
                    fail("POSITION accessor must declare three-component min and max bounds");
            }
        }
    }
    report.ok = report.errors.empty();
    return report;
}

}  // namespace aether::io
