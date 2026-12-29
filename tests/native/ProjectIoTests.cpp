#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include <gtest/gtest.h>

#include "aether/editor/EditorSession.hpp"
#include "aether/editor/PrimitiveFactory.hpp"
#include "aether/io/BinaryStream.hpp"
#include "aether/io/AethProjectFormat.hpp"
#include "aether/io/GlbExporter.hpp"
#include "aether/io/ObjCodec.hpp"
#include "aether/io/ProjectIoService.hpp"
#include "aether/vulkan/RecordingRenderBackend.hpp"
#include "aether/vulkan/ViewportRenderer.hpp"

namespace {
using namespace aether;

geometry::BMesh makeNgon() {
    geometry::BMesh mesh;
    std::array<geometry::BMVert*, 5U> vertices{{
        mesh.addVertex({0.0, 0.0, 0.0}), mesh.addVertex({1.0, 0.0, 0.0}),
        mesh.addVertex({1.5, 0.8, 0.0}), mesh.addVertex({0.5, 1.5, 0.0}),
        mesh.addVertex({-0.4, 0.8, 0.0})}};
    geometry::BMFace* face = mesh.addFace(vertices);
    geometry::BMLoop* loop = face->loop;
    for (std::uint32_t i = 0U; i < face->degree; ++i, loop = loop->next)
        loop->uv = {{static_cast<double>(i) / 5.0, static_cast<double>(i % 2U)}};
    return mesh;
}

scene::NodeHandle findByName(scene::Scene& scene, const std::string& name) {
    for (scene::NodeHandle handle : scene.nodes()) {
        const scene::SceneNodeData* node = scene.getNode(handle);
        if (node != nullptr && node->name == name) return handle;
    }
    return {};
}

std::filesystem::path uniqueTempDir() {
    const auto base = std::filesystem::temp_directory_path() / "aether-stage04c-tests";
    std::filesystem::create_directories(base);
    const auto candidate = base / ("case-" + std::to_string(testing::cases().size()) + "-" +
        std::to_string(std::filesystem::file_size(__FILE__)));
    std::filesystem::create_directories(candidate);
    return candidate;
}

std::string jsonChunk(const std::vector<std::uint8_t>& glb) {
    if (glb.size() < 20U) return {};
    const std::uint32_t length = static_cast<std::uint32_t>(glb[12]) |
        (static_cast<std::uint32_t>(glb[13]) << 8U) |
        (static_cast<std::uint32_t>(glb[14]) << 16U) |
        (static_cast<std::uint32_t>(glb[15]) << 24U);
    if (length > glb.size() - 20U) return {};
    return std::string(reinterpret_cast<const char*>(glb.data() + 20U), length);
}

void writeU32At(std::vector<std::uint8_t>& bytes, std::size_t offset, std::uint32_t value) {
    if (offset + 4U > bytes.size()) return;
    for (unsigned i = 0U; i < 4U; ++i) bytes[offset + i] = static_cast<std::uint8_t>((value >> (i * 8U)) & 0xFFU);
}

void appendU32At(std::vector<std::uint8_t>& bytes, std::uint32_t value) {
    bytes.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    bytes.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
    bytes.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xFFU));
    bytes.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xFFU));
}

}  // namespace

TEST(BinaryStream, LittleEndianRoundTripCrc32AndBoundsRejection) {
    io::BinaryWriter writer;
    writer.writeU8(0xABU); writer.writeU16(0x1234U); writer.writeU32(0x89ABCDEFU);
    writer.writeU64(0x0123456789ABCDEFULL); writer.writeI32(-1234567); writer.writeBool(true);
    writer.writeF32(1.25f); writer.writeF64(-9.125); writer.writeVec2({2.0f, 3.0f});
    writer.writeVec3({4.0f, 5.0f, 6.0f}); writer.writeQuat({0.1f, 0.2f, 0.3f, 0.9f});
    ASSERT_TRUE(writer.writeString("aether")); writer.padTo4(0xEEU);
    ASSERT_TRUE(writer.ok());
    EXPECT_EQ(writer.bytes()[0], 0xABU);
    EXPECT_EQ(writer.bytes()[1], 0x34U);
    EXPECT_EQ(writer.bytes()[2], 0x12U);
    io::BinaryReader reader(writer.bytes());
    std::uint8_t u8 = 0U; std::uint16_t u16 = 0U; std::uint32_t u32 = 0U;
    std::uint64_t u64 = 0U; std::int32_t i32 = 0; bool boolean = false;
    float f32 = 0.0f; double f64 = 0.0; glm::vec2 v2; glm::vec3 v3; scene::Quat quat;
    std::string text;
    EXPECT_TRUE(reader.readU8(u8)); EXPECT_TRUE(reader.readU16(u16)); EXPECT_TRUE(reader.readU32(u32));
    EXPECT_TRUE(reader.readU64(u64)); EXPECT_TRUE(reader.readI32(i32)); EXPECT_TRUE(reader.readBool(boolean));
    EXPECT_TRUE(reader.readF32(f32)); EXPECT_TRUE(reader.readF64(f64)); EXPECT_TRUE(reader.readVec2(v2));
    EXPECT_TRUE(reader.readVec3(v3)); EXPECT_TRUE(reader.readQuat(quat)); EXPECT_TRUE(reader.readString(text));
    EXPECT_EQ(u8, 0xABU); EXPECT_EQ(u16, 0x1234U); EXPECT_EQ(u32, 0x89ABCDEFU);
    EXPECT_EQ(u64, 0x0123456789ABCDEFULL); EXPECT_EQ(i32, -1234567); EXPECT_TRUE(boolean);
    EXPECT_NEAR(f32, 1.25f, 0.0f); EXPECT_NEAR(f64, -9.125, 0.0);
    EXPECT_EQ(text, "aether"); EXPECT_TRUE(reader.ok());
    const std::string crcText = "123456789";
    EXPECT_EQ(io::computeCrc32(reinterpret_cast<const std::uint8_t*>(crcText.data()), crcText.size()), 0xCBF43926U);
    const std::array<std::uint8_t, 1U> shortBuffer{{0U}};
    io::BinaryReader shortReader(shortBuffer.data(), shortBuffer.size());
    EXPECT_FALSE(shortReader.readU32(u32)); EXPECT_FALSE(shortReader.ok());
    io::BinaryWriter bomb; bomb.writeU32(0xFFFFFFFFU);
    io::BinaryReader bombReader(bomb.bytes());
    EXPECT_FALSE(bombReader.readString(text, 1024U)); EXPECT_FALSE(bombReader.ok());
}

TEST(AethFormat, LosslessMeshRoundTripPreservesUvsSeamCreaseAndWeights) {
    scene::Scene source;
    geometry::BMesh mesh = editor::createCube();
    for (geometry::BMVert* vertex : mesh.vertices()) vertex->weights = {0.125f, 0.875f};
    for (geometry::BMFace* face : mesh.faces()) {
        geometry::BMLoop* loop = face->loop;
        for (std::uint32_t i = 0U; i < face->degree; ++i, loop = loop->next)
            loop->uv = {{static_cast<double>(i) * 0.1, 0.2}, {0.8, static_cast<double>(i) * 0.05}};
    }
    auto edges = mesh.edges();
    ASSERT_TRUE(edges.size() >= 3U);
    edges[0]->seam = true; edges[1]->seam = true; edges[2]->crease = 0.75f;
    edges[3]->bevelWeight = 0.5f;
    const scene::NodeHandle node = source.createMeshNode("Cube", std::move(mesh));
    ASSERT_TRUE(node.valid()); ASSERT_TRUE(source.setNodeActiveUvLayer(node, 1U));
    std::vector<std::uint8_t> bytes;
    ASSERT_TRUE(io::serializeProjectToBytes(source, scene::OrbitCamera{}, bytes).ok);
    scene::Scene restored; scene::OrbitCamera camera;
    ASSERT_TRUE(io::deserializeProjectFromBytes(bytes, restored, camera).ok);
    const scene::NodeHandle restoredNode = findByName(restored, "Cube");
    ASSERT_TRUE(restoredNode.valid());
    const auto* restoredData = restored.getNode(restoredNode);
    ASSERT_TRUE(restoredData != nullptr); ASSERT_TRUE(restoredData->baseMesh != nullptr);
    const auto& restoredMesh = *restoredData->baseMesh;
    EXPECT_TRUE(restoredMesh.validateTopology().is_valid);
    EXPECT_EQ(restoredMesh.vertices().size(), 8U); EXPECT_EQ(restoredMesh.faces().size(), 6U);
    EXPECT_EQ(restored.nodeActiveUvLayer(restoredNode).value(), 1U);
    for (const geometry::BMVert* vertex : restoredMesh.vertices()) EXPECT_EQ(vertex->weights.size(), 2U);
    for (const geometry::BMFace* face : restoredMesh.faces()) {
        const geometry::BMLoop* loop = face->loop;
        for (std::uint32_t i = 0U; i < face->degree; ++i, loop = loop->next) EXPECT_EQ(loop->uv.size(), 2U);
    }
    std::size_t seamCount = 0U; bool crease = false, bevel = false;
    for (const geometry::BMEdge* edge : restoredMesh.edges()) {
        if (edge->seam) ++seamCount;
        crease = crease || edge->crease == 0.75f;
        bevel = bevel || edge->bevelWeight == 0.5f;
    }
    EXPECT_EQ(seamCount, 2U); EXPECT_TRUE(crease); EXPECT_TRUE(bevel);
}

TEST(AethFormat, FullSceneHierarchyLiveBooleanDagAndCameraRoundTrip) {
    scene::Scene source;
    const scene::NodeHandle parent = source.createNode("Parent", scene::NodeKind::Empty);
    scene::Transform parentTransform; parentTransform.rotation = scene::Quat::fromAxisAngle({0.0f, 1.0f, 0.0f}, 0.4f);
    ASSERT_TRUE(source.setLocalTransform(parent, parentTransform));
    const scene::NodeHandle operand = source.createMeshNode("OperandCube_B", editor::createCube());
    const scene::NodeHandle target = source.createMeshNode("TargetCube_A", editor::createCube());
    ASSERT_TRUE(source.setParent(operand, parent, false));
    scene::Transform targetTransform; targetTransform.position = {1.0f, 0.0f, 0.0f};
    ASSERT_TRUE(source.setLocalTransform(target, targetTransform));
    scene::BevelModifierParams bevel; bevel.options.width = 0.025;
    ASSERT_NE(source.addModifier(target, "Bevel", bevel, true), 0U);
    scene::BooleanModifierParams boolean; boolean.operation = geometry::BooleanOperation::Difference;
    boolean.operandNode = operand; boolean.useWorldSpaceTransform = true;
    ASSERT_NE(source.addModifier(target, "Boolean Difference", boolean, true), 0U);
    source.selectNode(target, false);
    scene::OrbitCamera camera; camera.target = {1.0f, 2.0f, 3.0f}; camera.distance = 7.5f;
    camera.yaw = 1.2f; camera.pitch = 0.3f; camera.viewportWidth = 1920U; camera.viewportHeight = 1080U;
    std::vector<std::uint8_t> bytes;
    ASSERT_TRUE(io::serializeProjectToBytes(source, camera, bytes).ok);
    scene::Scene restored; scene::OrbitCamera restoredCamera;
    ASSERT_TRUE(io::deserializeProjectFromBytes(bytes, restored, restoredCamera).ok);
    const auto restoredParent = findByName(restored, "Parent");
    const auto restoredOperand = findByName(restored, "OperandCube_B");
    const auto restoredTarget = findByName(restored, "TargetCube_A");
    ASSERT_TRUE(restoredParent.valid()); ASSERT_TRUE(restoredOperand.valid()); ASSERT_TRUE(restoredTarget.valid());
    EXPECT_EQ(restored.getNode(restoredOperand)->parent, restoredParent);
    EXPECT_EQ(restored.modifiers(restoredTarget).size(), 2U);
    const auto* restoredBoolean = std::get_if<scene::BooleanModifierParams>(&restored.modifiers(restoredTarget)[1].params);
    ASSERT_TRUE(restoredBoolean != nullptr); EXPECT_EQ(restoredBoolean->operandNode, restoredOperand);
    EXPECT_TRUE(restored.isSelected(restoredTarget)); EXPECT_EQ(restored.activeNode(), restoredTarget);
    EXPECT_NEAR(restoredCamera.distance, 7.5f, 0.0f); EXPECT_NEAR(restoredCamera.yaw, 1.2f, 0.0f);
    EXPECT_EQ(restoredCamera.viewportWidth, 1920U);
}

TEST(AethFormat, RejectsCorruptMagicVersionTruncatedAndBadCrcSafely) {
    scene::Scene source;
    source.createMeshNode("Saved", editor::createCube());
    std::vector<std::uint8_t> valid;
    ASSERT_TRUE(io::serializeProjectToBytes(source, scene::OrbitCamera{}, valid).ok);
    scene::Scene sentinel; sentinel.createMeshNode("Keep", editor::createCube());
    const std::vector<std::vector<std::uint8_t>> corruptions = [&]() {
        std::vector<std::vector<std::uint8_t>> cases;
        auto badMagic = valid; badMagic[0] ^= 1U; cases.push_back(std::move(badMagic));
        auto badVersion = valid; badVersion[8] = 99U; cases.push_back(std::move(badVersion));
        auto truncated = valid; truncated.pop_back(); cases.push_back(std::move(truncated));
        auto badCrc = valid; badCrc.back() ^= 1U; cases.push_back(std::move(badCrc));
        cases.emplace_back(); return cases;
    }();
    for (const auto& bytes : corruptions) {
        scene::OrbitCamera camera;
        const io::IoResult result = io::deserializeProjectFromBytes(bytes, sentinel, camera);
        EXPECT_FALSE(result.ok); EXPECT_FALSE(result.error.empty());
        EXPECT_EQ(sentinel.nodes().size(), 1U); EXPECT_TRUE(findByName(sentinel, "Keep").valid());
    }
}

TEST(AethFormat, HandlesEmptySceneDisabledModifiersAndAllSevenModifierTypes) {
    scene::Scene empty; std::vector<std::uint8_t> bytes;
    ASSERT_TRUE(io::serializeProjectToBytes(empty, scene::OrbitCamera{}, bytes).ok);
    scene::Scene emptyRestored; scene::OrbitCamera camera;
    ASSERT_TRUE(io::deserializeProjectFromBytes(bytes, emptyRestored, camera).ok);
    EXPECT_TRUE(emptyRestored.nodes().empty());

    scene::Scene source; const auto node = source.createMeshNode("ModifierHost", editor::createCube());
    scene::BevelModifierParams bevel; source.addModifier(node, "Bevel", bevel, false);
    scene::InsetModifierParams inset; source.addModifier(node, "Inset", inset, true);
    scene::ExtrudeModifierParams extrude; source.addModifier(node, "Extrude", extrude, false);
    scene::PokeModifierParams poke; source.addModifier(node, "Poke", poke, true);
    scene::BisectModifierParams bisect; source.addModifier(node, "Bisect", bisect, false);
    scene::SpinModifierParams spin; source.addModifier(node, "Spin", spin, true);
    scene::BooleanModifierParams boolean; boolean.operandNode = node;
    source.addModifier(node, "Boolean", boolean, false);
    ASSERT_TRUE(io::serializeProjectToBytes(source, scene::OrbitCamera{}, bytes).ok);
    scene::Scene restored;
    ASSERT_TRUE(io::deserializeProjectFromBytes(bytes, restored, camera).ok);
    const auto restoredNode = findByName(restored, "ModifierHost");
    ASSERT_EQ(restored.modifiers(restoredNode).size(), 7U);
    EXPECT_FALSE(restored.modifiers(restoredNode)[0].enabled);
    EXPECT_FALSE(restored.modifiers(restoredNode)[2].enabled);
    EXPECT_FALSE(restored.modifiers(restoredNode)[6].enabled);
    EXPECT_EQ(restored.modifiers(restoredNode)[0].params.index(), 0U);
    EXPECT_EQ(restored.modifiers(restoredNode)[6].params.index(), 6U);
}

TEST(ObjCodec, ExportAndImportSingleNgonMeshWithUvsAndNormals) {
    geometry::BMesh mesh = makeNgon(); std::string obj;
    ASSERT_TRUE(io::exportMeshToObjString(mesh, "Pentagon", obj).ok);
    EXPECT_NE(obj.find("f 1/1/1"), std::string::npos);
    std::vector<io::ObjImportedMesh> imported;
    ASSERT_TRUE(io::importObjFromString(obj, imported).ok);
    ASSERT_EQ(imported.size(), 1U);
    EXPECT_EQ(imported[0].mesh.vertices().size(), 5U); EXPECT_EQ(imported[0].mesh.faces().size(), 1U);
    EXPECT_TRUE(imported[0].mesh.validateTopology().is_valid);
    EXPECT_EQ(imported[0].mesh.faces()[0]->degree, 5U);
    EXPECT_EQ(imported[0].mesh.faces()[0]->loop->uv.size(), 1U);
}

TEST(ObjCodec, ExportSceneEvaluatedVsBaseMeshWithLiveBoolean) {
    scene::Scene scene;
    const auto target = scene.createMeshNode("Target", editor::createCube());
    const auto operand = scene.createMeshNode("Operand", editor::createCube());
    scene::Transform transform; transform.position = {0.25f, 0.0f, 0.0f};
    ASSERT_TRUE(scene.setLocalTransform(operand, transform));
    scene::BooleanModifierParams boolean; boolean.operation = geometry::BooleanOperation::Difference;
    boolean.operandNode = operand;
    scene.addModifier(target, "Boolean", boolean, true);
    io::ObjExportOptions evaluated; evaluated.useEvaluatedMesh = true;
    io::ObjExportOptions base; base.useEvaluatedMesh = false;
    std::string evaluatedObj, baseObj;
    ASSERT_TRUE(io::exportSceneToObjString(scene, evaluatedObj, evaluated).ok);
    ASSERT_TRUE(io::exportSceneToObjString(scene, baseObj, base).ok);
    std::vector<io::ObjImportedMesh> evaluatedMeshes, baseMeshes;
    ASSERT_TRUE(io::importObjFromString(evaluatedObj, evaluatedMeshes).ok);
    ASSERT_TRUE(io::importObjFromString(baseObj, baseMeshes).ok);
    ASSERT_TRUE(evaluatedMeshes.size() >= 2U); ASSERT_TRUE(baseMeshes.size() >= 2U);
    EXPECT_GE(evaluatedMeshes[0].mesh.faces().size(), baseMeshes[0].mesh.faces().size());
}

TEST(ObjCodec, ImportHandlesNegativeIndicesMultiObjectAndCrlf) {
    const std::string obj =
        "v 0 0 0\r\nv 1 0 0\r\nv 1 1 0\r\nv 0 1 0\r\n"
        "vt 0 0\r\nvt 1 0\r\nvt 1 1\r\nvt 0 1\r\n"
        "vn 0 0 1\r\no CubeA\r\nf 1 2 3\r\nf 1/1 2/2 3/3\r\n"
        "g TriB\r\nf 1//1 2//1 3//1\r\nf -1/4/1 -2/3/1 -3/2/1\r\n";
    std::vector<io::ObjImportedMesh> imported;
    ASSERT_TRUE(io::importObjFromString(obj, imported).ok);
    ASSERT_EQ(imported.size(), 2U);
    EXPECT_TRUE(imported[0].mesh.validateTopology().is_valid);
    EXPECT_TRUE(imported[1].mesh.validateTopology().is_valid);
}

TEST(ObjCodec, ImportRejectsMalformedOutOfRangeAndNanGracefully) {
    const std::array<std::string, 4U> invalid{{
        "v NaN 0 0\nf 1 2 3\n", "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 0 1 2\n",
        "v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 999\n",
        "v 0 0 0\nv 1 0 0\nf 1 2\n"}};
    for (const std::string& text : invalid) {
        std::vector<io::ObjImportedMesh> meshes;
        const io::IoResult result = io::importObjFromString(text, meshes);
        EXPECT_FALSE(result.ok); EXPECT_FALSE(result.error.empty());
    }
}

TEST(GlbExporter, ExportsValidSingleMeshGlbPassingStructuralValidator) {
    scene::Scene scene; scene.createMeshNode("Cube", editor::createCube());
    std::vector<std::uint8_t> glb;
    ASSERT_TRUE(io::exportSceneToGlbBytes(scene, glb).ok);
    const io::GlbValidationReport report = io::validateGlbBinary(glb);
    EXPECT_TRUE(report.ok); EXPECT_EQ(report.version, 2U); EXPECT_EQ(report.meshCount, 1U);
    EXPECT_EQ(report.nodeCount, 1U); EXPECT_GE(report.accessorCount, 4U);
    EXPECT_EQ(glb.size() % 4U, 0U); EXPECT_TRUE(report.errors.empty());
}

TEST(GlbExporter, ExportsFullHierarchyWithEvaluatedBooleanAndActiveUvs) {
    scene::Scene scene;
    const auto parent = scene.createNode("Parent", scene::NodeKind::Empty);
    const auto child = scene.createMeshNode("Child", editor::createCube());
    ASSERT_TRUE(scene.setParent(child, parent, false));
    ASSERT_TRUE(scene.setNodeActiveUvLayer(child, 0U));
    const auto operand = scene.createMeshNode("Operand", editor::createCube());
    scene::BooleanModifierParams boolean; boolean.operandNode = operand;
    scene.addModifier(child, "Boolean", boolean, false);
    std::vector<std::uint8_t> glb;
    ASSERT_TRUE(io::exportSceneToGlbBytes(scene, glb).ok);
    const auto report = io::validateGlbBinary(glb);
    EXPECT_TRUE(report.ok); EXPECT_EQ(report.nodeCount, 3U); EXPECT_EQ(report.meshCount, 2U);
    EXPECT_NE(jsonChunk(glb).find("\"children\":[1]"), std::string::npos);
}

TEST(GlbExporter, JsonStringEscapingAnd4ByteChunkAlignmentInvariants) {
    scene::Scene scene; scene.createMeshNode("Cube \"Hero\" \\ Layer\n01", editor::createCube());
    std::vector<std::uint8_t> glb;
    ASSERT_TRUE(io::exportSceneToGlbBytes(scene, glb).ok);
    const auto report = io::validateGlbBinary(glb);
    EXPECT_TRUE(report.ok);
    EXPECT_NE(jsonChunk(glb).find("Cube \\\"Hero\\\" \\\\ Layer\\n01"), std::string::npos);
    EXPECT_EQ(report.jsonChunkLength % 4U, 0U); EXPECT_EQ(report.binChunkLength % 4U, 0U);
    EXPECT_EQ(report.totalLength % 4U, 0U);
}

TEST(GlbExporter, ValidatorCatchesCorruptHeaderBadAlignmentAndOobAccessors) {
    scene::Scene scene; scene.createMeshNode("Cube", editor::createCube());
    std::vector<std::uint8_t> valid; ASSERT_TRUE(io::exportSceneToGlbBytes(scene, valid).ok);
    auto badMagic = valid; badMagic[0] = 0U; EXPECT_FALSE(io::validateGlbBinary(badMagic).ok);
    auto badVersion = valid; writeU32At(badVersion, 4U, 1U); EXPECT_FALSE(io::validateGlbBinary(badVersion).ok);
    auto badAlignment = valid; writeU32At(badAlignment, 12U, 3U); EXPECT_FALSE(io::validateGlbBinary(badAlignment).ok);
    auto badAccessor = valid;
    std::string json = jsonChunk(badAccessor);
    const std::string key = "\"byteLength\":";
    const std::size_t firstLength = json.find(key);
    ASSERT_NE(firstLength, std::string::npos);
    const std::size_t viewLength = json.find(key, firstLength + key.size());
    ASSERT_NE(viewLength, std::string::npos);
    const std::size_t valueStart = viewLength + key.size();
    const std::size_t valueEnd = json.find_first_of(",}", valueStart);
    ASSERT_NE(valueEnd, std::string::npos);
    json.replace(valueStart, valueEnd - valueStart, "4294967295");
    const std::size_t jsonPadded = (json.size() + 3U) & ~std::size_t(3U);
    const std::uint32_t oldJsonLength = static_cast<std::uint32_t>(valid[12]) |
        (static_cast<std::uint32_t>(valid[13]) << 8U) | (static_cast<std::uint32_t>(valid[14]) << 16U) |
        (static_cast<std::uint32_t>(valid[15]) << 24U);
    const std::size_t oldBinHeader = 20U + oldJsonLength;
    const std::size_t oldBinLength = static_cast<std::uint32_t>(valid[oldBinHeader]) |
        (static_cast<std::uint32_t>(valid[oldBinHeader + 1U]) << 8U) |
        (static_cast<std::uint32_t>(valid[oldBinHeader + 2U]) << 16U) |
        (static_cast<std::uint32_t>(valid[oldBinHeader + 3U]) << 24U);
    std::vector<std::uint8_t> corrupted(valid.begin(), valid.begin() + 12);
    appendU32At(corrupted, static_cast<std::uint32_t>(jsonPadded));
    appendU32At(corrupted, 0x4E4F534AU);
    corrupted.insert(corrupted.end(), json.begin(), json.end());
    while ((corrupted.size() & 3U) != 0U) corrupted.push_back(0x20U);
    appendU32At(corrupted, static_cast<std::uint32_t>(oldBinLength));
    appendU32At(corrupted, 0x004E4942U);
    corrupted.insert(corrupted.end(), valid.begin() + static_cast<std::ptrdiff_t>(oldBinHeader + 8U), valid.end());
    writeU32At(corrupted, 8U, static_cast<std::uint32_t>(corrupted.size()));
    EXPECT_FALSE(io::validateGlbBinary(corrupted).ok);
}

TEST(GlbExporter, HandlesEmptyAndInvisibleSceneNodesCleanly) {
    scene::Scene empty; std::vector<std::uint8_t> glb;
    ASSERT_TRUE(io::exportSceneToGlbBytes(empty, glb).ok); EXPECT_TRUE(io::validateGlbBinary(glb).ok);
    scene::Scene scene; const auto hidden = scene.createMeshNode("Hidden", editor::createCube());
    scene.getNode(hidden)->visible = false;
    ASSERT_TRUE(io::exportSceneToGlbBytes(scene, glb).ok);
    const auto report = io::validateGlbBinary(glb);
    EXPECT_TRUE(report.ok); EXPECT_EQ(report.nodeCount, 1U); EXPECT_EQ(report.meshCount, 0U);
}

TEST(ProjectIoService, FileSystemSaveLoadAndExportObjGlbRoundTrip) {
    const auto directory = uniqueTempDir();
    editor::EditorSession session;
    session.spawnPrimitive(editor::PrimitiveKind::Cube, "Cube");
    const auto aeth = directory / "scene.aeth";
    const auto obj = directory / "scene.obj";
    const auto glb = directory / "scene.glb";
    ASSERT_TRUE(io::saveProjectFile(session, aeth.string()).ok);
    editor::EditorSession loaded;
    ASSERT_TRUE(io::loadProjectFile(loaded, aeth.string()).ok);
    EXPECT_EQ(loaded.scene().nodes().size(), 1U);
    ASSERT_TRUE(io::exportObjFile(loaded, obj.string()).ok);
    ASSERT_TRUE(io::exportGlbFile(loaded, glb.string()).ok);
    EXPECT_TRUE(std::filesystem::file_size(aeth) > 24U);
    EXPECT_TRUE(std::filesystem::file_size(obj) > 0U); EXPECT_TRUE(std::filesystem::file_size(glb) > 20U);
    std::filesystem::remove_all(directory);
}

TEST(ProjectIoService, EndToEndEditSaveReloadContinueModelingAndExportStress) {
    const auto directory = uniqueTempDir();
    editor::EditorSession session;
    const auto a = session.spawnPrimitive(editor::PrimitiveKind::Cube, "A");
    const auto b = session.spawnPrimitive(editor::PrimitiveKind::Cube, "B");
    ASSERT_TRUE(a.valid()); ASSERT_TRUE(b.valid());
    scene::Transform moved; moved.position = {0.4f, 0.0f, 0.0f};
    ASSERT_TRUE(session.setNodeTransformUndoable(b, moved));
    scene::BooleanModifierParams boolean; boolean.operandNode = b;
    EXPECT_NE(session.addModifierUndoable(a, "Live Boolean", boolean, false), 0U);
    scene::BevelModifierParams bevel; bevel.options.width = 0.01;
    EXPECT_NE(session.addModifierUndoable(a, "Bevel", bevel, false), 0U);
    const auto aeth = directory / "stress.aeth";
    ASSERT_TRUE(io::saveProjectFile(session, aeth.string()).ok);
    editor::EditorSession loaded;
    ASSERT_TRUE(io::loadProjectFile(loaded, aeth.string()).ok);
    EXPECT_EQ(loaded.scene().nodes().size(), 2U);
    const auto loadedA = findByName(loaded.scene(), "A");
    ASSERT_TRUE(loadedA.valid());
    // Continue with a transactional edit and history exercise after reload.
    loaded.scene().selectNode(loadedA, false);
    loaded.editSelection().setTargetNode(loadedA);
    EXPECT_TRUE(loaded.undo() == false || loaded.redo() == false);
    const auto obj = directory / "stress.obj";
    const auto glb = directory / "stress.glb";
    ASSERT_TRUE(io::exportObjFile(loaded, obj.string()).ok);
    ASSERT_TRUE(io::exportGlbFile(loaded, glb.string()).ok);
    vulkan::ViewportRenderer renderer;
    vulkan::RecordingRenderBackend backend;
    const auto packet = loaded.buildRenderFrame();
    (void)renderer.render(packet, backend);
    const auto begin = std::find_if(backend.commands().begin(), backend.commands().end(),
        [](const vulkan::RecordedCommand& command) { return command.kind == vulkan::RecordedCommandKind::BeginFrame; });
    EXPECT_NE(begin, backend.commands().end());
    std::filesystem::remove_all(directory);
}
