#include "aether/io/ProjectIoService.hpp"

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
constexpr std::uintmax_t kMaxProjectFileBytes = 512ULL * 1024ULL * 1024ULL + 24ULL;

IoResult readFile(const std::string& filePath, std::vector<std::uint8_t>& bytes) {
    try {
        const std::filesystem::path path(filePath);
        std::error_code error;
        const std::uintmax_t size = std::filesystem::file_size(path, error);
        if (error) return {false, "Unable to stat input file: " + error.message(), 0U};
        if (size > kMaxProjectFileBytes || size > std::numeric_limits<std::size_t>::max())
            return {false, "Input file exceeds the safe size limit", 0U};
        std::ifstream input(path, std::ios::binary);
        if (!input) return {false, "Unable to open input file", 0U};
        std::vector<std::uint8_t> readBytes(static_cast<std::size_t>(size));
        if (!readBytes.empty()) input.read(reinterpret_cast<char*>(readBytes.data()), static_cast<std::streamsize>(readBytes.size()));
        if (!input || static_cast<std::size_t>(input.gcount()) != readBytes.size())
            return {false, "Input file read was incomplete", 0U};
        bytes = std::move(readBytes);
        return {true, {}, 0U};
    } catch (const std::exception& exception) {
        return {false, std::string("Input file error: ") + exception.what(), 0U};
    }
}

IoResult writeFileAtomically(const std::string& filePath, const std::vector<std::uint8_t>& bytes) {
    try {
        const std::filesystem::path destination(filePath);
        if (destination.empty()) return {false, "Output file path is empty", 0U};
        std::filesystem::path temporary = destination;
        temporary += ".aether-tmp";
        {
            std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
            if (!output) return {false, "Unable to open temporary output file", 0U};
            if (!bytes.empty()) output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
            output.flush();
            if (!output) {
                output.close();
                std::error_code ignored;
                std::filesystem::remove(temporary, ignored);
                return {false, "Failed while writing output file", 0U};
            }
        }
        std::error_code error;
        std::filesystem::rename(temporary, destination, error);
        if (error) {
            // Some platforms do not replace an existing destination with rename().
            std::error_code removeError;
            std::filesystem::remove(destination, removeError);
            error.clear();
            std::filesystem::rename(temporary, destination, error);
        }
        if (error) {
            std::error_code ignored;
            std::filesystem::remove(temporary, ignored);
            return {false, "Unable to commit output file: " + error.message(), 0U};
        }
        return {true, {}, 0U};
    } catch (const std::exception& exception) {
        return {false, std::string("Output file error: ") + exception.what(), 0U};
    }
}

}  // namespace

IoResult saveProjectFile(const editor::EditorSession& session, const std::string& filePath) {
    std::vector<std::uint8_t> bytes;
    IoResult serialized = serializeProjectToBytes(session.scene(), session.camera(), bytes);
    if (!serialized.ok) return serialized;
    return writeFileAtomically(filePath, bytes);
}

IoResult loadProjectFile(editor::EditorSession& session, const std::string& filePath) {
    std::vector<std::uint8_t> bytes;
    IoResult read = readFile(filePath, bytes);
    if (!read.ok) return read;
    scene::OrbitCamera camera;
    IoResult loaded = deserializeProjectFromBytes(bytes, session.scene(), camera);
    if (!loaded.ok) return loaded;
    session.camera() = camera;
    session.commandHistory().clear();
    session.editSelection().clear();
    return {true, {}, loaded.warnings};
}

IoResult exportObjFile(editor::EditorSession& session, const std::string& filePath,
                       const ObjExportOptions& options) {
    std::string text;
    IoResult exported = exportSceneToObjString(session.scene(), text, options);
    if (!exported.ok) return exported;
    const std::vector<std::uint8_t> bytes(text.begin(), text.end());
    return writeFileAtomically(filePath, bytes);
}

IoResult importObjIntoSession(editor::EditorSession& session, const std::string& filePath,
                              std::vector<scene::NodeHandle>& outCreatedNodes,
                              const ObjImportOptions& options) {
    std::vector<std::uint8_t> bytes;
    IoResult read = readFile(filePath, bytes);
    if (!read.ok) return read;
    const std::string text(bytes.begin(), bytes.end());
    std::vector<ObjImportedMesh> imported;
    IoResult parsed = importObjFromString(text, imported, options);
    if (!parsed.ok) return parsed;
    std::vector<scene::NodeHandle> created;
    created.reserve(imported.size());
    for (ObjImportedMesh& item : imported) {
        scene::NodeHandle handle = session.scene().createMeshNode(item.name, std::move(item.mesh));
        if (!handle.valid()) {
            for (scene::NodeHandle rollback : created) (void)session.scene().destroyNode(rollback, true);
            return {false, "Unable to allocate all imported OBJ scene nodes", 0U};
        }
        created.push_back(handle);
    }
    if (!created.empty()) session.scene().selectNode(created.back(), false);
    outCreatedNodes = std::move(created);
    return {true, {}, 0U};
}

IoResult exportGlbFile(editor::EditorSession& session, const std::string& filePath,
                       const GlbExportOptions& options) {
    std::vector<std::uint8_t> bytes;
    IoResult exported = exportSceneToGlbBytes(session.scene(), bytes, options);
    if (!exported.ok) return exported;
    const GlbValidationReport validation = validateGlbBinary(bytes);
    if (!validation.ok) return {false, "Generated GLB failed structural validation: " +
        (validation.errors.empty() ? std::string("unknown validator error") : validation.errors.front()), 0U};
    return writeFileAtomically(filePath, bytes);
}

}  // namespace aether::io
