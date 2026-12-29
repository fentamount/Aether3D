#pragma once

#include <string>
#include <vector>

#include "aether/editor/EditorSession.hpp"
#include "aether/io/AethProjectFormat.hpp"
#include "aether/io/GlbExporter.hpp"
#include "aether/io/ObjCodec.hpp"

namespace aether::io {

IoResult saveProjectFile(const editor::EditorSession& session, const std::string& filePath);
IoResult loadProjectFile(editor::EditorSession& session, const std::string& filePath);
IoResult exportObjFile(editor::EditorSession& session, const std::string& filePath,
                       const ObjExportOptions& options = {});
IoResult importObjIntoSession(editor::EditorSession& session, const std::string& filePath,
                              std::vector<scene::NodeHandle>& outCreatedNodes,
                              const ObjImportOptions& options = {});
IoResult exportGlbFile(editor::EditorSession& session, const std::string& filePath,
                       const GlbExportOptions& options = {});

}  // namespace aether::io
