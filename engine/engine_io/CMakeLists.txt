add_library(aether_io STATIC
    src/BinaryStream.cpp
    src/AethProjectFormat.cpp
    src/ObjCodec.cpp
    src/GlbExporter.cpp
    src/ProjectIoService.cpp)
target_include_directories(aether_io PUBLIC include)
target_link_libraries(aether_io PUBLIC engine_geometry aether_scene aether_editor glm::glm)
target_compile_features(aether_io PUBLIC cxx_std_20)
