add_library(aether_editor STATIC
    src/PrimitiveFactory.cpp
    src/ViewportOverlayBuilder.cpp
    src/EditModeSelection.cpp
    src/EditorSession.cpp)
target_include_directories(aether_editor PUBLIC include)
target_link_libraries(aether_editor PUBLIC engine_core engine_ui engine_geometry aether_scene glm::glm)
target_compile_features(aether_editor PUBLIC cxx_std_20)
