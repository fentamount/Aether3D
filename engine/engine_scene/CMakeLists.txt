add_library(aether_scene STATIC
    src/Transform.cpp
    src/SceneGraph.cpp
    src/ModifierStack.cpp
    src/CommandHistory.cpp
    src/ViewportCamera.cpp
    src/TransformGizmo.cpp
    src/RenderSceneBridge.cpp)
target_include_directories(aether_scene PUBLIC include)
target_link_libraries(aether_scene PUBLIC engine_geometry glm::glm)
target_compile_features(aether_scene PUBLIC cxx_std_20)
