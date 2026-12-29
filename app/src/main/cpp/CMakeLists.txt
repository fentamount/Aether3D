add_library(aether3d SHARED AndroidEntry.cpp)
target_link_libraries(aether3d PRIVATE
    aether_render_core
    aether_vulkan
    aether_editor
    aether_scene
    engine_geometry
    aether_io
    engine_core
    engine_ui
    android
    log
    vulkan)
target_compile_features(aether3d PRIVATE cxx_std_20)
target_compile_options(aether3d PRIVATE -Wall -Wextra -Werror)
