add_executable(aether_native_tests RaycasterTests.cpp TouchInputTests.cpp)
target_link_libraries(aether_native_tests PRIVATE engine_core engine_geometry engine_ui GTest::gtest_main)
if(NOT AETHER_USE_BUNDLED_FALLBACK_DEPS)
    include(GoogleTest)
    gtest_discover_tests(aether_native_tests)
    # GeometryTopologyTests.cpp was written against the offline shims: it relies on
    # their transitive <algorithm> and on brace-free EXPECT_* inside if statements.
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        set_source_files_properties(GeometryTopologyTests.cpp PROPERTIES
            COMPILE_OPTIONS "-include;algorithm;-Wno-dangling-else")
    endif()
endif()

target_sources(aether_native_tests PRIVATE GeometryTopologyTests.cpp)
target_link_libraries(aether_native_tests PRIVATE engine_geometry)

target_sources(aether_native_tests PRIVATE ModelingOpsTests.cpp)

target_sources(aether_native_tests PRIVATE InsetExtrudeOpsTests.cpp)

# Stage 02B-3 modular loop-cut, bridge and spin regression suite.
target_sources(aether_native_tests PRIVATE LoopCutBridgeSpinOpsTests.cpp)

# Stage 02B-4 surface knife and plane-bisect regression suite.
target_sources(aether_native_tests PRIVATE KnifeOpsTests.cpp)

# Stage 02C-1 incremental GPU cache and exact geometric predicates.
target_sources(aether_native_tests PRIVATE CacheAndPredicatesTests.cpp)

# Stage 02C-2 exact homogeneous coordinates and Boolean arrangement extraction.
target_sources(aether_native_tests PRIVATE BooleanArrangementTests.cpp)

# Stage 02C-3 exact manifold Boolean regression suite.
target_sources(aether_native_tests PRIVATE BooleanOpsTests.cpp)

# Stage 03A scene graph, transforms, BVH and movable mesh lifecycle suite.
target_sources(aether_native_tests PRIVATE SceneGraphTests.cpp)
target_link_libraries(aether_native_tests PRIVATE aether_scene)

# Stage 03B non-destructive modifier stack and dependency-graph regression suite.
target_sources(aether_native_tests PRIVATE ModifierStackTests.cpp)

# Stage 03C undo/redo, viewport camera, gizmo and render bridge regression suite.
target_sources(aether_native_tests PRIVATE ViewportAndUndoTests.cpp)
target_link_libraries(aether_native_tests PRIVATE aether_scene)

# Stage 04A primitive factory, viewport overlays and touch-first editor session.
target_sources(aether_native_tests PRIVATE EditorSessionTests.cpp)
target_link_libraries(aether_native_tests PRIVATE aether_editor)

# Stage 04B portable viewport renderer and runtime controller.
target_sources(aether_native_tests PRIVATE VulkanRendererTests.cpp)
target_link_libraries(aether_native_tests PRIVATE aether_render_core aether_editor aether_scene engine_geometry)

# Stage 04C native project, OBJ and glTF I/O regression suite.
target_sources(aether_native_tests PRIVATE ProjectIoTests.cpp)
target_link_libraries(aether_native_tests PRIVATE aether_io aether_editor aether_scene engine_geometry)
