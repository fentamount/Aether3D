add_library(engine_geometry STATIC
    src/Raycaster.cpp
    src/BMesh.cpp
    src/Triangulation.cpp
    src/GpuMeshCache.cpp
    src/ExactPredicates.cpp
    src/ExactPoint.cpp
    src/ops/BooleanArrangement.cpp
    src/SpatialBVH.cpp
    src/ModelingOps.cpp
    src/ops/MeshCleanupOps.cpp
    src/ops/InsetExtrudeOps.cpp
    src/ops/LoopCutBridgeSpinOps.cpp)
target_include_directories(engine_geometry PUBLIC include)
target_link_libraries(engine_geometry PUBLIC glm::glm)
target_compile_features(engine_geometry PUBLIC cxx_std_20)

# Stage 02B-4 surface knife and plane-bisect operators.
target_sources(engine_geometry PRIVATE src/ops/KnifeOps.cpp)

# Stage 02C-3 exact manifold Boolean (union, difference, intersection).
target_sources(engine_geometry PRIVATE src/ops/BooleanOps.cpp)
