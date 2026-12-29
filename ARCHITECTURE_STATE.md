# Aether3D Architecture State

Last updated: 2026-12-29
Stage: 04 / Interactive Editor, Portable/Vulkan Viewport Renderer, Android NDK/Kotlin Wiring & Project/OBJ/glTF-2.0 I/O — COMPLETE for host-offline verification; Android/Vulkan field verification remains external

## Locked decisions
- Android host: Kotlin `Activity` with `SurfaceView`, Android View toolbar overlay and JNI-owned native editor controller.
- Minimum Android API: 29.
- ABI target: arm64-v8a.
- Native language: C++20.
- Graphics baseline: Vulkan 1.1; optional device capabilities are discovered at runtime.
- Build: Gradle Kotlin DSL, Android Gradle Plugin 8.7.3, CMake 3.28.3, Ninja via Android toolchain.
- Android surface: `SurfaceHolder` lifecycle -> JNI `ANativeWindow_fromSurface` -> `VkAndroidSurfaceKHR`; native code releases its acquired `ANativeWindow` reference on surface loss.
- UI overlay: Android Views; viewport remains native-owned.
- Memory allocator: VMA; math: GLM; tests: GoogleTest.

## Current source inventory
- `engine_core`: multi-pointer gesture classifier (orbit/select/pan/pinch/roll/stylus classification).
- `engine_geometry`: modeling mesh kernel, exact Boolean arrangement/classification, AABB BVH broad-phase, GPU mesh staging cache, and screen/world ray helpers.
- `engine_scene`: standalone quaternion/TRS math, column-major matrix helpers, generational parent-child scene graph, dirty world-transform propagation, world AABBs, mesh raycast picking, and selection manager.
- `engine_ui`: safe-area-aware thumb-zone radial menu placement.
- `engine_vulkan`: Vulkan-header-free `aether_render_core` (render contracts, mesh cache, four-pass packet renderer, recording validator and `EditorAppController`) plus conditional `aether_vulkan` (Android Vulkan context, depth-enabled swapchain, VMA resources and five pipelines).
- `engine_io`: Vulkan-independent `aether_io` with little-endian binary stream/CRC32, `.aeth` project serialization, Wavefront OBJ import/export, GLB 2.0 export/structural validation and filesystem `ProjectIoService`.
- `app`: Kotlin `SurfaceView` + Choreographer loop, JNI surface/touch/HUD/action bridge and Android toolbar; native mutex protects lifecycle and controller/backend calls.
- `shaders`: Workbench studio/UV checker, procedural grid and overlay GLSL sources (SPIR-V is built only when `glslc` is available).
- `tests/native`: GoogleTest cases for ray intersection, gesture basics and radial placement.

## Current verification caveats (Stage 04B)
- The portable renderer and command-recording backend are host-buildable and are covered by the native suite. They do not prove actual GPU rendering.
- `glslc` and `glslangValidator` are unavailable in the current host, so GLSL syntax/SPIR-V compilation is pending a Vulkan SDK environment. The Android backend requires the generated six `.spv` assets to create its pipelines; without them Android falls back to clear-only frames.
- Device capability flags still describe API/extension availability. Ray-query, dynamic-rendering and descriptor-indexing feature chains are not enabled for application use.
- Swapchain creation includes depth attachments and resize/surface teardown/recreation, but out-of-date/suboptimal automatic swapchain recreation and device-loss recovery still require hardening.
- Kotlin forwards multi-pointer IDs/coordinates and native editor gestures are wired, but stylus pressure/tilt semantics, thumb-zone radial menu drawing, advanced snapping and the 3D axis widget remain incomplete.
- Android NDK/Gradle compilation, validation-layer checks, physical-device visual verification, thermal profiling and 60/90/120 Hz frame pacing have not been run in this environment.

## Memory/lifetime rules
- VulkanContext owns VkInstance, VkSurfaceKHR, VkDevice and VmaAllocator.
- VulkanSwapchain is non-copyable by composition and destroys framebuffers, render pass, views, semaphores, fence, command pool and swapchain before context teardown.
- `SurfaceHolder` owns the Java `Surface`; JNI calls `ANativeWindow_fromSurface` and releases the acquired native reference during teardown.
- Mesh, overlay, depth image and uniform allocations use VMA-managed resource paths; renderer shutdown waits for device idle before releasing transient buffers and pipelines.

## Next engineering steps
1. Compile all six GLSL shaders to SPIR-V with Vulkan SDK `glslc`, then verify descriptor/push-constant layouts against the shader binaries.
2. Build the Android arm64 APK with the Android SDK/NDK and validate lifecycle, touch capture, rendering and resource retirement on real Adreno/Mali hardware.
3. Harden automatic swapchain recreation for `VK_ERROR_OUT_OF_DATE_KHR` / `VK_SUBOPTIMAL_KHR`, add device-loss handling and verify depth formats on target devices.
4. Add Vulkan validation-layer and GPU capture checks, then benchmark upload strategy, memory usage and sustained frame pacing.
5. Complete stylus pressure/tilt behavior, snap primitives, axis widget and radial-menu drawing/hit testing.

## Build prerequisites
- Android Studio / JDK 17.
- Android SDK Platform 35 and NDK r27 or newer.
- CMake 3.28.3.
- Network access for Gradle Maven and CMake FetchContent dependencies (GLM, VMA, GoogleTest).
- Kotlin `SurfaceView` is the app surface frontend; the existing GameActivity Gradle artifact remains an unused dependency and is not the native entrypoint.

## Capability caveat
The current device scoring inspects Vulkan API versions and extension-name availability. It does not yet query the complete `VkPhysicalDeviceFeatures2` dependency chain, and it deliberately does not enable ray query, dynamic rendering or descriptor indexing in logical-device creation. Only swapchain support is enabled/required for the present-only baseline. This avoids enabling optional feature chains before their full dependency validation exists.

# Stage 02 — Geometry Kernel (2026-12-28)

## Implemented in this source increment
- `engine_geometry` now includes a PMR monotonic arena owning stable-address `BMVert`, `BMEdge`, `BMLoop`, and `BMFace` records. Per-record IDs are monotonic for the lifetime of a mesh.
- `BMEdge` maintains a circular radial-loop cycle; `BMLoop` maintains face next/previous and radial next/previous links.
- N-gon face creation, face normals, edge crease/bevel-weight/seam metadata, per-loop UV storage, vertex weight storage, and topology integrity validation are present.
- Face extrusion creates a translated cap and side quads. `validate(true)` checks radial valence two and loop-cycle integrity (it does not yet test consistent winding or geometric self-intersection).
- Ear-clipping triangulation projects an N-gon to its dominant plane and rejects degenerate/self-blocking cases rather than emitting a knowingly invalid triangulation.
- `DirtyMeshCache` skips work when the mesh revision is unchanged. On any change it currently rebuilds the complete indexed output; per-face incremental GPU buffer updates are not yet implemented.
- A median-split triangle BVH and ray/triangle intersection are present.
- UV seam and per-loop UV data types are present; LSCM, island extraction, packing, and UV editor are not implemented.
- Bevel option validation is present; geometric bevel generation is not implemented.

## Explicitly not implemented in this increment
Boolean operations (exact/robust), inset, loop cut, knife, bridge, poke, tris-to-quads, merge-by-distance, spin, full bevel, sculpt brushes, symmetry/falloff, adaptive BVH refit, LSCM, smart UV projection, UV packing, and UV editor rendering. These require dedicated algorithms and independent tests; they must not be represented as completed features.

## Memory and ownership
`BMesh` owns all topology records through `std::pmr::monotonic_buffer_resource`. Records have stable addresses. `BMesh` explicitly destroys records before releasing the arena so nested `std::vector` members release their allocations. Mesh mutation increments a global revision; vertex edits also increment incident edge/face revisions.

## Build and verification state
- Geometry tests were added for radial cycles, extrusion radial valence, N-gon ear clipping, dirty cache invalidation, bevel parameter validation, and BVH ray hits.
- Host CMake configure was attempted with CMake 3.31.6 and GCC 14.2.0. Configuration stopped before compilation because FetchContent could not resolve `github.com` while downloading GLM. Therefore no compile or GoogleTest pass is claimed.
- Android NDK/Gradle build and device validation have not been run.

## Next geometry milestones
1. Add robust face winding/orientation checks and transactional topology rollback.
2. Implement bevel with vertex-fan construction and overlap handling; test boundary, concave, and non-manifold cases.
3. Add inset and loop-cut/slide using explicit edge-ring traversal.
4. Add robust Boolean via a well-defined exact-predicate/mesh arrangement strategy and extensive coplanar tests.
5. Add sculpt BVH refit and brush kernels.
6. Add LSCM solve, chart generation, and UV packing.

## Stage 02A — Offline host build foundation (2026-12-28)

### Implemented and verified
- Added `AETHER_USE_BUNDLED_FALLBACK_DEPS` (default `OFF`). When enabled, CMake uses the local compatibility headers under `third_party/offline_shims/` and a small test-registration/assertion runner. Normal production/Android configuration continues to resolve upstream GLM 1.0.1, Vulkan Memory Allocator 3.1.0, and GoogleTest 1.15.2 through FetchContent.
- Host-only CMake no longer configures Android GameActivity or Vulkan engine targets. Those targets are included only for `ANDROID` builds; this permits native geometry/input/UI tests without an Android SDK.
- GCC 14.2.0 / CMake 3.31.6 / Ninja host configure and compile succeeded with `-DAETHER_BUILD_TESTS=ON -DAETHER_USE_BUNDLED_FALLBACK_DEPS=ON`.
- Executed `build-offline/tests/native/aether_native_tests`: 11 tests, 0 failures, process exit code 0.

### Important scope limits — NOT completed in Stage 02A
- The fallback GLM headers implement only the subset currently consumed by this repository. They are a build shim, not a replacement for full GLM and must not be used for production rendering/math validation.
- The fallback test runner implements only the TEST/EXPECT/ASSERT macros currently used in this repository. It is not GoogleTest-equivalent in semantics or reporting.
- `BMesh` still uses `std::pmr::monotonic_buffer_resource`; chunked free-list recycling and allocator reuse/leak tests are NOT implemented.
- Euler operators (`splitEdge`, `joinEdgeKillVert`, `killFace`, `killEdge`, `makeFace`), winding-consistent BFS, `TopologyReport` v2, and RAII transactional rollback are NOT implemented.
- `ModelingOps::bevelEdges` is NOT implemented. The existing function only validates bevel parameters. No claim is made for single-edge, 2-way miter, 3+ way corner, all-edge cube, clamp-overlap, UV/weight preservation, N-gon, open-boundary, or superellipse bevel behavior.
- The eight requested Stage 02A bevel/allocator/transaction test suites have NOT been added or run. The 11 passing tests are the pre-existing Stage 02 host tests only.
- Android NDK/Gradle APK build and device verification have NOT been run.

### Next required engineering work
1. Replace monotonic object storage with chunked typed pools and add explicit safe element destruction/recycle APIs.
2. Implement topology report and Euler operators, then transactional mutation semantics with pointer-safe rollback (prefer stable handles/generations over restoring raw pointers from copied snapshots).
3. Implement and validate bevel topology incrementally: isolated manifold edge, 2-way junction, multi-edge corner patch, clamp, profile, UV/weights, N-gons, and boundaries.
4. Add the eight specified test suites and report each supported topology case separately. Keep unsupported non-manifold input explicit.

## Stage 02A-1 implementation status (2026-12-28)

### Implemented in this iteration
- Replaced the monotonic PMR arena with chunked `SlotPool<T>` storage (256-slot chunks, O(1) free-list allocation/recycle, per-slot `uint32_t` generation). Existing pointer-returning API remains for compatibility; strongly typed `VertHandle`, `EdgeHandle`, `LoopHandle`, and `FaceHandle` plus `isAlive`/`resolve` are available.
- Added handle-based vertex/edge/face creation and deletion, radial loop unlinking, edge splitting with position/weight/available UV interpolation, basic edge-join operations, face winding flip, and connected-face winding correction.
- Added `TopologyReport` with radial/disk adjacency consistency checks, degeneracy, winding conflict, edge valence classification, and face connected-component count.
- Added RAII `BMeshTransaction`; rollback reconstructs mesh topology, positions, vertex weights, loop UVs, face flags/revisions, edge flags/weights, and restores the public mesh revision and ID counters.
- Added five test cases (16 total tests including the original 11). Pool test repeatedly creates and deletes 10,000 triangle meshes and verifies fixed 256-slot chunk capacities and stale-handle rejection.

### Verified
- Host offline build: GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1.
- Build command: `cmake -S . -B build-offline -G Ninja -DAETHER_BUILD_TESTS=ON -DAETHER_USE_BUNDLED_FALLBACK_DEPS=ON && cmake --build build-offline -j2`.
- Test executable: `./build-offline/tests/native/aether_native_tests`.
- Latest result: **16 tests, 0 failures**.

### Explicit limitations / not yet production-complete
- `BMeshTransaction` is a logical reconstruction rollback, not a bit-for-bit restoration of internal pool slot occupancy, free-list order, slot generations, or pointer identity. Existing raw pointers must be treated as invalid after rollback; handle identity preservation across rollback is not guaranteed. A true exact rollback requires pool-state cloning or a mutation journal and dedicated tests.
- `recalcNormalsConsistent()` and `flipFaceWinding()` currently rebuild affected faces; external raw face/loop pointers can become invalid, and UV/face metadata preservation during standalone winding flips needs dedicated coverage.
- `joinEdgeKillVert()` currently handles only a wire-vertex valence-2 case; it is not a general manifold Euler collapse and does not rewrite incident face loops.
- `splitEdge()` reconstructs affected faces and interpolates the available per-loop UV/vertex-weight data, but does not preserve every possible custom per-loop attribute because none are modeled yet.
- Disk adjacency is represented by per-vertex edge vectors and validated for reciprocal membership; it is not a fully intrusive Blender-style disk-cycle structure.
- No Android NDK/device build has been run. Offline fallback shims are a limited host subset, not proof of compatibility with full upstream GLM/GoogleTest.
- Geometric bevel remains intentionally postponed to Stage 02A-2.

## Stage 02A-1.5 — Exact rollback, in-place winding, and manifold vertex dissolve (2026-12-28)

### Implemented
- `SlotPool<T>` stores 256-slot chunks behind `std::unique_ptr<Slot[]>`; growth of the chunk-pointer vector does not relocate any existing slot. `captureSnapshot()` records capacity, live count, free-list head/order, per-slot generation/next/live state, and active values. `restoreSnapshot()` restores into the existing chunk allocations, truncating chunks allocated after the snapshot.
- `BMeshTransaction` snapshots all four typed pools plus the mesh pointer lists, edge map, ID counters, and revision. Rollback restores slot occupancy/generations/free-list state and rehydrates records at their original slot addresses. Nested and sequential transactions use independent snapshots.
- `flipFaceWinding()` uses three distinct phases: capture loop and old-edge arrays and unlink all radial memberships; rewire `next`, `prev`, and `edge` in place from those arrays; then relink all loops. Loop/face slots, handles, UV vectors, and loop vertex/face ownership are preserved.
- `recalcNormalsConsistent()` completes component BFS and computes all `should_flip` states before mutating any face. It then applies the required in-place flips in a separate pass.
- `joinEdgeKillVert()` now handles a valence-2 vertex whose two incident edges have manifold/boundary radial valence, rejects duplicate replacement edges and incident triangles, and performs the rewrite inside an internal `BMeshTransaction`. Incident face loops are rewired in place; the removed vertex loops and original edges are retired.
- Disk adjacency intentionally remains `std::vector<BMEdge*>` per vertex; it was not converted to an intrusive disk cycle.

### Stage 02A-1.5 tests
- Added `Transaction.RollbackPreservesExactHandlesGenerationsAndFreeList`.
- Added `Winding.FlipInPlacePreservesFaceLoopHandlesAndUVs`.
- Added `EulerOps.JoinEdgeKillVertOnManifoldFacesRestoresQuad`.
- Added `EulerOps.JoinEdgeKillVertRejectsDegenerateTriangleSafely` (also checks duplicate-edge rejection).
- Full native suite: **20 tests, 0 failures, EXIT_CODE: 0**.

### Clean offline host verification
- Compiler: GCC/G++ 14.2.0.
- CMake: 3.31.6.
- Ninja: 1.12.1.
- Configure: `cmake -S . -B build-release-check -G Ninja -DAETHER_BUILD_TESTS=ON -DAETHER_USE_BUNDLED_FALLBACK_DEPS=ON -DCMAKE_CXX_COMPILER=g++ -DCMAKE_CXX_FLAGS='-Wall -Wextra -Werror'`.
- Build: `cmake --build build-release-check -j2` (clean configure and full compile; no warnings promoted by `-Werror`).
- Test: `./build-release-check/tests/native/aether_native_tests` — 20/20 passed, process exit code 0.

### Scope notes
- This is host-side verification with the repository's bundled offline compatibility shims. It is not an Android NDK/Gradle build and does not establish runtime behavior on a physical Android device.
- Pool restore preserves slot addresses, but restoring a snapshot ends and reconstructs the C++ object lifetime at each active slot; callers should retain pointer values only as references to the restored object at that same address, and generational handles remain the preferred durable identity.
- The join operator is deliberately restricted to the documented valence-2 manifold/boundary case; it rejects triangles and duplicate replacement edges rather than attempting ambiguous topology repair.

## Stage 02A-2 — Bevel kernel status (2026-12-28; partial, NOT release-complete)

### Implemented in this partial increment
- Added the `BevelOffsetType` enum (`OFFSET`, `WIDTH`) to the public options model. This is an API declaration only; width-to-offset conversion is not implemented.
- Added a standalone superellipse profile evaluator using the specified exponent mapping, clamped profile domain, endpoint handling, and finite-value guards.
- Added one focused profile test covering endpoints and the relative midpoint displacement for profiles 0.25, 0.5, and 0.15.
- Offline host build with GCC 14.2.0, CMake 3.31.6, Ninja, and `-Wall -Wextra -Werror` succeeds. Native test result: 21/21 passed, exit code 0.

### Explicitly NOT implemented or verified
- `ModelingOps::bevelEdges(BMesh&, span<EdgeHandle>, const BevelOptions&)` does not exist yet. No BMesh topology is modified by a bevel operation.
- No `BevVert`, cyclic `EdgeHalf`, face-plane `BoundVert`, OFFSET/WIDTH conversion, edge sliding, global overlap clamp, shrunk-face reconstruction, edge ribbons, terminal/miter/corner `VMesh`, or multi-edge junction generation exists.
- No bevel UV/weight interpolation, seam/crease preservation through bevel, bevel-specific transaction commit/rollback path, or bevel-triggered GPU cache validation exists.
- The six required bevel integration suites have not been added. The suite remains 21 tests, not the requested 26/26.
- Cube, all-edge cube, extreme clamp, pentagonal prism, open-boundary bevel, and bevel manifold/Euler/volume properties are unverified.
- Non-manifold bevel input behavior and free-form profile curves remain unsupported/unimplemented.

### Release decision
Stage 02A-2 is **not complete and must not be represented or shipped as a geometric bevel release**. The current source is a partial mathematical/API increment only. A release candidate requires the actual topology builder and all six integration suites to pass, followed by a clean build and package verification.

## Stage 02A-2a-1B — Closed manifold 1-way valence-3 bevel (2026-12-28)

### Implemented
- Replaced the preflight-only `bevelEdges()` rejection path with an actual transactional mesh reconstruction kernel for closed-manifold edges whose two endpoint fans both have valence 3.
- Canonical face orientation is derived from the first radial loop. The kernel identifies the two adjacent faces, each endpoint's two non-selected fan edges, and the unique opposite face; it rejects ambiguous fans, repeated opposite faces, edge aliases, and inconsistent local winding before destructive reconstruction.
- Added OFFSET and WIDTH conversion, guarded dihedral handling, endpoint-local edge sliding with bounded fractions, and `S + 1` superellipse profile vertices at both endpoints. Profile endpoints are pinned exactly to the computed slide points.
- Snapshots all loops and UV layers for the two side faces and two opposite faces. Rebuilds the side faces, expands each opposite face with the complete endpoint profile chain in its original winding direction, and creates `S` consistently wound ribbon quads.
- Interpolates vertex weights at both slide endpoints and along the profile, and interpolates per-loop UV layers for rebuilt side/opposite faces and ribbon quads. Snapshot identity uses generational vertex handles rather than dereferencing deleted vertex pointers.
- Supports a set of selected edges when no selected endpoints are shared; edges are processed sequentially so disjoint selections can share and reconstruct a face without sharing a vertex.
- All changes remain inside `BMeshTransaction`. The operation commits only after `recalcNormalsConsistent()` and a closed-manifold topology validation with zero winding conflicts, degenerate elements, wire edges, boundary edges, or non-manifold edges.
- `DirtyMeshCache` indexed triangulation is covered after bevel reconstruction.

### Tests added/updated
- Replaced the former valence-3 single-edge rejection test with a tetrahedral valence-3 bevel success test.
- Added `Bevel.SingleEdgeCubeGeometryAndEuler` for `segments = 1` and `4`; checks exact V/E/F counts, Euler characteristic, closed manifoldness, winding, degeneracy, and positive reduced signed volume.
- Added disjoint multi-edge and WIDTH-offset coverage within the geometry/Euler test.
- Added `Bevel.PreservesUVWeightsAndRebuildsGpuMesh` for two UV layers, finite/interpolated weights, revision invalidation, and valid indexed triangulation.
- Added `Bevel.GeometricProfileCurveVariation` for profiles 0.5, 0.25, and 0.15.
- Native host suite: **28 tests, 0 failures**.

### Explicit scope limits
- This increment is not a general bevel implementation. Endpoint valence >= 4, multiple selected edges that share an endpoint, open-boundary fans, and non-manifold neighborhoods remain unsupported and are rolled back.
- General miter/chain junctions, all-edge cube corner patches, robust global overlap/self-intersection prevention, and arbitrary bevel selection networks remain future work. The per-edge slide clamp is local, not a global collision solver.
- `BevelOptions::clampOverlap` is not yet a complete global overlap policy. The current kernel applies its bounded edge-slide clamp as a safety limit regardless of that option.
- Host verification uses bundled offline GLM and test shims; it is not a substitute for an upstream dependency build or Android NDK/device verification.

### Release verification
- GCC/G++ 14.2.0, CMake 3.31.6, Ninja 1.12.1.
- Clean offline configure/build with `-Wall -Wextra -Werror`.
- `aether_native_tests`: **28 tests, 0 failures, process exit code 0**.

## Stage 02A-2a-2A — valence>=4 terminal cap (2026-12-28)

- `buildEndpointPlan()` accepts endpoint valence >= 3; every incident edge must be radial-2 and the vertex must have a single face fan (bow-tie vertices are rejected).
- Valence 3: unchanged (`F_opp` rebuilt, `V` removed). Valence >= 4: `F_side_a` / `F_side_b` receive `P[0]` / `P[S]`, `V` and its fan are kept, and a terminal cap closes the profile (`V1`: `V1,P0..PS`; `V0`: `V0,PS..P0`).
- `F1`, `F2` and all outer faces of both endpoints must be distinct.
- Selected edges sharing a vertex are still rejected. BevVert batch refactor is deferred to 02A-2a-2B.

### Known limitation: coplanar (flat) edge at a valence >= 4 endpoint
On a true box, a middle-ring edge has coplanar faces and `e_a`, `e_b` are collinear. The bevel is topologically valid but geometrically degenerate: both caps have zero area, for even `segments` the middle profile point coincides with `V`, and the ear-clip GPU mesh omits triangles (S=2: 28 of 32). Topology validation does not detect this. A bulged ring (real dihedral angle) has none of these defects. A policy (reject coplanar edges, or skip the cap) is still to be decided.

## Stage 02A-2a-2B — batch BevVert builder + coplanar guard (2026-12-28)

- `processOneEdge()` is replaced by one batch: plan all edges, solve all profiles from original geometry, snapshot each affected face once, clean up once, rebuild, validate, commit.
- Scope is unchanged: one beveled edge per vertex, closed interior manifold, valence >= 3. Shared-vertex selections are still rejected (2-way is 02A-2a-2C).
- A slide edge slid from both ends is clamped to 0.48 of its length per end (otherwise 0.98).
- Coplanar guard (valence >= 4): reject if `dot(N1,N2) > 0.9999` or `dot(dir_a,dir_b) < -0.999`. This resolves the 2A coplanar limitation.
- No `recalcNormalsConsistent()` in `bevelEdges()`. Input with winding conflicts anywhere is now rejected, not repaired.
- Every created face must have area > 1e-7, else `TopologyValidationFailed`. Very small widths (including 0) are therefore rejected.
- Only the beveled and slid edges are deleted; other edges of a retained fan keep their handles and attributes.
- `created_faces` counts each rebuilt face once, even when several endpoints share it.

### Known limitation: self-intersection is not detected
With a concave profile (0.15) and width large enough to hit the slide clamp, some 2- and 3-edge selections are accepted but self-intersect (ear clip drops triangles; some cube cases have negative signed volume). The 02A-2a-2A code shows the same class of failure, so it predates this refactor. No single-edge case failed in the sweep.

## Stage 02A-2a-2C — Phase-5 guards + 2-way corners (2026-12-28)

- Corners are planned per vertex. One or two beveled edges are supported on closed interior manifold fans.
- 2-way: e1/e2 split the fan into two sectors with 0 or 1 non-beveled edge each. 0: BoundVert is the offset-line intersection in the single face, planar UV/weight interpolation (near-collinear edges use a third face corner as the second basis vector). 1: BoundVert slides along that edge. Both share one superellipse profile; V is removed.
- Still rejected: 3+ beveled edges at a vertex, a sector with 2+ non-beveled edges, boundary / non-manifold / bow-tie corners.
- Phase 5 guards (`TopologyValidationFailed`, full rollback): complete ear-clip triangulation of every created face; rebuilt faces keep `dot(new_normal, orig_normal) > 0`; a closed input with volume > 1e-6 must stay > 1e-6.

### Known limitation: the guards do not detect all self-intersection
Sweep over cube and bulged loop-cut box selections (widths 0.05 to 5.0, segments 1 and 4, profiles 0.15 to 0.95), checked with a separate strict triangle-intersection test:
- width <= 0.45: no self-intersection found, and no rejection other than the sector rule.
- width 1.5 and 5.0 (at or beyond the edge length): many accepted results still intersect themselves, at every tested profile. Some also have a larger volume than the input.
- Example: cube edges 0-1, 2-3, 4-5, width 5, profile 0.15, segments 4 or 5.
Proactive clamp overlap (02A-2c) or an intersection guard is needed to close this.

## Stage 02A-2b — N-way VMesh corner patch (2026-12-28)

- `beveled_count >= 3` is supported for every `segments >= 1`: CCW order from face loops, one BoundVert per sector (same 0/1-edge solver as 2-way), one profile per beveled edge around `M_ei`, and an S==1 / even / odd VMesh.
- Still rejected: a sector with 2+ non-beveled edges, boundary / non-manifold / bow-tie corners.
- VMesh interior positions, UVs and weights are graph-harmonic (Gauss-Seidel). Iterations = max(32, 2*m*m), m = S/2. This differs from the fixed 32 in the stage spec: with 32, the all-edge cube is rejected from S=35 (width 0.2).
- A BoundVert between two faces that have different UVs (seam) takes their average inside the corner patch, so the patch does not preserve that seam exactly.
- At profile 0.5 the cube corner is not spherical: interior vertices lie 0.155-0.199 from the sphere center of radius 0.2 (flatter than a sphere). At profile 0.25 the patch is planar.
- The 1e-7 area guard rejects fine patches on small bevels (cube all edges, width 0.03: from S=31).
- Width / clamp overlap limitations from 02A-2a-2C remain for 02A-2c.

## Stage 02A-2c — global clamp overlap + open boundary bevel (2026-12-28)

**Stage 02A (Topology Integrity v2 + Precision Geometric Bevel): COMPLETE for the host native build.** Android NDK/Gradle build and on-device behavior are not verified.

### Clamp overlap (`BevelOptions::clampOverlap`, default true)
- One uniform offset scale in (0,1] from the unclamped BoundVert displacements: touched edges may lose at most 0.96 of their length; with profile < 0.25, P0 + P1 - M may reach at most 0.48 along an incident edge. Phase-5 rejections retry at 0.75x, up to 8 times. The applied value is `BevelResult::effective_clamp_scale`.
- One short edge anywhere reduces the width of the whole selection.
- Off: no scaling. A width whose ends would meet or pass (more than 0.98 of an edge) is rejected with `TopologyValidationFailed`. This check is needed because Phase 5 accepts a face inset past itself in both directions.
- The former per-edge 0.48/0.98 clamps are removed.

### Open boundaries
- Selected edges must have two faces. One beveled edge at a boundary vertex: valence 3 (no cap, coplanar allowed) or valence >= 4 (cap, coplanar guard applies).
- On open input, boundary edges are allowed and the volume guard is skipped.

### Verification of self-intersection
Random selections on cube, octahedron, hexagonal bipyramid, pentagonal prism, bulged box, L prism and flat/folded grids: no crossing found at widths 0.05-0.2 (S 1-8) or 1.5-10 with clamp on (S 1,2,3,4,7). The checker finds edge-through-triangle crossings only; coplanar overlap and contact are not detected. An earlier version of the checker counted rounding noise between coplanar quads; it was corrected in this stage.

### Deliberately deferred
- Two or more beveled edges at a boundary vertex; beveling a boundary edge.
- A sector with two or more non-beveled edges.
- Coplanar edge at a valence >= 4 one-way endpoint.
- `WIDTH` offset type on a coplanar edge is rejected (offset undefined), including on flat sheets.
- Corner patch is harmonic, not spherical; UV seams inside a corner sector are averaged.
- Area guard 1e-7 rejects very fine patches on small bevels.
- Only convex and simple concave test shapes were probed; arbitrary imported meshes were not.

## Stage 02B-1 — Poke Faces, Tris-to-Quads, Merge by Distance (2026-12-28)

Host native build only; Android NDK/Gradle and device behavior are not verified.

### Layout
- `MeshCleanupOps.hpp` / `src/ops/MeshCleanupOps.cpp`: `ModelingOps::{pokeFaces, trisToQuads, mergeByDistance}`.
- `tests/native/ModelingOpsTests.cpp`: 13 tests (8 from the stage spec, 5 extra).
- `BMesh` additions: `killFaces`, `killEdges`, `killVertices` (one order-preserving sweep). The single-element kills scan the whole list per call, which made the operators quadratic. Existing functions are unchanged.

### Behavior worth knowing
- Gates for poke and tris-to-quads compare with the input: no new winding conflicts, non-manifold or wire edges. Pre-existing defects elsewhere do not block the operator.
- Poke: `MeanWeighted` is the plain vertex average (as specified), not Blender's edge-length weighting. A concave face whose center falls outside yields overlapping triangles. A zero-area triangle rolls back the whole selection.
- Tris-to-quads: the convexity test uses normalized edge vectors so it is scale independent. A pair is rejected when edge c-d already exists.
- Merge: clusters are transitive, so a chain can span more than `distance`. Pinched faces are split into simple faces. Seam, crease, bevel weight and loose wires are carried to the surviving edges. UVs are averaged only where consecutive corners collapse.
- Merge may produce non-manifold edges or join opposite-facing sheets; it commits and says so in `message`. Zero-area faces with 3+ distinct vertices are not detected.
- Merge `unselectedTargets`: each cluster welds to the nearest unselected vertex, which does not move.

### Performance (x86-64 host, -O2, 128x128 grid)
Merge (65k input vertices) ~175 ms, tris-to-quads (32k triangles) ~80 ms, poke (16k faces) ~100 ms. Not measured on a phone. `BMeshTransaction` copies the whole mesh on every call.

### Known pre-existing issue (not changed)
With `AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`, configure fails at `tests/native/CMakeLists.txt` (`google_discover_tests` unknown).

## Stage 02B-2 — Extrude Faces + Inset Faces (2026-12-28)

Host native build only; Android NDK/Gradle and device behavior are not verified.

### Layout
- `InsetExtrudeOps.hpp` / `src/ops/InsetExtrudeOps.cpp`: `ModelingOps::{extrudeFaces, insetFaces}`.
- `tests/native/InsetExtrudeOpsTests.cpp`: 15 tests.
- `ModelingOps.cpp`, `MeshCleanupOps.cpp`, `BMesh` and the old test sources are unchanged.
- `tests/native/CMakeLists.txt`: `gtest_discover_tests`; with real dependencies, `GeometryTopologyTests.cpp` is compiled with `-include algorithm -Wno-dangling-else`.

### Behavior worth knowing
- Handles of replaced faces become stale: selected faces (extrude, inset) or the unselected neighbours (outset).
- Caps, walls and rims are wound correctly by construction. No winding repair is run.
- Seam, crease and bevel weight are carried to the rebuilt edges.
- Extrude: closing a standalone sheet against its normals flips the cap and walls instead of the base, so the solid stays outward. A direction parallel to the sheet is rejected.
- Extrude: a whole closed shell in Region mode without a custom direction is rejected (average normal is zero). AlongNormals gives the two shells; an inward offset keeps the duplicate shell's original orientation.
- Inset clamp starts from an analytic edge bound, then backs off by 0.75x up to 8 times. It scales thickness only, not depth. With clamp off, an inset that would reverse an edge is rejected.
- UVs: individual inset interpolates with clamped barycentrics. Region inset and outset extrapolate affinely so planar UVs stay continuous. Weights are always clamped.
- Outset: where the unselected neighbours are (nearly) perpendicular to the selection, the projected miter is undefined, so the offset is computed inside the neighbour faces.
- Region inset with no active boundary (closed shell, or `useBoundary=false` on a whole sheet) applies depth only.

### Deliberately deferred / limits
- Pinched selections (one edge-connected island touching itself at a vertex) are rejected. Outset also rejects two islands touching at a vertex.
- Self-intersection between different faces is not detected (large extrude distance, deep negative depth, wide outset).
- Extrude rejects walls of zero area (a boundary edge parallel to the extrude direction).

### Performance (x86-64 host, -O2, 128x128 grid, all faces)
Extrude region ~85 ms, extrude individual ~310 ms, inset individual ~280 ms, inset region ~140 ms (outset, all but the border ring: ~50 ms). Not measured on a phone.

## Stage 02B-3 — Loop Cut, Bridge Edge Loops, Spin (2026-12-28)

**Host native verification: fallback-dependency mode passed; upstream-dependency mode remains unverified because FetchContent could not resolve GitHub.** Android NDK/Gradle and on-device behavior are not verified.

### Layout
- `LoopCutBridgeSpinOps.hpp` / `src/ops/LoopCutBridgeSpinOps.cpp`: `ModelingOps::{loopCutAndSlide, bridgeEdgeLoops, spinGeometry}`. The new implementation is registered in `engine/engine_geometry/CMakeLists.txt`.
- `tests/native/LoopCutBridgeSpinOpsTests.cpp`: 12 scenario tests from the stage requirements plus one deterministic randomized stress test. Registered in `tests/native/CMakeLists.txt`.
- The six protected legacy operator/test sources were byte-for-byte compared to the Stage 02B-2 archive and are unchanged.
- New implementation/test files include the standard library headers they use. Operators use `BMeshTransaction`; destructive rebuilds use the batch `killFaces`, `killEdges`, and `killVertices` APIs as applicable. No normal-recalculation repair is called.

### Loop Cut
- Walks opposite edges through quad faces from both sides of the seed; rejects non-quad-only, branching/repeated, non-manifold and twisted rings with rollback.
- Supports multiple cut rails with ordered slide parameters and optional bounded normal-based smooth offset. Quad UV layers and weights are interpolated; split rail seam/crease/bevel-weight metadata is carried to generated sub-edges.
- Open-ring terminal non-quad caps are rebuilt with ordered inserted vertices and interpolated loop UVs, avoiding the cap T-junction in the tested pentagonal-prism case.
- Verified cube counts: one cut `V/E/F = 12/20/10`; three cuts `20/36/18`. Open grid boundaries increase by `2 * cuts`; pentagonal prism stays closed with Euler characteristic 2.

### Bridge Edge Loops
- Validates connected simple open paths or closed cycles, disallows shared vertices, interior edges and mixed open/closed loops. Boundary half-edge direction constrains bridge winding.
- Closed equal-count loops use a deterministic best cyclic shift plus twist; unequal closed loops and open paths use monotonic normalized arc-length sampling. Intermediate rings support linear or Hermite-smoothed lofting and interpolate weights/UVs.
- A non-planar zipper quad that cannot be triangulated by the BMesh triangulator is deterministically split along a valid diagonal when one exists; if neither split is valid, the transaction rolls back.
- Tests cover two open cube shells, open ribbons, unequal 4/6-edge boundary loops, and rejection/rollback cases.

### Spin
- Uses Rodrigues rotation, normalized axis, seam reuse for full revolutions and axis-pole handle reuse (including triangle generation around poles). Edge profiles produce lathe surfaces; selected face islands produce partial elbows or standalone full-revolution surfaces.
- Full-360 face-region mode is restricted to a standalone selected island; attached face islands are handled as partial sweeps with the selected source face removed and a terminal cap rebuilt.
- Verified outputs include a closed sphere-like lathe (Euler 2, positive volume close to `4π/3`), a full-revolution torus (Euler 0), an attached 90-degree cube elbow, and a standalone negative-90-degree elbow.

### Verification
- 84 native tests pass in fallback mode: the 71 Stage 02B-2 tests plus 13 Stage 02B-3 tests (12 required scenarios + randomized stress). The 71 legacy test cases and six protected source files remain untouched.
- Fallback strict build: `AETHER_USE_BUNDLED_FALLBACK_DEPS=ON`, `-Wall -Wextra -Werror`; build and all 84 tests pass.
- Fallback sanitizer build: same dependency mode, `-Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer`, with ASan leak detection and UBSan halt-on-error; build and all 84 tests pass, exit code 0.
- Randomized stress uses a fixed seed and executes 24 loop-cut, 12 bridge, and 16 spin cases; all 52 cases preserve their asserted topology/geometry invariants.
- Upstream mode (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`, `-Werror`) was configured, but FetchContent failed before project configuration/build because DNS could not resolve `github.com` while cloning GLM tag `1.0.1`. Consequently GLM 1.0.1 + GoogleTest 1.15.2 compilation and tests are **not verified** in this environment. This is an environment/network blocker, not a passing verification.

### Known limits
- The stage tests verify targeted manifold, winding, Euler, signed-volume, UV and GPU-index invariants, not exhaustive geometric self-intersection for arbitrary imported meshes.
- Bridge operations reject the input cleanly when an extreme twist produces a quad for which neither diagonal yields two valid, consistently oriented triangles.
- Spin full-360 face mode intentionally rejects attached islands; the verified torus path uses a standalone face profile.

## Stage 02B-4 — Surface Knife & Plane Bisect (2026-12-28)

**Stage 02B — Core Modeling Tools: COMPLETE for the host native fallback build.** This completion statement is scoped to the verified GCC 14.2/CMake/Ninja fallback configuration. Android NDK/Gradle and on-device behavior remain unverified. Upstream dependency mode is pending because the sandbox could not resolve GitHub during FetchContent.

### Layout
- `KnifeOps.hpp` / `src/ops/KnifeOps.cpp`: `knifeCutPath` and `bisectFaces`; registered in `engine/engine_geometry/CMakeLists.txt`.
- `tests/native/KnifeOpsTests.cpp`: 12 required scenario tests plus two deterministic randomized stress tests; registered in `tests/native/CMakeLists.txt`.
- The eight protected Stage 02B-3 operator/test files were byte-for-byte compared with the Stage 02B-3 source archive and remain unchanged.
- New implementation and test files include explicit standard-library headers. Both operators use `BMeshTransaction`, batch deletion APIs (`killFaces`, `killEdges`, `killVertices`) where deletion is required, and do not call `recalcNormalsConsistent()`.

### Surface Knife Path
- Accepts vertex, edge-parameter and face-surface hits; performs bounded projection, snapping and consecutive-point deduplication.
- Splits shared edges in a deterministic parameter order and inserts split vertices into adjacent uncut face loops when enabled, preserving UV interpolation and edge seam/crease/bevel-weight attributes.
- Resolves each path segment against a shared face, treats an existing-edge segment as a no-op, and rebuilds affected face cycles with opposite directed use of each cut chord. Face-hit interior weights are interpolated from the face triangulation.
- Verifies target concave-face segments using projected midpoint containment and rejects disconnected/invalid paths or invalid rebuilt topology through transaction rollback.
- Test coverage includes diagonal cuts, bent edge-to-edge paths, multi-face cube cuts, closed cube ring cuts, snapping, adjacent-face splicing, UV/weight/metadata checks, rollback and seeded stress.

### Plane Bisect
- Normalizes and validates the plane, classifies on-plane vertices without creating zero-length split edges, and batches edge splits. Unselected neighboring faces are spliced when enabled; otherwise a required neighbor split is rejected cleanly.
- Finds valid cut chords using the in-plane line direction and midpoint containment, including concave U-shaped faces, then rebuilds the split faces with consistent opposite chord winding.
- Supports keeping both sides, clearing either side, and filling simple disjoint cross-section loops with planar UVs and target-facing cap winding.
- Cap construction rejects branch/open-loop conditions and explicitly rejects nested loops/holes rather than silently producing an incorrect cap.
- Test coverage includes cube midplane and existing-vertex cuts, half-cube clear-and-fill, concave U split, two disjoint torus caps, rollback and seeded stress.

### Verification
- Fallback dependency mode (`AETHER_USE_BUNDLED_FALLBACK_DEPS=ON`) configured and built with GCC 14.2, CMake 3.31.6, Ninja 1.12.1 and `-Wall -Wextra -Werror`; no compiler warnings were emitted.
- Native suite: **98 tests, 0 failures, exit code 0** (84 Stage 02B-3 tests + 12 required Stage 02B-4 scenarios + 2 added randomized stress cases).
- ASan/UBSan build used `-fsanitize=address,undefined -fno-omit-frame-pointer`; all 98 tests passed with `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1` and UBSan `halt_on_error=1`; no sanitizer diagnostics; exit code 0.
- Randomized stress in this stage uses fixed seeds and executes 24 knife cases and 12 bisect cases; all asserted invariants passed.
- Upstream mode (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`, `-Werror`) was attempted. FetchContent failed before configure/build could complete because DNS could not resolve `github.com` while fetching GLM 1.0.1 (`Could not resolve host: github.com`). GLM 1.0.1 + GoogleTest 1.15.2 build/test status is therefore **pending upstream check**, not verified.

### Known limits / remaining checks
- `fillCut` supports simple disjoint cap loops; nested loop/hole containment is deliberately rejected with rollback and a diagnostic.
- Knife chord construction is limited to valid face-local paths whose segments can be resolved to a shared face and whose chord samples remain inside that face; arbitrary self-intersection and pathological imported polygons are not exhaustively covered.
- The stage suite checks topology, winding, manifoldness, Euler characteristic, selected signed volumes, UV/weight finiteness and GPU mesh completeness for the covered fixtures. It is not a proof against all geometric self-intersections in arbitrary meshes.
- Android NDK/Gradle compilation and on-device runtime checks remain pending.

## Stage 02C-1 — Incremental GPU Cache & Exact Predicates (2026-12-28)

### Implemented
- Added `GpuMeshCache` as a per-face staging cache. It keys face records by slot plus generation, and signatures include face degree/order, face normal, every corner vertex handle and position, and all loop UV layers. `sync()` scans the live face list but only calls ear-clipping for added or changed face records; unchanged triangulated chunks are reused. Removed slots and generation reuse are detected.
- `syncMarkedDirty()` is the caller-certified fast path: it requires a ready cache and unchanged `BMesh::topologyRevision()`, validates the supplied handles, and only rebuilds the supplied face chunks. When triangle counts remain stable, it writes those chunks directly into their existing packed ranges and does not repack or traverse the mesh. A topology revision mismatch or stale handle falls back to `sync()`.
- Added `BMesh::topologyRevision()` independently of the broad mutation `revision()`. Structural edits and face-winding reorderings advance it; vertex coordinate/UV-style data edits do not. `BMeshTransaction` snapshots and restores it so rollback cannot leave the fast path incorrectly enabled.
- `GpuMeshCache` output order, positions, normals, and sequential triangle indices match the existing `DirtyMeshCache` full builder. Important existing-builder limitation: `DirtyMeshCache` currently initializes `GPUVertex::uv` to zero and does not consume loop UV layers. The incremental cache mirrors that convention for exact output compatibility; UV layers are included in signatures so UV edits invalidate the affected face, but GPU UV emission remains pending until the canonical full builder defines an active-layer policy.
- Added `exact::detail` error-free expansion primitives: `twoSum`, `twoDiff`, `twoProd` (FMA residual), `growExpansion`, `expansionSum`, `scaleExpansion`, `compressExpansion`, and `expansionSign`. Exact predicate compilation rejects `__FAST_MATH__`; the implementation uses IEEE-754 binary64 operations and no GMP/MPFR dependency.
- Added adaptive-filtered `orient2d` and `orient3d`; uncertain determinants fall back to expansion arithmetic. `orient3d(a,b,c,d)` is explicitly `sign(dot(cross(b-a,c-a),d-a))`: Positive is the +normal side, Negative the -normal side, Zero exact coplanarity for the represented input doubles.
- Added exact-sign 2D point-in-triangle and segment intersection classification, plus triangle/triangle relation classification for disjoint, transversal point/segment, coplanar touch and coplanar area overlap. Triangle intersection coordinates are computed in binary64 after the topological sign classification; relation/symmetry are the robust contract, not bitwise equality of constructed coordinates.

### Verification
- Added `tests/native/CacheAndPredicatesTests.cpp` with 14 new tests covering cube/concave N-gon full-build matching, 32x32 grid incremental updates (4 changed / 1020 reused faces), dirty-face fast path, generation reuse/transaction rollback, empty/invalidate behavior, expansion primitives, near-degenerate 2D/3D orientation, 24 tetrahedron permutations, point/segment predicates, transversal/coplanar triangle relations, and 500 deterministic triangle-pair symmetry/permutation stress cases.
- GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1. Offline fallback Release `-O2` build with `-Wall -Wextra -Werror`: PASS. Native tests: 112, 0 failures, exit code 0.
- Offline fallback Debug build with `-Wall -Wextra -Werror`, AddressSanitizer, UndefinedBehaviorSanitizer and ASan leak detection enabled: PASS. Native tests: 112, 0 failures, no sanitizer diagnostics, exit code 0.
- Upstream dependency mode (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`) was attempted. FetchContent could not resolve `github.com` while cloning GLM 1.0.1; upstream configure/compile is pending network access, not claimed as passed.
- Android NDK/Gradle and device/runtime validation have not been run.

### Scope and correctness limits to carry into Boolean 02C-2/02C-3
- Coplanar triangle relations use exact 2D orientation signs on a dominant-axis projection. Transversal relation classification uses exact plane-side signs and exact predicates for containment, then constructs intersection endpoints with ordinary double interpolation; this is not a full exact-coordinate arrangement kernel.
- Triangle-triangle input is expected to be finite and non-degenerate. Extreme overflow/underflow ranges and non-finite coordinates are not normalized by this stage.
- `syncMarkedDirty()` trusts the caller's dirty-face set for non-topological data edits. Callers must include every face incident to moved vertices and every face whose loop UV/data changed. Use `sync()` when that set is not authoritative.
- Stage 02C-1 establishes the cache and predicate foundation only. No Boolean mesh arrangement, exact intersection-vertex construction, coplanar polygon clipping, or Boolean classification is claimed complete.

## Stage 02C-2 / 02C-2B — Exact Boolean Arrangement (2026-12-29)

Status: **complete** for closed, manifold, non-self-intersecting inputs within the tested domain. It supersedes the 02C-2 fail-closed state and the 02C-1 note that no arrangement is claimed. Boolean inside/outside classification (02C-3) is not started.

### Implemented (BooleanArrangement.cpp)
- Phase 4: every new exact vertex is attached to every source triangle (A and B) that contains it. This single rule covers original-edge, coplanar and transversal propagation. Constraints are split at vertices and proper crossings until a pass creates no vertex (limit 32 passes).
- Phase 5: exact incremental insertion, Anglada strip-march cavity recovery with collinear-safe ear clipping, canonical diagonal flips on triangles with a coplanar partner, source winding restored, barycentric UV/weight interpolation.
- Phase 6: mesh A is triangulated first and its sub-triangle edges are imposed on coplanar B triangles, so overlap regions match 1-to-1 by construction (limit 4 rounds).
- Audit: T-junctions, half-edge balance (open inputs may keep boundary edges along their own boundary), parent orientation and containment, intersection edges present in both meshes, area conservation max(1e-6, 1e-6 relative).

### Differences from the 02C-2B instruction
- The instructed flip output [c,d,a],[d,c,b] is clockwise; [c,a,d],[d,b,c] is used.
- One insertion routine handles boundary and interior points, so no boundary-first ordering or original-edge map is needed.
- The cavity is collected by marching the crossed triangle strip, not by cancelling directed edges.
- Phase 6 imposes A edges unconditionally instead of detecting mismatches first.
- Fixed a 02C-2 bug: coplanar edge clipping sorted by the dropped axis, which is constant on axis-aligned planes.
- ExactPoint.hpp/.cpp are unchanged.

### Measured
- [stress] pairs=20 maxBitWidth=163 ms=495 (Release -O2)
- [stress] pairs=20 maxBitWidth=163 ms=28420 (Debug ASan/UBSan)
- Lat/long sphere pairs, Release, one-off harness: 60 / 180 / 364 triangles per mesh built in 32 / 73 / 125 ms; maxBitWidth up to 268.

### Limits
- Self-intersection within one input is neither resolved nor detected.
- Triangle pairs are O(nA*nB) and the point pool is a linear scan; add BVH and hashing before large meshes.
- Android NDK and upstream (non-fallback) dependency builds were not run.

## Stage 02C-3 — Exact Manifold Boolean (2026-12-29)

**Stage 02 — Full BMesh Geometry Kernel: Topology v2 + Bevel + Core Modeling Tools + Per-Face GPU Cache + Exact Manifold Boolean: COMPLETE for the host fallback build.**
This supersedes the earlier "02C-3 is not started" note. It is not a claim about upstream dependencies or Android.

### Implemented (BooleanOps.hpp/.cpp)
- `computeBoolean` (non-destructive) and `applyBooleanInPlace` (transactional) for Union, Difference, Intersection.
- Coplanar triangles resolved by permutation parity; the rest by barrier-edge patches and one exact signed ray crossing per patch (up to 64 directions, then fail).
- Output is triangulated. No call to `recalcNormalsConsistent()`.

### Differences from the 02C-3 instruction
- Float32 output can make distinct exact points identical (inputs such as 0.4/1.4, or rotations). Rejecting those made the required tests 5 and 8 fail, so identical float32 positions are welded, collapsed triangles removed and collinear ones resolved by splitting the neighbour (UVs interpolated). Output therefore has one vertex per unique float32 position, not per exact vertex id. The strict output validation still runs afterwards.
- A vertex-pinch check was added: edge-based validation cannot see two shells meeting at one point.
- BMesh has no named UV layers; layers are matched by index and missing ones zero-filled.
- BMesh is non-copyable and non-movable, so `BooleanResult` is filled in place and cannot be moved or stored by value in a container after creation.

### Known limits
- Arrangement broad phase is still O(n*m) and its point pool is a linear scan.
- Results with edge or vertex pinch contact are rejected, not represented.
- Positions are float32-quantized, including untouched vertices of an in-place target.
- Only the first vertex weight channel survives; a welded vertex averages its corners. Edge crease/seam/bevel weight and face selection are not carried over.
- Self-intersection within one input is neither resolved nor detected.
- Pending: upstream dependency build (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`) and Android NDK/device check.


## Stage 03A — Movable Mesh, BVH Broad-Phase & Scene Foundation (2026-12-29)

**Status: host fallback Release and sanitizer suites verified — 153/153 tests.** This status is scoped to GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1 and `AETHER_USE_BUNDLED_FALLBACK_DEPS=ON`. Upstream dependency mode and Android NDK/device validation remain unverified in this environment.

### BMesh lifecycle and Boolean result ownership
- `BMesh` is explicitly non-copyable, move-constructible and move-assignable. Move operations transfer the four topology slot pools, live topology pointer arrays, edge map, ID counters, mesh revision and topology revision; stable-address slot allocations remain owned by the destination.
- `SlotPool<T>` now supplies noexcept move construction/assignment so the chunk allocations and generational slot metadata transfer without relocating live topology records.
- `BMesh::clone()` creates an independent deep topology copy, remaps vertex/edge/face/loop pointers and radial/face cycles, and copies vertex weights, edge seam/crease/bevel-weight, face state/revisions, per-loop multi-layer UVs, monotonic IDs and both mesh revision counters. Slot identity/generation is independent in the clone; external handles are not shared between source and clone.
- `BooleanResult` inherits move support through its `BMesh` member and is verified move-constructible and move-assignable.

### Boolean arrangement broad-phase
- Replaced the all-pairs triangle loop with a flat binary AABB BVH over input B. Median partitioning uses the longest centroid axis; leaves contain at most eight triangles.
- Every input triangle bound and BVH node bound uses the conservative double-precision inflation `pad = max(1e-9, maxAbsCoord * 1e-12)`. The pad is not reduced. Each A-triangle query iteratively traverses the BVH; the resulting `(triA, triB)` pairs are sorted before exact arrangement processing to preserve deterministic processing order.
- High-poly test fixture: 300 triangles in A and 300 in B. BVH broad-phase produced **216 candidate pairs** versus **90,000** for the quadratic product (416.7x fewer pairs; 0.24% retained). Arrangement audit and Difference manifold validation pass.

### New `engine/engine_scene` module (`aether_scene`)
- `Transform`: custom `Quat` operations (axis-angle, XYZ Euler, composition, vector rotation and shortest-path SLERP), TRS local matrices, deterministic manual `mat4Mul`, point/vector transforms, transpose and guarded inverse. The implementation does not rely on GLM quaternion/inverse/transpose/operator helpers absent from the offline shim.
- GLM matrix access is adapted at compile time: upstream GLM column/row indexing is used when available; the bundled shim's backing `m[row][column]` representation is used otherwise.
- `Aabb`: point expansion, eight-corner affine transformation and slab ray intersection.
- `Scene`: generational node handles; parent-child hierarchy with cycle rejection; optional world-transform-preserving reparenting; subtree-only dirty propagation; parent-before-child update count; per-mesh `unique_ptr<BMesh>` ownership and per-node `GpuMeshCache`; revision-aware local bounds; world-space AABBs; visibility/selectability-aware world raycasting with Möller–Trumbore triangle tests and original `FaceHandle` return; deterministic nearest hit; additive selection and active-node cleanup; hierarchy audit.
- `destroyNode(recursive=true)` deletes the subtree and clears selection/active handles. `recursive=false` reparents children to the old parent while preserving world transform where representable, and safely falls back to root when the old parent cannot be inverted.

### Tests and verification
- Added 14 focused Stage 03A test cases in `tests/native/SceneGraphTests.cpp`, covering BMesh move/clone attributes and revisions, BooleanResult movability, high-poly BVH reduction, quaternion and matrix correctness, singular inversion, dirty-subtree counts, cycle rejection and keep-world reparent, both destroy modes, transformed bounds, world ray picking and filtering, incremental GPU-cache updates, selection behavior and 200 deterministic hierarchy stress operations.
- Release build: `AETHER_USE_BUNDLED_FALLBACK_DEPS=ON`, `CMAKE_BUILD_TYPE=Release`, `CMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG -Wall -Wextra -Werror"`; build succeeded with no warnings. Full native suite: **153 tests, 0 failures, exit code 0**.
- Debug sanitizer build: `-O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer`; run with `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:strict_string_checks=1` and `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`. See `BUILD_VERIFICATION_Stage03A.txt` and `TEST_RESULTS_Stage03A.txt` for the final run record.
- All pre-existing 139 native tests remain registered and unchanged. Protected operator/test sources and every file under `third_party/offline_shims/` are byte-for-byte compared against `Aether3D-Stage02C3-source.zip`; see the verification record.

### Scope limits
- `BMesh::clone()` is an independent mesh identity: its internal slot handles are not promised to equal handles from the source mesh.
- `Transform` is TRS-only. `setParent(..., keepWorldTransform=true)` rejects a resulting local matrix that cannot be represented as orthogonal rotation plus scale (for example, a shear-producing reparent) rather than silently changing the world transform.
- Upstream GLM / GoogleTest mode (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`) could not be built here because the upstream dependencies are not installed and this execution environment cannot resolve/fetch GitHub dependencies. The shim-compatible fallback mode is the verified configuration.
- Android NDK/Gradle and physical-device profiling have not been run.

## Stage 03B — Non-Destructive Modifier Stack, Scene DAG & Active UV GPU Emission (2026-12-29)

**Status: host fallback Release and Debug ASan/UBSan+LSan full suites verified at 167/167.** Both configurations used GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1 and `AETHER_USE_BUNDLED_FALLBACK_DEPS=ON`. Upstream dependency mode and Android NDK/device validation remain unverified.

### Active UV GPU emission
- `GpuMeshCache` now exposes `setActiveUvLayer(std::optional<uint32_t>)` and `activeUvLayer()`; default remains `std::nullopt`, preserving all-zero GPU UV output for existing callers and Stage 02 cache parity tests.
- Selecting an active layer invalidates the cache so the next `sync()` refreshes emitted UVs. Per triangle corner, UV data is resolved from the face loop associated with that corner vertex; absent/out-of-range or non-finite values safely emit `(0,0)`.
- Active-layer selection is part of cache validity through the explicit invalidation on state changes; face signatures continue to include all stored loop UV data.

### Value-semantic modifier stack
- Added `ModifierStack.hpp/.cpp` with `ModifierEntry` and `std::variant` parameter records for Bevel, Inset, Extrude, Poke, Bisect, Spin and Boolean. Evaluation is declarative and uses no virtual modifier ownership.
- Edge selection supports all manifold edges or a dihedral sharp-angle threshold. Face selection supports all faces or normal-direction filtering. Empty filters are safe no-ops.
- Each operation executes transactionally against a cloned working mesh. A failed modifier records its id/name/diagnostic, leaves the previous working mesh intact, and does not prevent later modifiers from running.
- World-space Boolean clones the operand through `inverseWorld(target) * world(operand)`, rejects singular transforms, transforms all live vertices, reverses face winding for negative determinant/mirrored transforms, recomputes face normals and revisions, then invokes the exact Boolean kernel.
- Scene API now supports add/remove/enable/update/reorder, active UV selection, bake-top and bake-all operations. Bake-all refuses to replace the base mesh when evaluation contains errors.

### Scene dependency DAG and evaluation cache
- Enabled Boolean modifiers introduce operand-to-target dependency edges. Evaluation performs a three-color DFS, evaluates upstream operands first, detects self/2-node/multi-node cycles, records cycle diagnostics and skips the closing cyclic modifier without recursive overflow.
- Base-mesh revision changes, transform/parent changes, dependency output changes, and modifier-stack edits propagate `modifierDirty` through downstream dependents. Transform edits additionally dirty nodes whose own enabled Boolean uses world-space transforms.
- Per-node input stamps include base mesh/topology revisions, stack identity/enabled/type state, operand generations/revisions and relevant world matrices. An unchanged stamp returns a cached result; nodes outside the dirty dependency subgraph remain reusable.
- Bounds, GPU synchronization and scene raycasting now consume `evaluatedMesh(node)` (or the untouched base mesh if no active modifiers exist). This ensures boolean cutouts affect picking and local/world bounds rather than raycasting the original input mesh.

### Stage 03B tests and Release verification
- Added 14 Stage 03B tests in `tests/native/ModifierStackTests.cpp`. Coverage includes active UV switching, non-destructive bevel, stack order, face filtering, live world-space Boolean transform tracking, mirrored operands, three-node dependency caching, cycle detection, stale operands, fail-safe continuation, apply operations, evaluated-mesh raycasting/bounds, active UV GPU emission on evaluated geometry, and deterministic stress.
- Release flags: `-O2 -DNDEBUG -Wall -Wextra -Werror`, bundled offline dependencies. Build succeeded; the full native executable reported **167 tests, 0 failures, EXIT_CODE 0**.
- Debug sanitizer flags: `-O0 -g0 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer`; link flags: `-fsanitize=address,undefined`. The full native executable ran with `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1` and `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`; result **167 tests, 0 failures, EXIT_CODE 0**, with no ASan, UBSan or LSan diagnostics.
- The 153 pre-existing tests and all requested protected sources remain byte-for-byte unchanged against the Stage 03A archive. A 32-file protected-set SHA-256 comparison reported **0 missing, 0 changed**.

## Stage 03C — Undo/Redo, Touch Viewport, Transform Gizmo & Vulkan Render Bridge (2026-12-29)

**Scope:** host-native `engine_scene` implementation, independent of Vulkan headers. The Stage 03C API is intended to be consumed by the Stage 04 renderer and Android UI/input layer. Release and Debug-sanitizer validation are reported in `BUILD_VERIFICATION_Stage03C.txt` and `TEST_RESULTS_Stage03C.txt`; upstream dependency mode and Android/device integration remain separate validation targets.

### Transactional command history
- Added `ISceneCommand` and bounded `CommandHistory` undo/redo stacks, including failure-preserving stack behavior, redo invalidation after a successful new edit, oldest-entry eviction, labels, and merge support.
- Added transform and modifier parameter drag coalescing keyed by a non-zero interaction group plus the affected node / modifier identity. The original `before` snapshot is retained while each merged command updates the final `after` snapshot.
- Added commands for reparenting, adding/removing/reordering/enabling/updating modifiers, applying one/all modifiers, and destructive mesh snapshots. Modifier add/remove undo paths preserve modifier IDs and insertion indices. `CompositeCommand` reverses already-completed steps when a later execute step fails.
- Added narrow `Scene` helpers for replacing a base mesh and restoring a modifier at an exact index or replacing a modifier snapshot. These helpers mark modifier DAG dependents dirty and invalidate GPU staging state as required.

### Touch-first orbit camera
- Added a right-handed orbit camera with a guarded pitch range, distance/FOV/orthographic clamps, perspective and orthographic projection, Vulkan zero-to-one depth, and the optional Vulkan Y clip flip.
- View, projection and view-projection matrices are assembled with the existing `Transform.hpp` matrix helpers and explicit arithmetic. No Vulkan headers or unavailable GLM convenience operations are used.
- Added orbit, pixel-scaled pivot pan, dolly, AABB framing, top-left-origin world-to-screen projection, and perspective/orthographic screen rays. The screen-space Y mapping is paired with the projection Y convention so both clip-Y modes round-trip consistently.

### 3D transform gizmo
- Added World/Local axis bases, screen-constant world radius, pixel hit tolerance, axis-segment / plane-handle testing, and sampled rotation-ring hit testing.
- Drag sessions retain the initial transform and parent inverse; translation deltas are converted from world to parent-local space, rotations use signed axis-plane angles and snap increments, and scale operations clamp near-zero components to avoid singular transforms.
- The gizmo math layer remains renderer-agnostic: it returns transforms and axis identities but does not issue GPU draw calls or mutate the scene itself.

### Vulkan-ready render extraction
- Added `FrustumPlane`, `ViewFrustum`, `RenderDrawItem`, `RenderFramePacket` and extraction options. Frustum planes use Gribb–Hartmann row combinations for Vulkan zero-to-one depth; AABB culling is conservative and keeps invalid bounds/frusta rather than incorrectly rejecting them.
- Render extraction updates world transforms, optionally evaluates dirty modifier nodes, synchronizes per-node GPU staging caches, walks mesh nodes in stable handle-index order, and emits model / inverse-transpose normal matrices, selection flags, modifier errors, bounds, GPU mesh references and stable content/UV upload keys.
- `geometry::GPUMesh` is a source-level alias of the existing `GPUIndexedMesh` staging payload. The returned pointer refers to the node-owned cache payload and remains valid until that node's cache is resynchronized or the node is destroyed.

### Stage 03C tests and source protection
- Added `tests/native/ViewportAndUndoTests.cpp` with 15 new test cases covering command coalescing and modifier lifecycle, apply/snapshot undo, composite rollback and history limits, orbit/pan/zoom/framing, all camera projection/clip-Y combinations, screen picking, gizmo hit/drag behavior, render extraction/culling/upload keys/error flags, and an end-to-end 50-iteration viewport/edit/render stress loop.
- The only existing files modified in this stage are the explicitly permitted `SceneGraph.hpp`, `SceneGraph.cpp`, `engine_scene/CMakeLists.txt` and `tests/native/CMakeLists.txt`. A full SHA-256 comparison against `Aether3D-Stage03B-source.zip` found no missing original files and no changed original files outside that four-file allowlist. In particular, the Stage 03B geometry implementation, transform/modifier foundations, all pre-existing native tests and all offline shims remain unchanged.

### Stage 03 completion boundary and Stage 04 readiness
- With the host fallback Release and Debug sanitizer runs recorded as passing, **Stage 03 — Scene Graph, Non-Destructive Modifier DAG, Undo/Redo, Orbit Camera, Transform Gizmo & Vulkan Render Bridge is COMPLETE for host-native offline validation**.
- Stage 04 can consume `RenderFramePacket` without depending on `engine_scene` to include Vulkan headers. The Vulkan backend owns descriptor/pipeline creation, render passes, synchronization, swapchain resources, GPU upload allocation and draw submission; the bridge only provides deterministic scene/camera data and CPU-side mesh staging references.
- Android NDK/Gradle compilation, device touch calibration, actual Vulkan upload/retirement synchronization, GPU visual parity, and upstream GLM/GoogleTest mode are not claimed as verified by this stage.

### Known limits
- GPU upload keys are CPU-side content revision tokens, not synchronization primitives or Vulkan resource handles. Stage 04 must still handle staging-buffer lifetime, GPU fences, device loss and descriptor/resource retirement.
- `CompositeCommand` provides ordered rollback for the supplied command steps; callers should keep composite steps deterministic and avoid external side effects that cannot be undone.
- The gizmo returns local `Transform` values; under arbitrary shear-producing parent transforms, a decomposed TRS cannot represent every possible world-space scale operation exactly. The current scene hierarchy stores TRS, not general affine transforms.
- The tests validate the implemented host-side paths and stress fixtures, not exhaustive arbitrary mesh, input-device, Android lifecycle or real-GPU behavior.

## Stage 04A — Primitive Factory, Viewport Overlays & Touch-First Editor Session (2026-12-29)

### New host-native editor module
- Added `engine/engine_editor` as the `aether_editor` static library. It links `engine_core`, `engine_ui`, `engine_geometry` and `aether_scene`; it has no Vulkan header or Vulkan link dependency and is intended to remain buildable in host-native offline mode.
- `PrimitiveFactory` creates Cube, Box, Plane, Cylinder, UV Sphere, Cone and Torus meshes. Face-loop UV coordinates are emitted per face in the normalized unit square. Closed primitives use explicit outward face winding; Plane lies on `y=0` with `+Y` normals and the subdivision count is clamped to `[1,64]`.
- `ViewportOverlayBuilder` emits renderer-neutral line and triangle arrays suitable for VBO/IBO staging. It builds world axes, selected evaluated-mesh wireframes with seam/crease colors, transform gizmo handles for translate/rotate/scale, and edit-mode vertex/edge/triangulated-face highlights.
- `EditModeSelection` stores sorted, duplicate-free vertex/edge/face handles, clears on target-node changes, prunes stale generations, computes world centroids, and supports screen-space vertex, edge and face picking.
- `EditorSession` owns Scene, OrbitCamera, TransformGizmo, CommandHistory, edit selection, HUD hit rectangles, the TouchInput adapter and ThumbZone placement. It provides primitive spawning, undoable transform/parent/modifier operations, snapshot-based edit operations, tap selection, orbit, two-finger pan/dolly, HUD capture, gizmo drag coalescing, and a combined `ViewportRenderPacket`.
- Edit-mode gizmo translation previews from an immutable starting mesh clone and commits one `EditMeshSnapshotCommand` on pointer-up; interruption cancels the preview. Object-mode transform changes use a shared non-zero merge group so a continuous drag is one undo item.

### Stage 04A integration boundary
- `ViewportRenderPacket` carries the existing `scene::RenderFramePacket`, `OverlayDrawList`, grid parameters and a HUD snapshot. Overlay vertex payloads contain only position and color; line pairs and indexed triangle data are independent from Vulkan objects.
- The module does not include `<vulkan/vulkan.h>`. Stage 04B remains responsible for Vulkan buffer allocation, staging lifetime, descriptor/pipeline configuration, swapchain synchronization, render submission, and Android NDK/device integration.
- The editor consumes existing `scene::Scene`, camera and command-history APIs and the actual `ThumbZone` placement helper. No existing engine source/header/test or offline shim is intentionally changed in this stage; only the engine/test CMake entry points and this architecture document are adjusted.

### Stage 04A tests, protected-source audit & verification
- Added 16 focused host-native regression cases in `tests/native/EditorSessionTests.cpp`, bringing the full suite to **198 tests** (182 pre-existing + 16 Stage 04A). Coverage includes primitive manifold/UV invariants and exact booleans, evaluated-mesh overlays, all gizmo tools, HUD touch capture, tap/orbit/pan/pinch routing, single-step transform/edit undo, edit picking/modeling, render packet assembly, and a 50-step mobile editor stress scenario.
- Offline fallback Release (`-O2 -DNDEBUG -Wall -Wextra -Werror`) builds cleanly and reports **198 tests, 0 failures, EXIT_CODE 0**.
- Offline fallback Debug (`-O0 -g0 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer`, sanitizer link flags enabled) builds cleanly. The full suite with `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:strict_string_checks=1` and `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1` reports **198 tests, 0 failures, EXIT_CODE 0**, with no ASan, UBSan or LSan diagnostics.
- SHA-256 audit against `Aether3D-Stage03C-source.zip`: all **138** original regular files are present; **135** remain byte-for-byte identical and exactly the 3 permitted existing files differ (`engine/CMakeLists.txt`, `tests/native/CMakeLists.txt`, `ARCHITECTURE_STATE.md`). There are **0 missing original files** and **0 unexpected changes**. All pre-existing engine C++/headers, tests, app assets, shaders and offline shims remain unchanged.
- Detailed commands and outcomes are recorded in `BUILD_VERIFICATION_Stage04A.txt`; the complete per-test Release and Debug logs are recorded in `TEST_RESULTS_Stage04A.txt`.
- Validation scope is host-native with bundled offline fallback dependencies. Android NDK/device integration, upstream dependency mode, actual Vulkan rendering/upload and Stage 04B GPU synchronization are not claimed as verified here.

## Stage 04B — Portable Viewport Renderer, Vulkan Backend & Android Wiring (2026-12-29)

### Implemented in source
- `engine/engine_vulkan` is always added by the engine build. `aether_render_core` is a Vulkan-header-free host target; `aether_vulkan` is conditional on Android or a discovered Vulkan SDK.
- `RenderTypes.hpp` defines generation-safe `MeshSlotId`, render pipeline/draw flags, std140-aligned frame and per-draw UBO records, push-constant records capped at 128 bytes, render statistics, and compile-time vertex/uniform layout contracts. `MeshDrawUniforms` is a 160-byte per-draw UBO; the 96-byte mesh push record is not used to carry both model and normal matrices.
- `ViewportRenderer` extracts frame uniforms, synchronizes per-node GPU mesh slots using scene upload keys, retires stale slots, accounts mesh/overlay bytes, and emits deterministic opaque, grid, depth-line, x-ray-triangle and x-ray-line passes. `releaseAll()` clears mesh and overlay allocations while retaining editor/session state.
- `RecordingRenderBackend` is the host-side spy/validator for frame balance, active pipeline, slot lifetime, finite numeric input, overlay indices and live byte accounting.
- `EditorAppController` owns `EditorSession` and renderer state, initializes a UV-enabled default cube, routes the requested UI actions to undoable editor commands, and preserves the session across surface loss/recreation.
- Six GLSL stages define Workbench, grid and overlay interfaces. The Vulkan backend source owns depth-enabled swapchain framebuffers, mesh and overlay VMA buffers, frame/per-draw UBOs, descriptors, five graphics pipelines and explicit shutdown. The host CMake deliberately excludes this API target when no Vulkan SDK is found.
- Android JNI and Kotlin now connect a `SurfaceView`, Choreographer frame loop, multi-pointer forwarding, HUD hit rectangles and UI actions to the controller/backend lifecycle.

### Verification boundary
- Host-native Release (`-O2 -DNDEBUG -Wall -Wextra -Werror`) build passed; the complete native suite reports **212 tests, 0 failures, EXIT_CODE 0**.
- Host-native Debug (`CMAKE_BUILD_TYPE=Debug`, `-O1 -g0 -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer`) build passed; the complete suite ran with ASan leak detection (`detect_leaks=1`) and UBSan halt-on-error and reports **212 tests, 0 failures, EXIT_CODE 0**, with no sanitizer diagnostics.
- SHA-256 comparison against Stage 04A found **150 original files, 0 missing, 15 permitted original changes, and 85 protected files unchanged byte-for-byte**. The 13 new source files match the Stage 04B new-file list.
- This environment has GCC 14.2.0, CMake 3.31.6 and Ninja 1.12.1. The Vulkan SDK, `glslc`, `glslangValidator`, Android SDK/NDK, `adb` and standalone `gradle` executables are not available. Therefore the concrete `aether_vulkan` target, SPIR-V compilation, Android Gradle/NDK compilation, Vulkan validation-layer checks and physical Adreno/Mali rendering remain unverified here.
- See `BUILD_VERIFICATION_Stage04B.txt` and `TEST_RESULTS_Stage04B.txt` for exact commands, outcomes and the complete per-test output. A host recording-backend pass is not proof of device-side Vulkan correctness.


## Stage 04C — Native project, OBJ and glTF 2.0 I/O (2026-12-29)

### Implemented in source
- Added `engine/engine_io` and the `aether_io` static library. Its public headers contain no Vulkan API dependency; it links the geometry, scene and editor layers.
- `BinaryStream` provides explicit little-endian integer/float/vector/quaternion encoding, bounded strings and reads, 4-byte padding, and IEEE CRC32.
- `.aeth` version 1 uses the fixed 24-byte header (`AETH3D\0\0`, version, flags, payload size and payload CRC32). Scene nodes are serialized deterministically by live handle index, with remapped parent IDs, TRS, visibility/selection/active state, camera state, base mesh vertices/weights, face winding, per-loop UV coordinates, face selection, edge seam/crease/bevel weight, active UV index and all seven modifier parameter variants. Boolean operand references are remapped through serialized node IDs. Deserialization validates header, CRC, bounds, counts, parent cycles and BMesh topology before it begins committing a temporary validated scene into the destination.
- The source `BMesh` model stores UV coordinates per loop in a vector; it does not store UV layer names or a separate UV layer metadata collection. `.aeth` preserves each loop's UV vector and its layer count, but layer names cannot be serialized because they do not exist in the Stage 04B runtime model.
- OBJ export preserves N-gon face records and handles global offsets across scene objects. Import handles `o`/`g`, CRLF/LF, positive and negative indices, the common face-token forms, and per-corner UVs; malformed indices and non-finite numeric values are rejected.
- GLB export writes a glTF 2.0 binary container with aligned JSON/BIN chunks, node TRS/children, triangulated mesh accessors (`POSITION`, `NORMAL`, `TEXCOORD_0`, `INDICES`), POSITION bounds and a default PBR material. The standalone validator checks the GLB header/chunks, strict JSON syntax, required glTF structure, bufferView/accessor ranges and finite POSITION payload values.
- `ProjectIoService` adds filesystem save/load, OBJ import/export and validated GLB output. A failed read, parse, CRC or topology check returns before replacing the active editor scene; a successful load clears command history and edit-mode selection.
- Added `BUILD_ANDROID_AND_UPSTREAM.md` with concrete `glslc`, SPIR-V, upstream GLM/GoogleTest, Gradle/NDK/APK and Adreno/Mali smoke-test instructions.

### Stage 04C verification status

The Stage 04C source implementation is integrated. Both requested offline host gates now pass: Release (`-O2`) and Debug with ASan/UBSan plus leak detection. **Stage 04 is COMPLETE for host-offline verification.** This status does not claim upstream dependency, Android APK, SPIR-V or physical GPU verification; those remain explicitly external.

| Verification target | Status | Evidence / boundary |
|---|---|---|
| Host offline Release, bundled fallback | **PASS — 228/228** | GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1; effective `-O2 -DNDEBUG -Wall -Wextra -Werror`; build and full test process exit 0. |
| Host Debug ASan/UBSan + LSan, full 228 tests | **PASS — 228/228** | GCC 14.2.0, CMake 3.31.6, Ninja 1.12.1; `-O1 -g0 -Wall -Wextra -Werror -fsanitize=address,undefined`; `ASAN_OPTIONS=detect_leaks=1:halt_on_error=1:strict_string_checks=1`; `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`; build and test exit 0, no sanitizer diagnostics. |
| Upstream GLM + GoogleTest (`AETHER_USE_BUNDLED_FALLBACK_DEPS=OFF`) | **NOT RUN** | Requires upstream dependency fetch/network; procedure is in `BUILD_ANDROID_AND_UPSTREAM.md`. |
| Six GLSL shaders to SPIR-V | **NOT RUN** | `glslc` and `spirv-val` are unavailable in this host. |
| Android APK via Gradle/NDK + `adb` install | **NOT RUN** | Android SDK/NDK, `gradle`, `adb` and supplied Gradle wrapper are unavailable here. The guide records how to generate a local wrapper. |
| Physical Adreno and Mali smoke tests | **NOT RUN** | No physical Android GPU device is attached; see checklist in `BUILD_ANDROID_AND_UPSTREAM.md`. |

SHA-256 audit against `Aether3D-Stage04B-source.zip`: all **165** original files are present; **162** remain byte-for-byte identical and exactly the **3** permitted originals differ (`engine/CMakeLists.txt`, `tests/native/CMakeLists.txt`, `ARCHITECTURE_STATE.md`). There are **0** missing originals and **0** unexpected original-file modifications. The root `README.md` is unchanged. Added files: 13 Stage 04C implementation/build-guide files plus the 2 requested verification records (15 new files total).

The host Release and Debug passes validate native project serialization, OBJ/GLB codecs, GLB structural checks, filesystem I/O and portable render-core integration under both requested build configurations. They are not evidence that real Android Vulkan drivers render exported scenes correctly. See `BUILD_VERIFICATION_Stage04C.txt` and `TEST_RESULTS_Stage04C.txt` for commands, the full Release and Debug test logs and the verification record.

## Stage 04D — Android NDK / Vulkan / SPIR-V / Cloud Build Preparation (2026-12-29)

- Added `scripts/compile_shaders.sh` to locate NDK `glslc` and compile the six GLSL 450 shaders for Vulkan 1.1 into Android APK assets. `app/build.gradle.kts` makes this a `preBuild` prerequisite; the Android runtime loads the SPIR-V directly from APK assets using `AAssetManager` retained through a JNI global reference.
- Aligned Android Gradle configuration to JDK 17 / Gradle 8.7 / AGP 8.5.2 / Kotlin 1.9.24, compile/target SDK 34, minimum API 26, NDK 27.2.12479018, CMake 3.28.3, and `arm64-v8a` only. The Android framework Activity does not require AndroidX dependencies.
- Added `.github/workflows/android-ndk-verify.yml` with independent upstream host-test and Android NDK/SPIR-V/Gradle APK jobs, plus APK and diagnostic artifact upload. Added `UPLOAD_FROM_HP_GUIDE.md` for Codespaces/Termux upload and APK retrieval.
- Static shader interface/vertex layout/descriptor/UBO/push-constant mapping and JNI/library-name pairing were audited. The Android fallback CMake mode now fetches VMA 3.1.0 because the host offline shim set intentionally does not provide the Vulkan allocator header.
- Swapchain fence reset was moved to the final command-buffer-recorded / pre-submit point; command-buffer reset errors are checked, and failed submit recovery replaces synchronization objects rather than leaving a reset fence for a later infinite wait.
- Protected Stage 01–04C source integrity: 107/107 files remain SHA-256 identical to the Stage 04C archive. Seventeen changed original files are within the Stage04D allowed edit list.

### Stage 04D verification boundary

- YAML workflow, shader shell syntax, Android manifest XML, JNI names/library name, shader stage interfaces, vertex formats/offsets, descriptor bindings, push-constant size limits, and protected-file hashes passed static checks.
- The Stage04D Release CMake configure passed, but the full host build was stopped by the execution time limit before linking; neither the 228-test Release run nor the Debug ASan/UBSan+LSan run was completed again in Stage04D.
- This sandbox has no Android SDK/NDK, `glslc`, Gradle, or `adb`, and DNS resolution to GitHub/Google failed. Therefore SPIR-V compilation, Android cross-compilation, Gradle APK packaging, and physical-device Vulkan execution remain NOT RUN. No APK build or Vulkan runtime success is claimed.
- Stage 04D is a static-audited cloud-build source package, not a fully verified APK release. Final acceptance requires the GitHub Actions workflow to pass its host test job and Android build job, followed by device smoke testing. See `BUILD_VERIFICATION_Stage04D.txt` and `TEST_RESULTS_Stage04D.txt`.
