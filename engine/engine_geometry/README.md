# engine_geometry — Stage 02 increment

This module currently provides a foundational radial-edge topology kernel, N-gon ear clipping, revision-aware full-mesh cache invalidation, a triangle BVH, and basic face extrusion.

It is **not** yet a Blender-equivalent BMesh or complete modeling/sculpt/UV system. See `ARCHITECTURE_STATE.md` at the repository root for the exact implemented and deferred feature list.

## Key invariants
- All topology pointers are stable until the owning `BMesh` is destroyed.
- A face loop is circular and has exactly `BMFace::degree` elements.
- Each edge owns a circular radial loop cycle with `radialCount` entries.
- UVs are stored per loop to permit seams.
- A mesh revision changes on topology or coordinate edits.
- `validate(true)` currently means every edge has radial valence exactly two; it is not a proof of globally consistent orientation or geometric validity.
