# Offline host-build shims

These headers are selected only with `-DAETHER_USE_BUNDLED_FALLBACK_DEPS=ON`.
They provide the GLM operations and test macros currently used by this repository so the host geometry/input/UI targets can be compiled in a disconnected sandbox.

They are deliberately not full GLM or GoogleTest implementations and are not suitable for production, rendering correctness, ABI compatibility, or Android release builds. Production remains on upstream GLM 1.0.1 and GoogleTest 1.15.2 (tests), with VMA 3.1.0 for Android.
