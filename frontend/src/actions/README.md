# Parallax3D Action Layer

This folder is the integration boundary for the replacement UI.

New UI screens should call stable action IDs through `runAction()` instead of
embedding endpoint details or relying on visible button text.

Naming convention:

- Capability/action IDs are lowercase snake_case.
- IDs describe user intent or product capability, not engine internals.
- UI labels may change without changing action IDs.

Primary files:

- `types.ts`: action IDs, parameter contracts, result contracts, capability metadata types.
- `registry.ts`: capability registry, backend endpoint mapping, backend service mapping, and action dispatch.

Full pipeline wrapper:

- `run_processing_pipeline` invokes the existing ODM/OpenSfM/OpenMVS processing pipeline through `/api/start`.
- Product-specific outputs such as DSM, DTM, dense cloud, mesh, orthophoto, and report are currently produced by this full pipeline, not by independent product endpoints.

Unavailable capability policy:

- Do not add mock actions.
- If a future screen needs a capability that has no backend implementation, add it only as `not_implemented` metadata or report it as unsupported until a real backend service exists.
