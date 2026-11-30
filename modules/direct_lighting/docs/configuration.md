# direct_lighting configuration

All keys live in the `[direct_lighting]` section. Defaults ship in `config.toml`; the application config (or a profile) may override them.

The `config_keys` list in `module.toml` documents the section's keys. The kernel feeds them into its unknown-key validation, so keys the module recognizes are not reported as unknown.

Every value is read once in `construct()`; the module does not follow configuration reloads. Keys are listed alphabetically; the budget keys live in the `[direct_lighting.budgets]` sub-table.

| Key | Type | Valid range (validated in `construct()`) | Default (`config.toml`) | Effect |
| --- | --- | --- | --- | --- |
| `direct_lighting.max_lights` | integer | `>= 0` (negative values are ignored); values above 32 are clamped to `maxDirectLights` = 32 | `0` | Legacy explicit cap on both registry creation and `resolveProfile`. `0` uses the separate registry capacity and the automatic device budget. |
| `direct_lighting.maximum_registered_lights` | integer | 1 - 65536 | `256` | Maximum number of light descriptions retained by the module. The registry uses dynamically sized storage and O(1) handle lookup; renderers still clamp each draw to the shader/device budget. |
| `direct_lighting.budgets.base_lights` | integer | 0 - 32 | `8` | Automatic budget of `resolveProfile` for non-Vulkan devices and unknown Vulkan device classes (the fallback when no class-specific budget applies). `0` disables the class. |
| `direct_lighting.budgets.vulkan_discrete_gpu_lights` | integer | 0 - 32 | `32` | Automatic budget for Vulkan discrete GPUs. |
| `direct_lighting.budgets.vulkan_integrated_gpu_lights` | integer | 0 - 32 | `24` | Automatic budget for Vulkan integrated GPUs. |
| `direct_lighting.budgets.vulkan_virtual_gpu_lights` | integer | 0 - 32 | `16` | Automatic budget for Vulkan virtual GPUs. |
| `direct_lighting.budgets.no_compute_shader_lights` | integer | 0 - 32 | `16` | Ceiling a Vulkan device without compute shaders resolves to at most: the renderer's light loop falls back to per-draw uniform updates on such devices, so the automatic budget stays small enough to keep that fallback frame-cheap. |

## Out-of-range and invalid values

This section says what happens when a value fails validation.

A negative `max_lights` is ignored; a value above 32 is clamped to 32. An invalid `maximum_registered_lights` is ignored and leaves the default capacity of 256 active.

There is no warning message from the module itself for out-of-range values.

## How the two keys interact

This section explains how `max_lights` and `maximum_registered_lights` divide their duties, and why the version-based copy makes the registry capacity free for consumers.

The renderer-facing `maxDirectLights` constant remains 32 because the current shader/uniform layout has 32 slots. `maximum_registered_lights` controls the CPU-side registry and snapshot independently: the registry keeps the full set of declared lights (enabled or not), while `copyLights` hands renderers only the active ones, priority-sorted, truncated to their per-draw budget.

An explicit non-zero `max_lights` retains the older behavior by additionally limiting registry creation and the automatic device budget in `resolveProfile`. Leave it at `0` to use the larger registry capacity and the per-device `[direct_lighting.budgets]` keys (capped by the uniform-buffer range and by `maxDirectLights`).

The snapshot copy protocol is version-based: renderers poll `copyLights(nullptr, 0, &version)` each frame and only copy when the version moved, so raising the registry capacity has no per-frame cost for consumers. See [overview.md](overview.md) for the registry/snapshot split and the exact budget formula.
