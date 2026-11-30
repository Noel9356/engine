# ui configuration

The ui module reads its keys from the `[ui]` section. Defaults ship in `config.toml`; the application config or a profile may override any of them.

`module.toml` mirrors the keys under `config_keys`, and the kernel feeds that list into its unknown-key validation.

The keys are read once in `construct()` (source/ui_configuration.cpp, `readUiModuleConfiguration()`). The module does not subscribe to the kernel `ConfigurationReloadedEvent`.

Context creation freezes the resolved values into each `UiContextRecord`, so a live reload would only affect contexts created afterwards. The host can already override most fields per-context via `UiContextDescription`. There is no reload path to consider and no clamping to describe.

| Key | Type | Valid range | Default | Effect |
| --- | --- | --- | --- | --- |
| `ui.save_window_layout` | boolean | `true` / `false` | `false` | Controls ImGui's ini-backed window-layout persistence. `false` (default) disables it (`io.IniFilename = nullptr`): no `imgui.ini` is loaded or written, so startups are deterministic and the frame path contains no file I/O. `true` restores stock ImGui behaviour: the layout is written from inside `NewFrame` roughly every 5 seconds after a layout change - synchronous file I/O in the frame path that shows up as a frame-time spike. Enable it only when overlay layout persistence matters more than the occasional hitch. |
| `ui.ini_filename` | string | any path | `""` (empty) | When `save_window_layout` is true, sets the default ini path used by every context that did not override it through `UiContextDescription::iniFilename`. An empty value falls back to ImGui's built-in `"imgui.ini"`. The string is copied into each `UiContextRecord` so the configuration store may be reloaded without invalidating outstanding contexts. |
| `ui.default_style` | string | `dark` / `light` / `classic` | `dark` | Initial colour theme applied to a new context created without a description; a `UiContextDescription` passed to `createContext` pins its own `initialStyle`. Maps to ImGui's `StyleColorsDark` / `StyleColorsLight` / `StyleColorsClassic`. Unknown values are logged to stderr and fall back to `dark`. |
| `ui.default_font_size` | floating | non-negative finite | `0.0` | Pixel size for the built-in default font added to a new context created without a description; a `UiContextDescription` passed to `createContext` pins its own `defaultFontSize`. `0.0` keeps ImGui's built-in default (13 px). Non-finite or negative values are logged to stderr and fall back to `0.0`. |
| `ui.global_scale` | floating | positive finite | `1.0` | Style scale and font global scale applied to a new context created without a description (the description's `globalScale` wins when one is passed). Scales every style size ImGui exposes plus the default font, so a host can size its overlay once for HiDPI displays. |
| `ui.keyboard_navigation` | boolean | `true` / `false` | `true` | Enables `ImGuiConfigFlags_NavEnableKeyboard` for a new context created without a description; a description's `keyboardNavigation` wins when one is passed. |
| `ui.gamepad_navigation` | boolean | `true` / `false` | `false` | Enables `ImGuiConfigFlags_NavEnableGamepad` (and ImGui's `HasGamepad` backend flag) for a new context created without a description; a description's `gamepadNavigation` wins when one is passed. Gamepad navigation additionally needs gamepad events forwarded through the input sink. |
| `ui.reserve_vertices` | integer | 1 - 1000000000 | `4096` | Draw-data vertex buffer pre-reservation for new contexts; fills a `UiContextDescription` whose `reserveVertices` is 0. Larger values remove the first reallocation on busy frames at the cost of memory per context. |
| `ui.reserve_indices` | integer | 1 - 1000000000 | `8192` | Draw-data index buffer pre-reservation; fills a description whose `reserveIndices` is 0. |
| `ui.reserve_commands` | integer | 1 - 1000000000 | `256` | Draw-data command list pre-reservation; fills a description whose `reserveCommands` is 0. |
| `ui.maximum_vertices` | integer | 1 - 1000000000 | `1048576` | Hard cap on one frame's vertex count; `endFrame` fails with `UiError::CapacityExceeded` (and clears the draw data) when a frame exceeds it. Fills a description whose `maximumVertices` is 0. |
| `ui.maximum_indices` | integer | 1 - 1000000000 | `2097152` | Hard cap on one frame's index count, as `maximum_vertices`. |
| `ui.maximum_commands` | integer | 1 - 1000000000 | `65536` | Hard cap on one frame's draw-command count, as `maximum_vertices`. |

## Defaults versus per-context values

Five keys style contexts created with a null description; the six capacity keys instead fill a description's zero-valued fields.

`default_style`, `default_font_size`, `global_scale`, `keyboard_navigation`, and `gamepad_navigation` describe contexts created with a null `UiContextDescription`. An explicit description pins its own values and ignores these.

The six draw-data capacities are different: they fill a description's zero-valued fields (the ABI's "unset" encoding for counts), so a host can leave them at zero and tune memory use for every context from the config file, while a description can still pin smaller or larger values per context.

After the fallbacks the resolved description is validated as a whole (`globalScale > 0`, `defaultFontSize >= 0`, each reserve at most its maximum). An invalid combination fails `createContext` with `UiError::InvalidDescription`.

## Keys that are not configuration

Everything else the ui module does is configured through the capability API rather than the config file, per host and per context:

- `UiContextDescription` (passed at `createContext`): UI scale, navigation flags, the draw-data reserves and maximums (vertex/index/command counts) that bound one frame's draw data, per-context ini filename override, default font size override, and the initial colour theme override.
- `UiFrameDescription` (passed at every `beginFrame`): display size, framebuffer scale, and delta time.

This keeps per-context memory use host-configurable instead of imposed by one global hardware profile; see [overview.md](overview.md) for the capability calls.
