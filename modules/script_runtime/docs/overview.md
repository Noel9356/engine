# script_runtime module

script_runtime gives the engine an embedded scripting layer: sandboxed Lua 5.5 runtimes for plugins, plus the hosting machinery the kernel uses to run `type = "script"` plugins.

It is the module that makes the Lua bridge real — native code calls into Lua, Lua calls back into native code, and engine events reach script callbacks.

## Capability surface

The module provides the `script_runtime` capability (ABI 3, see `include/engine/script_runtime/capabilities.hpp`); the table lists every entry and the paragraphs after it explain the error convention.

All calls take the runtime handle first; handles are never reused and `0` (`invalidScriptRuntime`) means "none".

| Function | Purpose |
| --- | --- |
| `createRuntime(description, outError)` | Creates a sandboxed runtime. `nullptr` uses the module defaults from `[script_runtime]` configuration. |
| `destroyRuntime(handle)` | Destroys the runtime and its Lua state. |
| `runtimeInfo(handle, outInfo)` | Memory usage and active limits, for dashboards. |
| `executeString(handle, source, chunkName, ...)` | Compiles and runs a source buffer (`"t"` text chunks only). |
| `executeFile(handle, path, ...)` | Reads a file (size-checked against the script size limit) and runs it; the file's name becomes the Lua chunk name so error messages stay free of host paths. |
| `callFunction(handle, name, ...)` | Calls a global function with no arguments. |
| `registerNativeFunction(handle, name, fn, userData)` | Exposes a C++ function to the script as a global; dotted names create nested tables (for example, `audio.create_engine` becomes `audio.create_engine`). |
| `setGlobalNumber/String`, `getGlobalNumber/String` | Primitive global exchange. |
| `collectGarbage(handle)` | Forces a full Lua GC cycle. |
| `hostedRuntime(pluginId)` | Handle of the runtime hosting a kernel script plugin (v2). |
| `registerRuntimeInitializer(fn, userData)` | Installs a module-owned bridge into every existing runtime and every runtime created later (v3). |
| `unregisterRuntimeInitializer(handle)` | Stops applying that initializer to runtimes created later. Existing native functions remain registered until their runtime is destroyed. |

**Error convention (important):** for `executeString`, `executeFile`, and `callFunction` the boolean return only reports usage problems (bad handle, bad argument, non-function global) or a truncated error text. Compilation and runtime failures are reported by setting the `ScriptError` out-parameter and filling `errorText`; with a large enough buffer the boolean return is `true` even for a failed script.

Callers that need to detect script failures must check the `ScriptError` out-parameter.

The error code is determined by a tagged category set inside the sandbox (the custom allocator tags memory-limit failures, the instruction hook tags instruction-limit failures) rather than by parsing Lua's message text, so a script that calls `error("memory")` no longer trips a false `MemoryLimitExceeded`.

## Native bridge value helpers

Two shared headers give module-owned bridges a common path for arguments and results.

`include/engine/script_runtime/bridge_registration.hpp` provides the shared registration path for module-owned native functions: a bridge declares its functions as a table of `bridge::NamedFunction` entries (global function name plus callback) and installs the whole table on a runtime with one `bridge::registerNamedFunctions` call from its runtime initializer.

`include/engine/script_runtime/native_values.hpp` provides shared C++ helpers for module-owned native functions. `number`, `uint32Value`, `int32Value`, and `floatValue` validate numeric types, finiteness, integral ranges, and float representability. `boolean` and `stringValue` validate primitive arguments, and `optionalBoolean` and the fallback/required parameters on numeric conversions implement explicit optional-argument defaults. String views and pointers remain borrowed for the duration of the native call and must not be retained. `resultNumber`, `resultBoolean`, `resultString`, and `resultNil` initialize result slots before writing their value.

These helpers do not alter the `ScriptRuntimeCapability` ABI or the native-function calling convention. Domain-specific enum parsing, argument-count checks, capability calls, and error mapping remain in the owning module's bridge.

## Optional module bridges

Modules that install Lua APIs follow the registration pattern below.

Modules that install Lua APIs can use `canRegisterRuntimeInitializer()` and `tryRegisterRuntimeInitializer()` from the capability header to check provider compatibility and register their runtime callback. Call `unregisterRuntimeInitializer()` during module shutdown; it clears the local initializer handle after attempting removal. The callback context must remain alive until the module has unregistered it and completed its bridge shutdown.

Modules may declare `script_runtime` as an optional capability and register a runtime initializer during `construct()`. The initializer receives each runtime handle and can register that module's native functions with `registerNativeFunction`.

Registration also visits runtimes that already exist; future runtimes receive the initializer before `createRuntime()` returns. The configured `maximum_runtime_initializers` limits registered module hooks.

Unregister the hook during module shutdown. It does not remove native functions already installed into existing Lua states, so bridge callbacks must remain safe for the lifetime of those states.

## Sandbox

Every runtime is a Lua state created with a custom allocator; the bullets below list the resource fences and the library whitelist.

- **Memory:** a per-runtime byte budget and a module-wide byte budget (atomic, shared by all runtimes). Growth beyond either fails the allocation, which Lua surfaces as a memory error. The module-wide counter uses compare-and-swap subtraction so accounting drift can never underflow the counter into wraparound.
- **Instructions:** a count hook every `instruction_hook_granularity` VM instructions (default 1000) stops runaway scripts with an "instruction limit exceeded" error; the budget is re-armed for every execute/call. Lower granularity catches runaway loops sooner at higher overhead; higher granularity is cheaper but lets a runaway script overshoot by up to the granularity. When an instruction limit is active the effective granularity is clamped to at most a quarter of that limit, bounding the overshoot.
- **Wall clock:** a wall-clock budget (`wall_clock_limit_milliseconds`, default 2000 ms, 0 = off) bounds each execute/call including time spent inside native functions, which the instruction counter cannot see; it is re-armed per execute/call, so long-lived plugins are unaffected unless a single callback stalls. An over-budget execution fails with `ScriptError::WallClockLimitExceeded`.
- **Libraries:** `math`, `string`, `table`, `utf8`, and a trimmed `base` are on by default; `coroutine` is available when `ScriptLibraryCoroutine` is set in the runtime description or in `default_enabled_libraries`. `load`, `dofile`, `loadfile`, `collectgarbage`, and `string.dump` are removed, and `io`/`os`/`package`/`debug` are never opened, so scripts cannot touch the filesystem, control the VM, or evade the text-only chunk restriction enforced by `luaL_loadbufferx`.
- **Values:** scripts and native code exchange only nil, boolean, number, and string; argument/result counts are capped per configuration.
- **Threads:** one mutex per runtime serializes Lua access; runtimes are independent of each other.

## Script plugin hosting

The kernel hands every discovered `type = "script"` plugin to the module that provides the plugin's `host_capability` — normally this module — through `ScriptPluginHost::hostScriptPlugin` during the construct phase. Hosting:

1. Creates a runtime with the module defaults.
2. Sets the globals `engine_plugin_id`, `engine_plugin_version`, `engine_plugin_path`.
3. Executes the entry file (the plugin's `entry` from `plugin.toml`).
4. Calls `on_construct()` if the script defined it.
5. Registers the runtime under the plugin id so `hostedRuntime()` can find it.

The module subscribes to the kernel event bus in `construct()` and forwards events to optional global callbacks; absent callbacks are skipped:

| Engine event | Lua callback |
| --- | --- |
| `EngineStartupCompletedEvent` | `on_start()` |
| `EngineFrameEvent` | `on_frame(delta_seconds, elapsed_seconds)` |
| `EngineFixedUpdateEvent` | `on_fixed_update(delta_seconds)` |
| `WindowKeyEvent` | `on_key_pressed(key_name)` |
| `EngineShutdownStartedEvent` | `on_shutdown()` |

A callback that raises a Lua error is reported once per distinct message on stderr and does not stop the engine.

The hosting application can look the runtime up with `hostedRuntime(pluginId)` and register additional native functions into it — that is how the demo gives the `main_menu` plugin its drawing functions (see `plugins/main_menu/docs/main_menu.md`).

A scripting error while hosting (runtime creation failed, script did not compile) throws; the kernel reports it as a construct failure and aborts startup with a diagnostic.

## Implementation layout

The Lua-facing primitives live in one pair of files and the module orchestration in another.

The Lua-facing primitives (custom allocator, instruction-count hook, native-function bridge, library whitelist, global-path helpers, error tagging) live in `source/lua_sandbox.hpp` / `source/lua_sandbox.cpp` under the `engine::script_runtime::sandbox` namespace.

The module class in `source/script_runtime.cpp` owns the runtime map, the capability binding, the plugin host, and the engine event forwarding, and calls into the sandbox helpers.

The split keeps each translation unit focused on one responsibility: sandbox primitives versus module orchestration.

## Files

The table maps each file to its purpose.

| File | Purpose |
| --- | --- |
| `module.toml` | Module descriptor: name, version, provided capability, declared `config_keys`. Read by the kernel's module discovery so the descriptor does not depend on loading the library. |
| `config.toml` | Default values for the `[script_runtime]` configuration section (see `configuration.md`). |
| `include/engine/script_runtime/capabilities.hpp` | The public capability types (ABI, errors, values, native function signature, library flags) and optional-module initializer helpers. |
| `include/engine/script_runtime/bridge_registration.hpp` | The `NamedFunction` table type and the one-call registration helper module bridges use to install their functions. |
| `include/engine/script_runtime/native_values.hpp` | Allocation-free argument validation and result-slot helpers for native Lua bridge implementations. |
| `source/lua_sandbox.hpp` / `source/lua_sandbox.cpp` | Private Lua sandboxing primitives: `RuntimeRecord`, `NativeFunctionRecord`, custom allocator, instruction hook, native-function bridge, library whitelist, global-path helpers, error tagging. |
| `source/script_runtime.cpp` | The module class: capability binding, runtime registry, plugin hosting, event forwarding, configuration, module entry table. |
