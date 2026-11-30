# script_runtime configuration

All keys live in the `[script_runtime]` section. Defaults ship in `config.toml`; the application config (or a profile) may override them.

The `config_keys` list in `module.toml` documents the section's keys, but the kernel feeds module `config_keys` into its unknown-key validation.

Every value is read once in `construct()`; the module does not follow configuration reloads. Keys are listed alphabetically within each table.

## Auto config

One toggle derives the memory ceilings from the installed hardware.

| Key | Type | Range | Default | Effect |
| --- | --- | --- | --- | --- |
| `script_runtime.auto_config` | boolean | (boolean) | `false` | Hardware-derived memory ceilings. When `true`, `script_runtime.memory_limit_mb` = ~1.6% of installed RAM clamped to 16..256 and `script_runtime.maximum_total_memory_mb` = ~12.5% clamped to 128..4096, and the two memory keys in `[script_runtime]` have no effect. Unknown RAM keeps the built-in ceilings. All other keys (instruction budget, script size, runtime/native-function caps, library mask, hook granularity) stay effective in both modes. A one-line stderr notice reports the derived limits. |

## Manual keys

These keys set the sandbox fences by hand.

| Key | Type | Range | Default | Effect |
| --- | --- | --- | --- | --- |
| `script_runtime.default_enabled_libraries` | integer | 0 - 31 (bitmask) | `15` | Default library whitelist for runtimes created with a `nullptr` description (hosted plugins, application-created runtimes). Bits: `1 = math`, `2 = string`, `4 = table`, `8 = utf8`, `16 = coroutine`. Bits outside the mask are dropped at runtime-create time. |
| `script_runtime.instruction_hook_granularity` | integer | 1 - 100000 | `1000` | VM instructions between count-hook fires. Lower values stop runaway scripts sooner at higher overhead; higher values are cheaper but let a script overshoot the instruction limit by up to the granularity. When an instruction limit is active, the effective granularity is clamped to at most a quarter of that limit so the overshoot stays bounded. The budget is decremented by the effective granularity each fire. |
| `script_runtime.instruction_limit` | integer | >= 1000 | `10000000` | VM instructions allowed per execute/call, enforced by the count hook. Runs of pure C code inside one call are not counted. |
| `script_runtime.maximum_native_arguments` | integer | 1 - 32 | `32` | Maximum arguments a native function accepts from Lua. |
| `script_runtime.maximum_native_functions` | integer | 1 - 4096 | `256` | Maximum registered native functions per runtime. |
| `script_runtime.maximum_native_results` | integer | 1 - 16 | `16` | Maximum results a native function may return to Lua. |
| `script_runtime.maximum_runtime_initializers` | integer | 1 - 4096 | `64` | Maximum optional-module Lua bridge initializers that may be registered. Each initializer is applied to existing runtimes and to runtimes created later. |
| `script_runtime.maximum_runtimes` | integer | 1 - 4096 | `256` | Maximum concurrently existing runtimes; `createRuntime` fails with `CapacityExceeded` beyond it. |
| `script_runtime.maximum_script_size_mb` | integer | 1 - 256 | `4` | Largest source (string or file) a runtime will compile, in MiB. |
| `script_runtime.maximum_total_memory_mb` | integer | 1 - 65536 | `1024` | Module-wide heap budget in MiB shared by all runtimes. |
| `script_runtime.memory_limit_mb` | integer | 1 - 4096 | `64` | Per-runtime Lua heap budget in MiB. Allocations beyond the budget fail inside Lua. Ignored when `auto_config = true`. |
| `script_runtime.wall_clock_limit_milliseconds` | integer | >= 0 | `2000` | Wall-clock budget per execute/call in milliseconds; `0` disables the budget. The budget is re-armed for every execute/call, so it bounds one invocation (one plugin callback, one entry-file run), not a plugin's lifetime. The clock runs while the VM executes and while native functions registered on the runtime run, so a budget bounds whole executions even when time is spent in C code the instruction counter cannot see; the nonzero default exists because native-call time is otherwise unbounded. An over-budget execution fails with `ScriptError::WallClockLimitExceeded` (Lua sees the equivalent error string). Read at module construction; runtimes created afterwards inherit the value. |

A value outside its documented range is ignored and the built-in default stays active.

## Notes

- Hosted script plugins always use the module defaults; per-plugin limits are not configurable (the manifest has no per-plugin resource fields).
- The two memory budgets are independent: a runtime may be well under `script_runtime.memory_limit_mb` while the module-wide `script_runtime.maximum_total_memory_mb` stops it.
- `script_runtime.maximum_script_size_mb` is also capped internally by the memory limit (a script can never be larger than the heap it runs in).
- `script_runtime.default_enabled_libraries` only affects runtimes created with a `nullptr` description (the hosted-plugin path and any application code that passes `nullptr`). A runtime created with an explicit `ScriptRuntimeDescription` uses that description's `enabledLibraries` field directly.
- The native-function, argument, and result caps directly bound the Lua bridges the optional modules install: every bridge in this engine fits with room to spare (the widest bridge call takes 14 arguments and returns up to 16 results). See [overview.md](overview.md) for the capability surface, [scripting.md](scripting.md) for the script-authoring view, and the per-module [lua_bridge.md](../audio/docs/lua_bridge.md) documents for the bridged functions.
