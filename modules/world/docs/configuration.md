# world configuration

The world module reads two sections because it bundles two coordinators. `[ecs]` feeds the embedded ecs module (`source/ecs/ecs.cpp`, `construct()`) and `[entity_world]` feeds the entity-world layer (`source/entity_world/entity_world.cpp`, `construct()`).

Defaults ship in `config.toml`; the application config (or a profile) may override them. The keys are mirrored in `module.toml` `config_keys`, and the kernel feeds that list into its unknown-key validation.

Every value is read once in `construct()`; the module does not subscribe to `ConfigurationReloadedEvent`, so restarts are required for changes. Keys are listed alphabetically.

| Key | Type | Valid range (validated in `construct()`) | Default (`config.toml`) | Effect |
| --- | --- | --- | --- | --- |
| `ecs.chunk_capacity` | integer | 1 - 4096 | `128` | Storage default for `StorageOptions::chunkCapacity`: rows per archetype chunk when a createWorld description leaves the field 0. |
| `ecs.initial_entity_capacity` | integer | 1 - 1000000 | `1024` | Storage default for `StorageOptions::initialEntityCapacity`: slot-vector reservation when a createWorld description leaves the field 0. |
| `ecs.maximum_components` | integer | 1 - 4096 | `256` | Storage default for `StorageOptions::maximumComponents`: component types per world when a createWorld description leaves the field 0; `registerComponent` beyond the resolved limit fails with `CapacityExceeded`. |
| `ecs.maximum_entities` | integer | 1 - 10000000 | `1000000` | Storage default for `StorageOptions::maximumEntities`: entity maximum per world when a createWorld description leaves the field 0; `createEntity` beyond the resolved limit fails with `CapacityExceeded`. |
| `ecs.maximum_queries` | integer | 1 - 65536 | `1024` | Storage default for `StorageOptions::maximumQueries`: cached queries per world when a createWorld description leaves the field 0; `createQuery` beyond the resolved limit fails with `CapacityExceeded`. |
| `ecs.maximum_worlds` | integer | 1 - 4096 | `64` | Maximum number of concurrently existing ecs worlds; `createWorld` beyond the limit fails with `CapacityExceeded`. |
| `entity_world.initial_entity_capacity` | integer | 1 - 1000000 | `256` | Default slot-vector reservation for a new entity world, used when its `EntityWorldDescription::initialEntityCapacity` is 0 (also clamped to the world's resolved entity maximum). |
| `entity_world.maximum_entities` | integer | 1 - 10000000 | `1000000` | Cap applied to each world's entity maximum: `createWorld` resolves `min(description maximum, this value)` (and uses this value when the description says 0). Also enforced by `createEntity` (`CapacityExceeded`) and by `loadWorld`'s slot-count check. |
| `entity_world.maximum_hierarchy_depth` | integer | 1 - 4096 | `256` | Cap applied to each world's hierarchy depth (same `min(description, this)` rule). Enforced by parent validation, world-transform recomputation, and `loadWorld`. |
| `entity_world.maximum_worlds` | integer | 1 - 65536 | `1024` | Maximum number of concurrently existing entity worlds; `createWorld` beyond the limit fails with `CapacityExceeded`. |

The five storage defaults describe what a world gets when its `WorldDescription::storage` fields are 0 — the value a facade world receives when it is created through the entity_world facade without storage settings, or with a default-constructed description.

Fields the description sets explicitly always win. The storage layer clamps whatever remains below its usable minimums.

## Out-of-range and invalid values

A bad value is dropped quietly; the built-in default survives.

A value outside its documented range (or a wrong TOML type) is silently ignored and the built-in default listed above stays active — unlike the window module, the world module prints no diagnostic.

The limits act as caps on per-world description values, so a description asking for more than the configured maximum is clamped down rather than failing. Only creating beyond a world count limit fails.

## Sizing guidance

These hints pick sensible budgets for entity-heavy or deep-hierarchy scenes.

- `entity_world.maximum_entities` is the safety net behind every world's own maximum; raise it (and `initial_entity_capacity` with it) for scenes that stream many entities, since the initial reservation directly shapes the first allocation of each world.
- `maximum_hierarchy_depth` bounds transform recomputation recursion; keep it at the depth the scene graph actually uses plus headroom, not an unbounded value.
- The two world-count keys are independent because the ecs and entity-world layers keep separate registries.

## World persistence

`saveWorld` and `loadWorld` add their own input bounds on top of the configured limits.

`saveWorld` writes format version 5. `loadWorld` accepts versions 2 through 5 and applies constant input bounds in addition to `entity_world.maximum_entities`: 512 MiB maximum save-file size, 256 MiB maximum slot storage, 128 MiB aggregate entity/world-name data, and 1 MiB per individual name.

A save must contain exactly the declared records and no trailing bytes. The live world is replaced only after the complete file has been validated and its replacement storage has been prepared.

See [overview.md](overview.md) for the capability surface and world lifecycle.
