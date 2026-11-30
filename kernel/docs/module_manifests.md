# Module manifests

A module may ship a `module.toml` sidecar beside its library file. This page describes what the sidecar can declare and how the kernel uses it during discovery.

The sidecar matters because of what it avoids: reading it takes no execution. A library with a `module.toml` can be identified, ordered and validated without ever running its code, which keeps discovery safe for `validate` runs and for untrusted module directories.

## Manifest fields

This section lists every field the kernel reads from the sidecar.

```toml
name                  = "example_module"
version               = "0.1.0"
library               = "libexample_module.so"
provides              = ["example_feature"]
requires              = []
optional_capabilities = []
permissions           = []
config_keys           = ["example_module.level"]
```

- `name`: required identifier containing ASCII letters, digits, or underscores.
- `version`: optional version string.
- `library`: optional library file name; path separators are not accepted.
- `abi`: unsigned 32-bit module ABI version; it must match `engineModuleAbiVersion`.
- `provides`, `requires`, `optional_capabilities`, `permissions`: optional arrays of non-empty strings.
- `config_keys`: optional array of configuration keys the module recognizes, each a `<section>.<dotted path>` of bare key segments (for example `camera.fov_degrees`; `section.*` is accepted by the kernel's unknown-key validation as well, but a manifest entry names a concrete key). The kernel feeds these keys into the configuration validation so keys the host configuration sets for the module's section are recognized instead of reported as unknown.

## Descriptor cache

Discovery hashes every candidate library so the trust gate can bind trust to content. The descriptor cache keeps that fast across runs.

The cache lives next to the executable as `module_descriptors.cache`. A cache hit is validated by the library's file size and modification time; when both match, the cached descriptor and the cached content hash are reused without re-reading or re-hashing the library. This keeps startup fast for unchanged builds. When the size or modification time changes, the library is re-hashed and the cache entry is refreshed.

## Limits

These bounds keep hostile manifests from turning a read into a memory problem.

The manifest file is limited to 1 MiB. Individual string values are limited to 4096 bytes, and each string-array field accepts at most 512 non-empty entries. The descriptor cache is advisory and bounded the same way: 64 MiB overall, 65,536 records, 4096-byte lines, and 256 values per descriptor list.
