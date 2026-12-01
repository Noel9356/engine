# reflection_field configuration

Every key of the `[reflection_field]` configuration section, in TOML path form. All keys are optional; missing, out-of-range, or non-finite values fall back to the defaults below.

Keys reload live through `ConfigurationReloadedEvent`: budget and quality keys apply on the next `evaluate()`, while capacity keys rebuild the affected structures (a resolution change resets the temporal history). Defaults follow Lumen's published reflection settings scaled for CPU evaluation.

## Core

This section holds the master switch, the static-frame skip, and the quality preset.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.enabled` | bool | `true` | Master switch: `false` makes `evaluate` a no-op that keeps returning true; the published field keeps its last content and version, so a renderer polling it stops copying. |
| `reflection_field.skip_unchanged_frames` | bool | `true` | Static-frame skip: when the camera, the scene, the environment, and the radiance_cache probe-grid version are all unchanged and the temporal history has had the blend's convergence window to settle (see `temporal.strength`), `evaluate` returns early instead of re-tracing the same rays. The exported field version stops changing; renderers polling it skip their upload too. |
| `reflection_field.quality` | 0..4 | `3` | Quality preset like the render graph's device resolution: 0 Auto (the host's logical processor count decides - at least 8 processors runs 1x, otherwise 0.5x), 1 Low (0.25x), 2 Medium (0.5x), 3 High (1x), 4 Ultra (2x). The preset scales the linear field resolution (`screen_scale` inversely) and the ray budget; explicit keys below still cap the result. |

## Scene

This section caps the geometry registry.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.scene.max_surfaces` | 1..65536 | `256` | Registry capacity; creating beyond it fails with `CapacityReached`. |
| `reflection_field.scene.max_triangles_per_surface` | 3..100000000 | `200000` | Per-surface triangle cap; larger descriptions fail with `InvalidDescription`. |

## Field resolution and rays

This section sets the field's resolution, the ray count, and the screen-trace reach.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.screen_scale` | 1..64 | `2` | Field resolution divisor per axis: the field covers 1/screen_scale of the viewport's width and height. The default (half of the viewport per axis) keeps curved reflectors smooth at typical viewport sizes while staying well below full resolution, matching Lumen's sub-resolution reflection tracing; coarser divisors trade texel detail for CPU cost. |
| `reflection_field.rays_per_pixel` | 1..64 | `1` | Stochastic rays per field texel per frame; the temporal accumulation is the effective sample multiplier (a converged frame is hundreds of samples). |
| `reflection_field.mirror_band_taps` | 1..16 | `4` | Sub-texel-jittered taps per texel for the near-mirror band (roughness below `roughness.ray_band_max`, transmissive texels included). A mirror surface's traced content is high-frequency at field resolution, so one texel-center sample aliases bright/dark edges into single-texel outliers; the jittered taps integrate the texel's world footprint (estimated from the GBuffer's neighboring surface positions) and the temporal accumulation converges the per-frame rejittered draws into a smooth response. `1` disables the supersampling. |
| `reflection_field.screen_ray_distance_m` | 0.05..64 | `2.0` | Screen-trace length: screen traces resolve only what the frame GBuffer covers within this radius; longer rays hand the remainder to the scene trace (Lumen's short screen-ray budget). |

## Screen traces

This section tunes the GBuffer march tier.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.screen_trace.enabled` | bool | `true` | Screen-trace tier toggle (Lumen's Screen Traces switch): `false` sends every dedicated ray straight to the scene trace, skipping the GBuffer march. |
| `reflection_field.screen_trace.max_steps` | 4..256 | `48` | Marching step budget of one screen trace; longer on-screen extents trade resolution for distance coverage. |
| `reflection_field.screen_trace.grazing_limit` | 0..1 | `0.25` | Hit acceptance floor: a candidate screen-trace hit whose stored normal meets the ray at a shallower angle than this cosine is refused and the march continues - depth comparisons alone accept near-parallel marching-band hits instead of the real reflector, and the refused chain falls through to the scene trace, which resolves the true reflection. 0 accepts every depth hit. |
| `reflection_field.screen_trace.thickness_m` | 0.01..8 | `0.25` | Thin-occluder thickness: a ray accepts the texel it passes behind when it exceeds the stored camera distance by at most this many meters. |

## Roughness bands

This section splits roughness into the dedicated-ray band and the cache-resampled band.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.roughness.ray_band_max` | 0..1 | `0.3` | Dedicated reflection rays are traced for roughness below this value (Lumen's 0.3 dedicated band). |
| `reflection_field.roughness.max_trace` | 0..1 | `0.4` | Roughness ceiling for any specular environment response (Lumen's Max Roughness To Trace). Between `ray_band_max` and `max_trace` the response is resampled from the radiance_cache world radiance cache instead of tracing rays; above it the field carries nothing. |

## Trace

This section bounds scene traces, surface offsets, lobe width, and transmission crossings.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.trace.max_distance_m` | 1..2000 | `50.0` | Scene-trace length for reflection rays (the same ceiling as radiance_cache's trace budget). |
| `reflection_field.trace.bias_m` | 0.001..0.5 | `0.02` | Surface offset for reflection rays; one bias behind every trace site, the same acne/leak knob as radiance_cache's `trace.bias_m`. |
| `reflection_field.trace.lobe_alpha_floor` | 0..0.25 | `0.02` | Reflected-lobe antialiasing floor (a GGX alpha): every traced reflection lobe integrates at least this wide, so a near-mirror texel's near-deterministic direction cannot alias the high-contrast scene it reflects into single-texel outliers at field resolution. 0 keeps only the material's own roughness (sharpest, most grain); larger values pre-blur the lobe and trade sharpness for stability. |
| `reflection_field.trace.transmission_lobe_alpha_floor` | 0..0.25 | `0.03` | Transmitted-lobe antialiasing floor: refraction magnifies the texel footprint, so refracted lobes integrate at least this wide. Lower toward `lobe_alpha_floor` for a sharper clear-glass image whose per-frame grain the temporal accumulation averages out; raise for immediate smoothness. |
| `reflection_field.trace.max_transmission_segments` | 0..4 | `3` | How many interfaces a ray chain may cross through transparent or translucent surfaces (screen pass-throughs and refracted hops both count). A chain that exhausts the budget stops tracing and the world radiance cache answers its remaining transmittance share along the would-be continuation (the skylight when no probe covers the position), so deep glass chains fade toward the room instead of absorbing to black; a glass pane costs two segments (entering and exiting the medium). The bound is the deferred screen-hit array's leaf capacity (2^4 slots): each budgeted interface at most doubles the leaves a chain resolves, so budgets above 4 cannot be carried without silently dropping contributions. |

## Temporal filter

This section controls history length, the stride governor, and the clamps that keep history honest.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.temporal.strength` | 0..1 | `0.99` | Cap on the temporal history weight: the blend follows the running-mean ramp N/(N+1) over the texel's accumulated history length and never exceeds this value, so a static stochastic field converges like an accumulated average (1.0 runs the unbounded running mean; the neighborhood clamp and the change detection below keep a long history honest). The history restarts on disocclusion and when a whole-neighborhood move marks the texel changed, so relit content re-converges instead of ghosting. Texels on DYNAMIC surfaces (registered with the dynamic flag, e.g. animated water) are exempt from the long mean: their content changes with the surface itself, not the camera, so they cap at a short 0.55 history weight - a two-frame mean that averages the lobe jitter while following the surface's motion (the stride governor's interleave skips them too; see `temporal.update_budget_milliseconds`). The static-frame skip's convergence threshold derives from this value: the ramp reaches the cap at `ceil(strength / (1 - strength))` clean frames (a 1.0 running mean needs about a hundred, where its per-frame share 1/(N+1) crosses 1%), so a frozen field is always a converged one. |
| `reflection_field.temporal.update_budget_milliseconds` | 0..1000 | `0.0` | Wall-clock budget for the whole evaluate. 0 traces every field texel every frame; a positive value engages the adaptive stride governor: the measured evaluate cost retunes a trace interleave of 1..`temporal.max_update_stride`, where the skipped texels carry their reprojected temporal history and the per-frame phase rotation gives every texel a fresh trace within the stride's frame count, so the field refreshes at whatever rate the host can afford inside the budget (texels on dynamic surfaces trace every frame regardless of the stride - their reprojected history would be a stale average of past surface phases). The temporal accumulation makes the interleave visually free on smooth reflectors. |
| `reflection_field.temporal.neighborhood_clamp_sigma` | 0..16 | `1.0` | Neighborhood clamp width: the history is clamped to mean +/- sigma * value of the current 3x3 neighborhood before blending, so a changed scene cannot ghost through the accumulation. |
| `reflection_field.temporal.reprojection_depth_tolerance` | 0.01..0.5 | `0.1` | Disocclusion gate of the temporal reprojection: a history texel whose depth differs from the current texel by more than this fraction of the larger depth is a different surface and its history is rejected. Smaller values catch disocclusions faster (more ghosting suppressed); larger values keep history longer on curved motion. |
| `reflection_field.temporal.change_sigma` | 0.5..8 | `2.5` | History-restart bound of the temporal accumulation: a whole-neighborhood mean that moved more than this many standard errors of the mean (with a small absolute floor for near-uniform neighborhoods) marks the texel relit and restarts its accumulation, trading relight responsiveness against surviving single-draw fireflies. |
| `reflection_field.temporal.dynamic_strength_cap` | 0..1 | `0.55` | History weight cap for texels on dynamic surfaces: dynamic content cannot reproject, so its history caps near a two-frame mean - fresh enough to follow motion, long enough to average the lobe jitter. |

## Spatial reuse and bilateral filter

This section controls the two spatial denoise passes and their similarity gates.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.temporal.max_update_stride` | 1-32 | `8` | Trace-interleave ceiling of the stride governor: the stride never exceeds it, so a texel always traces within stride frames no matter how far the measured cost sits above the budget. |
| `reflection_field.temporal.update_stride_hold_frames` | 1-64 | `8` | Hysteresis of the stride governor: after a step the interleave holds for this many frames before it may step again, so a cost hovering at the budget does not oscillate the stride frame to frame. |
| `reflection_field.filter.spatial_reuse_radius` | 0..9 | `1` | BRDF-weighted spatial reuse radius in field texels (radius 1 = 3x3). Neighbors are gated by depth-plane, normal, and roughness similarity. 0 disables the pass. |
| `reflection_field.filter.plane_tolerance_m` | 0.01..2 | `0.1` | Same-surface plane distance gate (meters) of the spatial reuse and the mirror-band footprint walks: a neighbor whose position deviates from the texel's plane by more than this tolerance times the neighbor distance belongs to a different surface and does not join the average. The radiance_cache gather's `plane_depth_tolerance` is the same rule for the indirect field. |
| `reflection_field.filter.normal_similarity` | 0.25..1 | `0.75` | Normal-similarity dot gate of the spatial reuse: neighbors facing away from the texel's normal by more than this cosine are curved-away geometry whose reflection answer differs, and are excluded. |
| `reflection_field.filter.variance_threshold` | 0..4 | `0.02` | Luminance variance threshold above which the bilateral filter smooths a texel; the spatial reuse pass estimates the true variance of the texel and its accepted neighbors. |
| `reflection_field.filter.bilateral` | bool | `true` | Variance-driven bilateral filter (Lumen's last-ditch pass): runs only where the spatial reuse left high variance, at double radius on freshly revealed texels, with tone-mapped weights that bound a firefly's share of the average. |
| `reflection_field.filter.bilateral_radius` | 1..9 | `2` | Bilateral filter radius in field texels. |

## Debug

This section controls the Reference validation view.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.debug.reference_samples` | 1..4096 | `16` | Brute-force rays per texel for the Reference debug view. All views render at field resolution (the module's working resolution - exactly what the renderer composites, so an A/B comparison against the reference involves no resampling). |

## Fallback environment

This section lists the built-in environment the module shades with when the optional pbr capability is absent.

| Key | Range | Default | Meaning |
| --- | --- | --- | --- |
| `reflection_field.environment.sun_direction` | 3 finite floats | `[0.45, 0.62, 0.35]` | Direction TOWARD the sun of the built-in environment the module shades with when the optional pbr capability is absent (normalized internally; any direction is legal, including below the horizon). With pbr present the pbr environment wins and these keys are unused. |
| `reflection_field.environment.sun_color` | 3 floats, >= 0 | `[1.0, 0.96, 0.88]` | Sun color of the fallback environment. |
| `reflection_field.environment.sun_intensity` | 0-1e6 | `3.0` | Sun intensity of the fallback environment. |
| `reflection_field.environment.sun_enabled` | bool | `true` | Whether the fallback environment carries a sun at all. |
| `reflection_field.environment.ambient_sky` / `reflection_field.environment.ambient_ground` | 3 floats, >= 0 | `[0.55, 0.65, 0.80]` / `[0.35, 0.30, 0.25]` | Hemisphere colors the fallback skylight blends between (miss rays and the diffuse band's environment fallback). |
| `reflection_field.environment.ambient_intensity` | 0-1e6 | `0.5` | Overall intensity of the fallback skylight. |

The defaults match the renderer's built-in environment, so a headless consumer without pbr sees the same scene as the renderer's no-pbr fallback until it overrides these keys.
