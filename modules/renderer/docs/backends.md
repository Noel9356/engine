# renderer backends

How the two `RenderBackend` implementations differ internally. Both implement the same interface (source/backend/render_backend.hpp) and are chosen per renderer at `createRenderer` time (see overview.md, "Backend selection").

## Headless (software rasterizer)

This section walks the CPU rasterizer stage by stage: its target, pipeline, LOD, parallelism, instancing, overlay, anti-aliasing, and statistics.

- **Target:** the window surface itself. `endFrame` locks the surface pixels (`window::WindowCapability::lockSurfacePixels`) and row-copies the CPU framebuffer - or, with anti-aliasing active, averages each output pixel's supersample block (see `renderer.msaa_samples` in configuration.md). `deviceClass()` reports `DeviceClass::Cpu`.
- **Pipeline:** per draw, `prepareRasterization` runs the stage described below.
  - It frustum-culls the mesh's model-transformed bounding sphere, resolves textures to neutral stand-ins, and probes a spread of up to 64 triangles' winding against vertex normals (majority vote) to decide whether back-face culling is safe.
  - The vote's outcome depends only on the mesh geometry, the sampled index list, and the sign of the model matrix determinant, so it is memoized per mesh and re-derived only when the transform mirrors or the index subset changes.
  - A generator that knows its winding convention (`MeshMaterial.frontFaceWinding`, e.g. the planet module's marching-cubes meshes) pins the culling sign directly and skips the vote entirely - exact per-triangle culling with no heuristic.
  - The declared sign needs only vertex positions (a face-normal cross product), so it also applies to unlit backdrops - shells and domes drawn from position-only vertex colors, which the vote path (it reads smooth vertex normals) cannot classify; the corner stage keeps world positions for such draws so the per-triangle cull test can read them.
  - Vertex transforms live in a persistent per-mesh cache: the world stage (model transform + normal matrix) is keyed on the model matrix and the draw kind, and the clip stage on whichever matrix produced clip, so a static model matrix under a static camera skips the vertex stage entirely and a camera move reprojects without re-running the model stage.
  - The cache's total footprint is bounded by `[renderer] headless_transform_cache_mb` (least-recently-used entries evict when a new mesh does not fit; a mesh larger than the whole budget is not cached and keeps the direct per-vertex path).
  - `rasterizeTriangles` then near-clips, guard-band-clips the clipped polygon against the framebuffer rectangle in clip space whenever its projection would escape the screen (a near-plane crossing survives the near clip with a width a hair above the near plane and projects to astronomical coordinates; without the rect clip the rasterizer's bounding-box clamp turned such a fan's scan window into the whole framebuffer - an eye-centered dome's horizon ring measured full-screen scans per degenerate fan - while the clip removes only pixels that were never shaded, so the output is unchanged), projects, and scans triangles with perspective-correct interpolation, shading with the same Cook-Torrance model as `shaders/mesh.frag` (render_shared.hpp), followed by tone mapping and manual 1/2.2 gamma (UNORM target always).
  - Textures sample mipmapped trilinearly: `createTexture` builds a box-filtered float mip chain beside the base image, and the pixel shader derives the perspective-correct UV derivatives per fragment from the same barycentric gradients that interpolate the UV, so minified surfaces filter from the level whose footprint matches the screen texel (the CPU twin of the GPU sampler's linear-mipmap-linear filtering; magnified fragments stay on the base level, and derivative-less fetches such as the fur strand field keep the base-level bilinear path).
- **LOD:** meshes at or above `[renderer] lod_min_triangles` triangles get index chains decimated by the strides of `[renderer] lod_strides` (default 4/16/64); `drawMesh` picks a chain by the mesh's angular size (scaled bounding radius / distance) against the cutoffs of `[renderer] lod_thresholds` (default 0.02/0.05/0.1/0.2, ascending).
- **Parallelism:** when a `TaskScheduler` is available and a draw has at least `[renderer] headless_parallel_triangle_threshold` triangles, the triangle range is split across workers; each worker depth-tests under a spin lock per `[renderer] headless_pixels_per_lock_group` pixel group.
  - Vertex transformation is also parallelized for meshes of `[renderer] headless_parallel_transform_vertices` vertices (default 8192).
  - With no scheduler everything is single-threaded.
- **Instancing:** `drawMeshInstances` loops `drawMesh`; each instance's model matrix keys its own transform-cache entry, so repeated frames amortize the vertex stage.
- **Overlay:** software rasterized straight into the color buffer with "over" alpha blending and per-command scissoring.
- **Anti-aliasing:** `renderer.msaa_samples` (default 4) maps to the smallest integer supersampling grid of {1x1, 2x1, 2x2, 4x2} holding at least the requested count.
  - The rasterizers shade sample-space pixels unchanged (everything downstream already sizes from the framebuffer), and `endFrame` resolves each output pixel's sample block across worker row bands when the scheduler is available - the software counterpart of the Vulkan resolve, including for the fur path that blends post-tone-map in that same space.
  - By default the resolve runs the bilinear tent kernel `[1 2 1; 2 4 2; 1 2 1] / 16` over the 3x3 block neighborhood (`renderer.headless_resolve_tent`): a plain box average reproduces the sample grid's own hard steps (a straight silhouette landing between sample columns keeps a one-texel jump, and shallow diagonals quantize into two-texel terraces), while the tent spreads every silhouette over a two-texel ramp the way a sensor's optical low-pass filter does; `false` restores the box average.
  - UI overlays scale their display-to-framebuffer mapping by the sample factors, so text stays crisp after the resolve.
  - The shading cost scales with the sample count (4 samples = 4x shaded pixels); 1 reproduces the pixel-for-pixel legacy path.
- **Statistics:** pure CPU counters; `gpuTimingAvailable` is always false.

## Vulkan

This section walks the GPU backend by subsystem: device bring-up, frame slots, pipelines, the reflection field, resources, presentation, and destruction.

- **Device:** `VulkanDeviceContext` builds instance + surface (Win32/Xlib, or `VK_EXT_headless_surface` when the window provides no native handles), scores physical devices (device class, then timestamp-capable queue; filtered by `[renderer] device`), requires a graphics+present queue family, and creates the logical device with swapchain + optional memory-budget + optional conservative-rasterization extensions and anisotropy enabled. VMA owns allocations; `DeviceProfile` is snapshotted for consumers.
- **Frames:** `VulkanFrameScheduler` owns `[renderer] max_frames_in_flight` slots (command pool/buffer, image-available semaphore, in-flight fence - created signaled) plus the timestamp query pool when `[renderer] gpu_timestamps_enabled` and the device supports timestamps. Every submit waits the slot's previous work first, so recording never overtakes the GPU by more than the slot count.
- **Pipeline:** one PBR pipeline family of twelve variants, one shell-fur pipeline, one overlay pipeline.
  - The PBR family: 44-byte per-vertex binding + 16-float per-instance binding, push constants, set 0 = frame uniform + probe storage + reflection-field sampler, set 1 = six combined image samplers; the axes are depth-write on/off, two-sided cull-none, clockwise front face for materials declaring the mirrored winding convention, and alpha blending for transparent materials - the transparent variants keep depth-write off.
  - The shell-fur pipeline: same vertex input and set layouts, 128-byte push constants, alpha blending with depth-write off (see `shaders/fur.vert`/`fur.frag`).
  - The overlay pipeline: no depth, src-alpha blending, 16-byte push constant.
  - A disk-backed pipeline cache under the platform cache directory is loaded at build and saved at destroy. The SRGB_OUTPUT specialization constant (constant_id 6) is wired from `[renderer] srgb_output`; MAX_LIGHTS (constant_id 0) stays at 32.
- **Reflection field:** the reflection_field screen-space field uploads into one RGBA32F image per frame slot (staging copy recorded before the render pass; a slot whose image already holds the current field revision skips the copy), and `mesh.frag` composites it per fragment - the texelFetch mirror of the software rasterizer's `sampleReflectionField`, roughness-band gates and renormalizing bilinear included. A field resize recreates the images and retires the old ones for the in-flight window.
- **Resources:** descriptor-pool capacity is reserved for one frame uniform set per in-flight frame (uniform buffer, probe storage buffer, and one reflection-field sampler each), one neutral material set, and up to the configured material-set limit (six combined image samplers per material set).
  - Device-local mesh buffers and texture images are uploaded through an asynchronous staging queue (one fenced one-shot command buffer per batch, capped by `[renderer] max_pending_uploads`); mip chains generated by linear blits.
  - Material descriptor sets are interned per six-texture key; frame uniforms live in one persistently mapped buffer per slot, written again only when a revision counter says the camera/environment/lights/field changed.
- **Present:** presentation-queue policy comes from `[renderer] present_mode` (auto/fifo/mailbox/immediate, with `auto` falling back to the historical vsync-derived choice); per-image presentation semaphores; OUT_OF_DATE/SUBOPTIMAL mark the swapchain dirty and the next `beginFrame` recreates it (device idle, all objects rebuilt). PPM exports copy the acquired image through a host-visible readback buffer at `endFrame`.
- **Destruction:** during a frame it is deferred to a later frame slot (drained by `beginFrame`); outside a frame it waits for the device first.

## Behavior parity

This section states which effects run on both backends and which are backend-specific - the contract that keeps the two backends producing the same image.

The headless rasterizer exists so the engine renders identically (same formulas, clamps, and tone mapping) where Vulkan is unavailable. The deliberate coupling is documented in `shaders/mesh.frag`, `render_shared.hpp`, and `pbr_shading.hpp` - change one side and you must change the other.

The shell-fur path follows the same contract: `shaders/fur.frag` mirrors `furShade`/`furAlpha`/`furStrandField` in `render_shared.hpp`, the fur vertex displacement mirrors `furDisplaceVertex` in `headless_backend.cpp`, and the headless fur commit blends AFTER tone map + gamma encode in the same space as the fur pipeline's hardware blending on the UNORM target (`drawFur` rasterizes sequentially, one pass per shell layer, depth-write off).

Anti-aliasing is honored by both backends through `renderer.msaa_samples` (multisample resolve on Vulkan, supersampling resolve on headless).

The reflection_field indirect-specular composite and the transparent-draw pass (material `opacity` below 1: depth writes off, encoded-space alpha blend, and the traced-field transmissive commit where the reflection field carries a response) run on BOTH backends: `mesh.frag` samples the uploaded field through the texelFetch mirror of `sampleReflectionField`, and the alpha-blended mesh pipeline variants carry the rasterizer's transparent-commit blend (opacity times the base-color texel alpha, with the transmissive commit switching the output alpha to 1 while the traced response carries the transmitted share).

Back-face culling honors the same switches on both sides: the configured `renderer.back_face_culling`, the material's `doubleSided` flag, and a declared `MeshMaterial.frontFaceWinding` (a negative sign selects the clockwise-front pipeline variant; double-sided draws ignore the sign, the rasterizer's twin rule).

The per-pixel distance fog (`MeshMaterial`'s `fogColor` / `fogScaleMeters` / `fogAsymptote` triple), the procedural surface mottle (`noiseScaleMeters` / `noiseStrength`), and the near-field relief overlay (the `detailNormalTexture` family) composite identically on BOTH backends - the blend toward `fogColor` by `fogAsymptote * (1 - exp(-cameraDistance / fogScaleMeters))`, the footprint-adaptive albedo mottle, and the distance-faded detail-normal perturbation, each per sample, after every lighting and emissive term, before the output transform. The GPU side reads the fields from the material extension block (`MaterialExtension` in `shaders/mesh.frag`), a set-2 uniform buffer bound per distinct material tuple at a dynamic offset, and the detail map through the set-1 sixth sampler slot (binding 5).

The same headless-only scope holds for the sun/sky shadow maps (the sun map carries a per-texel attenuation channel whenever a transparent draw's `MeshMaterial.sunShadowTransmittance` makes it an attenuating caster - the sky map never attenuates, skylight passes a transparent sheet unfiltered), the radiance_cache gather-field composite, presentation bloom, and the camera film response.

Features only the Vulkan backend has: instanced draws (the headless fur instance path loops `drawFur`), sRGB targets, GPU timing, pipeline cache, async uploads.
