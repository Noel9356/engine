# physics_character module

physics_character provides character physics assembled from the physics_rigid and physics_articulated capabilities. The pieces: a humanoid ragdoll template builder, active-ragdoll control (per-joint pose targets driven through direct torque PDs, a drive-strength blend, and an upright assist torque), jiggle chains for secondary motion, a procedural two-foot planter with ground ray casts and a two-bone IK solve, a two-hand planter that reaches two-bone arm IK toward consumer-supplied targets, a procedural lean controller that tilts the character into its lateral acceleration, and a push helper that turns the character's motion into impulses on nearby dynamic bodies.

The module owns no simulation state beyond control records. All bodies live in the caller's rigid world, and the figure lives in the articulated module.

## Capability

This section gives the ground rules every consumer needs before the first call: the ABI contract, the required capabilities and their version checks, the handles, and the units.

The module provides the `physics_character` capability (ABI version constant `physicsCharacterCapabilityAbi = 4`) and requires the `physics_rigid` and `physics_articulated` capabilities. The header's ABI history comment records what each bump appended: the ABI-3 additions — the hand planter, the lean controller, and `applyCharacterPush` — require an `abi >= 3` check before use, and the ABI-4 additions — the simulation-LOD importance setters `setCharacterImportance`, `setJiggleChainImportance`, `setFootPlanterImportance`, and `setLeanControllerImportance` with the `CharacterStatistics.lodSkippedSteps` counter — require an `abi >= 4` check, while everything from ABI 3 keeps its slot and meaning.

`construct()` acquires both required capabilities with `tryAcquireCapability` and keeps them only when their `abi` fields match the required constants — `physicsRigidCapabilityAbi = 6` and `physicsArticulatedCapabilityAbi = 3`. A mismatched pair therefore leaves the creators reporting failure instead of calling across a stale table.

Character, jiggle-chain, foot-planter, hand-planter, and lean-controller handles are `std::uint32_t` (`CharacterHandle`, `JiggleChainHandle`, `FootPlanterHandle`, `HandPlanterHandle`, `LeanHandle`), start at 1, and are never reused; `0` (`invalidCharacter`, `invalidJiggleChain`, `invalidFootPlanter`, `invalidHandPlanter`, `invalidLeanController`) means "none". Positions and lengths are world-space meters, angles are radians, torques are newton-meters, velocities are meters per second, and quaternions are packed `x, y, z, w`.

### Per-update contract

This contract sets the call order that keeps torques and reads consistent with the rigid world's stepping.

The per-update entry points — `updateCharacter`, `updateFootPlanter`, `updateJiggleChain`, and `updateLeanController` — accept deltas in (0, 0.1] and are called once per step by the consumer. The typical order is `updateCharacter` before stepping the rigid world (its torques land in the next solve) and the planters, chain, and lean controller after the step, from the freshly copied root transform and velocity. `updateHandPlanter` needs only the root transform, since its targets persist across updates.

The module steps nothing on its own; the rigid world's stepping drives everything.

The capability's entry points group by task:

| Group | Functions | Purpose |
| --- | --- | --- |
| Ragdoll construction | `createHumanoidRagdoll(self, world, parameters, outError)` | Builds the humanoid template figure in the rigid world through the articulated capability; returns a `RagdollInfo` with the figure handle and the part count. |
| Active ragdoll | `createCharacter(self, description, outError)`, `destroyCharacter(self, character)` | Wraps a figure — the humanoid template or any consumer-built figure — in a control record with mode, drive strength, upright assist, and per-link joint targets. |
| Pose control | `setCharacterMode(self, character, mode)`, `setCharacterDriveStrength(self, character, strength)`, `setCharacterJointTarget(self, character, linkIndex, targetAngleRadians)`, `setCharacterJointGains(self, character, linkIndex, stiffness, damping, maximumTorque)` | The mode switch (Kinematic/Blended/Dynamic), the drive-strength blend in [0, 1], and the per-joint pose target and PD gains (the target angle is measured against the assembly frame; `linkIndex` refers to the child link, and the root link rejects targets). |
| Control pass | `updateCharacter(self, character, fixedDeltaSeconds)` | Applies the pose-target torque PDs to the rigid bodies as equal-and-opposite pairs and the upright assist torque to the torso body (Kinematic and Blended modes only). |
| Secondary motion | `createJiggleChain(self, description, outError)`, `destroyJiggleChain(self, chain)`, `updateJiggleChain(self, chain, root, rootVelocity, fixedDeltaSeconds)`, `copyChainBoneRotations(self, chain, outRotations, capacity, outRequired)` | Spring-damper bone chains for hair, tails, pouches, and antennas; `copyChainBoneRotations` writes per-bone world rotations packed `x, y, z, w` in chain order. |
| Foot placement | `createFootPlanter(self, world, description, outError)`, `destroyFootPlanter(self, planter)`, `updateFootPlanter(self, planter, root, rootVelocity, fixedDeltaSeconds)`, `copyFootStates(self, planter, outStates, capacity, outRequired)` | Two-foot procedural placement against the rigid world with plant/replant stride logic and a two-bone IK solve; `copyFootStates` writes exactly two `FootState` entries, left then right. |
| Hand placement | `createHandPlanter(self, description, outError)`, `destroyHandPlanter(self, planter)`, `setHandTarget(self, planter, handIndex, target)`, `updateHandPlanter(self, planter, root)`, `copyHandStates(self, planter, outStates, capacity, outRequired)` | Two-bone arm IK from root-local shoulders toward world targets (walls, ledges, objects); hands without a target rest at the root-local rest offsets, targets beyond full extension clamp to the reach and report the leftover stretch, and `copyHandStates` writes exactly two `HandState` entries, left then right. |
| Procedural lean | `createLeanController(self, description, outError)`, `destroyLeanController(self, lean)`, `updateLeanController(self, lean, root, rootVelocity, fixedDeltaSeconds, outState)` | A spring-damper that tilts the character's up axis toward its lateral acceleration (vertical acceleration is dropped, so jumping and falling never lean); `LeanState` carries the signed lean magnitude around the world lean axis plus the composed world rotation offset to apply after the root rotation. |
| Physical pushing | `applyCharacterPush(self, world, center, radius, pushVelocity, forceScale)` | Applies an immediate impulse (`pushVelocity × forceScale`) at the body position of every dynamic body inside the sphere; bodies are visited in the world's body order, so the result is deterministic for a given world state. |
| Statistics | `characterStatistics(self, outStatistics)` | Live character, jiggle-chain, foot-planter, hand-planter, and lean-controller counts. |

**Error convention:** the creators fill the `CharacterError` out-parameter. `InvalidDescription` covers null pointers, non-finite values, or non-positive scales, lengths, and masses (and a missing required capability); `InvalidHandle` covers an unknown figure or a torso link without a rigid body; `CapacityExceeded` covers the configured character, chain, or planter budgets (or an articulated module that rejects a figure); and `Unsupported` is the enum value documented for requests not applicable to a joint or link — such as a pose target on the root link, which `setCharacterJointTarget` reports through its `false` return.

The boolean setters and per-update calls report failure through their `false` return: unknown handles, invalid gains or strengths, non-finite root transforms or velocities, or deltas outside (0, 0.1].

## Simulation model

This section explains each feature's model — the ragdoll layout, the control math, and what each helper computes per update.

**Humanoid ragdoll template.** `createHumanoidRagdoll` builds an eleven-link figure in a constant order: pelvis (root), torso, head, upper/left arm, lower/left arm, upper/right arm, lower/right arm, upper/left leg, lower/left leg, upper/right leg, lower/right leg. The pelvis and torso are boxes, the head is a sphere, and the limbs are capsules.

The joints are:

- Waist and neck: limited ball-sockets (cone/twist half-angles 0.4/0.4 and 0.6/0.6 radians).
- Shoulders and hips: ball-sockets with wide cones (1.2/0.5 and 1.1/0.5 radians).
- Elbows and knees: limited hinges about the template's X axis (elbows −2.0..0.1 radians, knees −2.2..0.05).

Each part carries a proportional mass fraction — pelvis 0.14, torso 0.28, head 0.08, upper arm 0.03, lower arm 0.02, upper leg 0.10, lower leg 0.06. `totalMass` is distributed by these fractions relative to their sum, so the parameter behaves as a total mass even though the fractions do not add up to one. The defaults (a pelvis one meter up, 75 kg, 0.6 friction, sleeping enabled) describe a 1.8-meter human at scale 1.0.

`scale` multiplies every half-extent, radius, offset, and joint anchor, and `friction` goes into every part's material. Self-collision is disabled. `rootAnchored = true` builds the figure with a static root — an anchored mannequin or training dummy whose limbs the drives pose while the root holds its placement — in contrast to the fully dynamic ragdoll built when it is false. `sleepingEnabled` is forwarded to the figure.

**Active-ragdoll control.** A `CharacterDescription` binds the world, the figure, the torso link index, and the upright torque budget; the record starts in `Blended` mode with full drive strength. `CharacterMode` sets the semantics: `Kinematic` tracks the pose targets at full strength, `Blended` scales every drive by the drive strength (so a fall that drains the strength destabilizes into a ragdoll), and `Dynamic` disables the drives and the upright assist entirely (a free ragdoll).

`updateCharacter` runs the control pass when the mode is not `Dynamic` and the strength is non-zero. For every enabled joint target it fetches the joint reference (parent and child bodies, joint axis, assembly-frame relative rotation, joint kind) plus both body states, composes the target rotation as the assembly frame rotated by `targetAngleRadians` about the joint axis, and applies a direct torque PD — hinges get the twist error projected onto the axis, ball-sockets get the full three-axis rotation-vector error — as an equal-and-opposite torque pair on the child and parent bodies, like a muscle across the joint.

Gains and the torque clamp are scaled by the drive strength in `Blended` mode (Kinematic runs at full strength). The gains are additionally bounded by the child limb's inertia — the moment about the joint axis for a hinge drive, and the smallest principal moment for the three-axis ball-socket drive (damping capped at `1.6 × I / dt`, stiffness at `damping² / (4 I)`, or `3.2 × I / dt²` when damping is zero). Heavy limbs keep the caller's gains, light limbs get them scaled down, and the discrete torque PD stays stable at any gain the caller picks.

The upright assist then applies a torque that rotates the torso's up vector toward the world up — self-limiting through the tilt sine carried in the cross-product magnitude, scaled by `uprightTorque × driveStrength`, and clamped by the same inertia bound taken from the torso's smallest principal moment — on the torso link's rigid body.

**Jiggle chains.** A jiggle chain is a parent-relative bone stack: each bone hangs from the previous bone's frame at its rest offset and carries a 3D angular offset (a rotation vector in the parent bone frame) integrated by a spring-damper toward rest.

The excitation comes from the root's acceleration — derived by finite-differencing the `rootVelocity` passed to each `updateJiggleChain` call — and from gravity scaled by `gravityInfluence`. The virtual force at the bone tip produces a torque about the bone origin, normalized by the lever-arm squared, that the spring fights.

The spring gains clamp to semi-implicit Euler stability bounds (stiffness at `3.2 / dt^2`, damping at `1.8 / dt` — safety fractions of the `h^2 k < 4` and `h c < 2` limits, the same margins the foliage module applies to its bend springs), so a strongly tuned chain stays stable on the enlarged step of a reduced-cadence LOD pass. The angular offset is clamped to `maximumAngleRadians`, with the angular velocity halved when the clamp trips, and `copyChainBoneRotations` publishes each bone's world rotation (parent frame composed with the spring offset) packed `x, y, z, w` in chain order.

**Procedural foot placement.** The planter owns two feet (left then right). Per update it computes each foot's desired point as the root position plus the rotated foot offset plus velocity times `leadTime`, then probes the ground by casting straight down from `rayCastUp` above the desired point over a ray of length `rayCastUp × 2` through the rigid module — using `rayCastIgnoring` with the planter's ignored-bodies list when one is configured (typically the character's own link bodies, so a cast through a leg reaches the ground instead of the limb) and plain `rayCast` otherwise. It plants the foot at the hit point when it is not planted.

A planted foot replants when the desired point strides more than `strideThreshold` away horizontally, when the ground rises more than `maxStepHeight` above the planted point, or when the desired point falls more than `strideThreshold` below it (the ground disappeared, a ledge).

A two-bone IK solve from the hip anchor (placed by the root transform) to the planted foot yields the knee bend angle — the general law-of-cosines exterior angle, the hip-interior plus foot-interior angles of the hip-foot-thigh triangle, so asymmetric leg bones solve exactly like the hand planter does for arms — the knee direction (the root's forward vector), and the hip drop when the foot sits beyond the leg's full reach. `FootState` carries `planted`, `footPosition` (the planted world point, which the IK raises by `footRadius` for the leg reach), `footNormal`, `kneeDirection`, `kneeBendRadians`, and `hipDropMeters`.

**Hand placement.** The hand planter owns two hands (left then right) with root-local shoulder anchors, root-local rest offsets, and a root-local elbow pole direction (normalized on entry; the world direction the elbows bend toward). Per update it composes each shoulder's world position from the root transform, takes the hand's target — the world position set through `setHandTarget`, or the rotated rest offset when no target was set — clamps the shoulder-to-target distance to full arm extension (`armUpperLength + armLowerLength`), and solves the elbow interior angle with the law of cosines.

`HandState` carries `withinReach`, the solved (clamped) `handPosition`, the world `elbowDirection`, the `elbowBendRadians`, and the leftover `stretchMeters` when the target sat beyond reach, which lets a consumer blend a stretch pose or snap the reach.

**Procedural lean.** The lean controller keeps a signed scalar lean angle with a spring-damper (stiffness toward the target angle, damping on the angular velocity, integrated with semi-implicit Euler under the same stability-bound clamps the jiggle chains apply) and a world lean axis. Per update it derives the root acceleration by finite-differencing the passed velocity, drops its vertical component, and targets an angle of `accelerationGain × |lateralAcceleration|` clamped to `maximumLeanRadians` around the horizontal axis perpendicular to the acceleration (the cross product of world up and the acceleration, so the top of the character tilts into the acceleration like a runner). The axis follows the acceleration direction while it moves and holds its last value otherwise, and `LeanState` reports the angle, the axis, and the composed world-space rotation offset the consumer applies after the root rotation.

**Physical pushing.** `applyCharacterPush` validates its inputs, walks the world's bodies in body order, and for every dynamic body whose position lies inside the sphere applies an immediate impulse of `pushVelocity × forceScale` at the body position through the rigid module — the plain force-application primitive behind characters shoving crates, doors, or debris out of their way. Static and kinematic bodies are skipped, sleeping dynamics are woken by the impulse itself, and the constant body-order walk keeps the result deterministic for a given world state.

## Provided / required / optional capabilities

These are the capabilities the module declares, from `module.toml` and the entry table at the bottom of `source/physics_character.cpp` (they agree):

- **Provided:** `physics_character`.
- **Required:** `physics_rigid`, `physics_articulated` — both acquired in `construct()` and verified against `physicsRigidCapabilityAbi = 6` and `physicsArticulatedCapabilityAbi = 3`; the creators report failure while either capability is missing.
- **Optional:** none.
- **Declared permissions:** none.

## Architecture

These are the module's files and what each one carries.

| File | Purpose |
| --- | --- |
| `module.toml` | Module descriptor: name, version, provided capability, required capabilities, declared `config_keys`. |
| `config.toml` | Default values for the `[physics_character]` configuration section (see `configuration.md`). |
| `CMakeLists.txt` | Builds `engine_module_physics_character` (a `.so` under `runtime/modules/physics_character/`) and copies `module.toml` next to it. |
| `include/engine/physics_character/capabilities.hpp` | Public capability types: ABI constant, handles, ragdoll parameters, character/jiggle/planter/hand/lean descriptions, foot/hand/lean states, statistics, capability struct. |
| `source/records.hpp` | The humanoid ragdoll template, character/jiggle/planter/lean records, and module settings. |
| `source/physics_character.cpp` | Module class (lifecycle, configuration, humanoid template construction, active-ragdoll control pass, jiggle integration, foot placement, hand placement, lean integration, push helper, capability binding) and entry table. |
| `include/engine/physics_rigid/capabilities.hpp` | The required rigid capability's public surface: body states and mass properties, torque application, and the ray casts the planter probes with. |
| `include/engine/physics_articulated/capabilities.hpp` | The required articulated capability's public surface: figure creation, joint references, and link body handles. |

## How it works

This section walks the implementation path: what each creator validates, how the per-update calls flow, how the LOD ladder reduces cost, and what the module does and does not own.

**Creation.** `createHumanoidRagdoll` validates the parameters (finite position, rotation, scale, mass, and friction; positive scale and mass), fills an articulated `FigureDescription` from the template table scaled by the parameters, and hands it to the articulated module; a rejected figure surfaces as `CapacityExceeded`.

`createCharacter` validates the figure through `figureInfo`, bounds the torso link index, resolves the torso link's rigid body through `linkBodyHandle`, probes the description's world through the rigid capability (an unknown world handle rejects the creation with `InvalidHandle`), and sizes the per-link joint-target array from the figure's link count. Any figure works, not only the humanoid template; targets start disabled with the record's default gains (stiffness 120, damping 14, maximumTorque 60).

The other creators validate their inputs the same way: `createJiggleChain` validates the bone count (1–256), the spring ranges, and every rest offset (finite, non-zero length) and copies them; `createFootPlanter` validates the leg lengths, foot radius, stride and step ranges, and the ignored-bodies list, which the record owns as a copy; `createHandPlanter` validates the arm lengths, the shoulder and rest offsets, and the elbow pole direction (finite, non-zero length); `createLeanController` validates the lean clamp (0, 1.2], the positive stiffness, and the non-negative damping and gain.

**Per-update control path.** `updateCharacter` runs the pose PDs and the upright assist described above and returns `false` for unknown characters, invalid worlds, or deltas outside (0, 0.1]. `updateFootPlanter`, `updateJiggleChain`, and `updateLeanController` validate the root transform and velocity and the delta the same way; `updateHandPlanter` validates the root transform and applies the persisted targets. The planter's ray casts and every torque application go through the rigid capability on the world recorded at creation, and `characterStatistics` reports the live counts of all five record kinds.

**Simulation LOD.** Every driven record carries an importance score (`setCharacterImportance`, `setJiggleChainImportance`, `setFootPlanterImportance`, `setLeanControllerImportance`; all default 1.0) that resolves onto the five shared fidelity bands — Cached, Animation, Procedural, Simplified, Full — with demotion hysteresis, and the band gates the record's update cadence.

A due character update scales its PD and upright torques by the cadence interval so the impulse per wall time matches the full-rate schedule (the gain bounds account for the enlarged step, because the torque acts once per interval), while the Cached band stops driving entirely and the ragdoll goes passive until the score rises. A due jiggle or lean pass integrates interval x the caller's delta (both are spring systems), a due foot-planter pass runs its ground probes, and a skipped pass keeps the last planted feet; the Cached band freezes each record at its last state. Hand planters are pure per-call math with no queries, so they always run full.

The staggered cadence spreads due updates across steps through a registration-order phase, and `characterStatistics.lodSkippedSteps` counts the skipped passes across every driven record. With `lod_enabled` off (or the scores at 1.0) every record updates every step, exactly as before the ladder existed. `applyCharacterPush` visits every body through the rigid capability's batched reads, so a push reaches the whole world regardless of its size.

**Interaction with the required modules.** The module owns no bodies and no solver state: the ragdoll's links are rigid bodies created by the articulated module inside the caller's world, pose and upright torques are applied with the rigid module's `applyTorque`, and ground probes use its ray casts. Destroying a character, chain, or planter removes only the control record — figures, bodies, and worlds stay owned by the modules that created them.

## Threading and lifetime

This section states the calling discipline and what dies when.

Calls are main-thread only and the module takes no internal locks; serialize them from one thread and call the per-update passes within one update, `updateCharacter` before the rigid step and the planters, chain, and lean controller after it, so they read freshly integrated body states (the physics sandbox demo drives them in exactly this order). Records live in per-kind vectors with handle-to-index maps, and every destroy is a swap-with-back removal that refreshes the statistics counters. Handles are monotonic and never reused, and `stop()` clears all five record sets, resets the handle counters, and zeroes the statistics.

A consumer builds an anchored mannequin, drives its pose, and steps it per update:

```cpp
engine::physics_character::CharacterCapability &characterCapability =
    context.acquireCapability<engine::physics_character::CharacterCapability>();
if (characterCapability.abi != engine::physics_character::physicsCharacterCapabilityAbi)
{
    return;
}
engine::physics_character::RagdollParameters parameters{};
parameters.position[1]  = 0.95;
parameters.totalMass    = 72.0;
parameters.rootAnchored = true; // anchored mannequin: the drives pose the limbs
const engine::physics_character::RagdollInfo ragdoll = characterCapability.createHumanoidRagdoll(
    characterCapability.self, world, &parameters, nullptr);

engine::physics_character::CharacterDescription characterDescription{};
characterDescription.figure        = ragdoll.figure;
characterDescription.world         = world;
characterDescription.uprightTorque = 260.0;
const engine::physics_character::CharacterHandle character = characterCapability.createCharacter(
    characterCapability.self, &characterDescription, nullptr);
characterCapability.setCharacterMode(
    characterCapability.self, character, engine::physics_character::CharacterMode::Kinematic);
characterCapability.setCharacterJointTarget(characterCapability.self, character, 7, 0.0);
characterCapability.setCharacterJointGains(characterCapability.self, character, 7, 2600.0, 90.0, 220.0);
// per update, before stepping the rigid world:
characterCapability.updateCharacter(characterCapability.self, character, fixedDeltaSeconds);
```
