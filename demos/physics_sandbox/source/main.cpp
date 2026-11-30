// demo_physics_sandbox: the physics_rigid module in one scene - a static
// ground plane, a deterministic scatter of boxes and spheres dropped onto
// it, and an orbiting camera watching the solver settle them. The rigid-body
// world is the demo's state of record: every frame advances the world
// through simulate() (whole fixed steps at the configured rate, so the run
// is deterministic at any frame rate), the batched body-state read feeds the
// transforms straight into the draw list, and the world statistics (awake
// bodies, contact pairs, step cost) ride the periodic stats line.
//
// The engine's standard command line is accepted (--validate, --help,
// --config/--profile/--set staging), and the capture hooks ride the DEMO_*
// environment variables exactly like the other demos: DEMO_FRAMES/DEMO_WARMUP
// bound a headless run, DEMO_SCREENSHOT/DEMO_SCREENSHOT_FRAME export a PNG,
// DEMO_FRAME_TIMES writes the per-frame timing CSV, DEMO_BODIES/DEMO_SEED
// shape the scene, and DEMO_SELF_TEST runs the physics audit (determinism
// across two identically-seeded worlds plus the settling checks; DEMO_SET
// forces the CPU backends on machines without a display).

#include "demo_environment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/quaternion.hpp>

#include "demo_harness.hpp"

#include <engine/application/application_host.hpp>
#include <engine/application/command_line.hpp>
#include <engine/application/frame_pacer.hpp>
#include <engine/camera/capabilities.hpp>
#include <engine/kernel/engine_kernel.hpp>
#include <engine/physics_rigid/capabilities.hpp>
#include <engine/renderer/capabilities.hpp>
#include <engine/window/capabilities.hpp>

namespace demo::physics_sandbox
{
namespace
{

// ---------------------------------------------------------------------------
// Deterministic scene generation: every placement decision keys off the seed
// and the body index (the same SplitMix64 convention the other demos use),
// so the sandbox reproduces exactly across runs and across backends.
// ---------------------------------------------------------------------------

std::uint64_t mix64(std::uint64_t value)
{
    value += 0x9E3779B97F4A7C15ull;
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ull;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBull;
    return value ^ (value >> 31);
}

double unit01(std::uint64_t value, std::uint64_t lane)
{
    return static_cast<double>(mix64(value ^ (lane * 0xD1B54A32D192ED03ull)) >> 11) / 9007199254740992.0;
}

struct SandboxOptions
{
    std::uint64_t seed        = 20261130ull;
    std::uint32_t bodyCount   = 48;
    std::uint32_t frames      = 0;    // 0 = windowed run (unbounded)
    std::uint32_t warmupFrames = 3;
    std::uint32_t statsEveryFrames = 30;
    std::uint32_t screenshotFrame  = 0xffffffffu; // the last rendered frame
    bool          selfTest   = false;
    std::string   screenshotPath;
    std::string   frameTimesPath;
};

bool sandboxOptionsFromEnvironment(SandboxOptions &options, std::string &outError)
{
    // The uint32 option fields read through uint64 locals: the shared parser
    // ranges uint64 values and the demo's own ranges sit far below its cap.
    std::uint64_t bodyCount = options.bodyCount;
    std::uint64_t frames = options.frames;
    std::uint64_t warmupFrames = options.warmupFrames;
    std::uint64_t statsEveryFrames = options.statsEveryFrames;
    std::uint64_t screenshotFrame = options.screenshotFrame;
    const bool parsed = environment::readUint64("DEMO_BODIES", bodyCount, 1ull, 2048ull, outError)
        && environment::readUint64("DEMO_SEED", options.seed, 0ull, 9007199254740992ull, outError)
        && environment::readUint64("DEMO_FRAMES", frames, 0ull, 100000ull, outError)
        && environment::readUint64("DEMO_WARMUP", warmupFrames, 0ull, 10000ull, outError)
        && environment::readUint64("DEMO_STATS_EVERY", statsEveryFrames, 0ull, 100000ull, outError)
        && environment::readUint64("DEMO_SCREENSHOT_FRAME", screenshotFrame, 0ull, 1000000ull, outError)
        && environment::readFlag("DEMO_SELF_TEST", options.selfTest, outError);
    if (!parsed)
    {
        return false;
    }
    options.bodyCount        = static_cast<std::uint32_t>(bodyCount);
    options.frames           = static_cast<std::uint32_t>(frames);
    options.warmupFrames     = static_cast<std::uint32_t>(warmupFrames);
    options.statsEveryFrames = static_cast<std::uint32_t>(statsEveryFrames);
    options.screenshotFrame  = static_cast<std::uint32_t>(screenshotFrame);
    // The screenshot path: set but empty means unset (an empty value should
    // not aim an export at a directory).
    if (const char *raw = std::getenv("DEMO_SCREENSHOT"); raw != nullptr && *raw != '\0')
    {
        options.screenshotPath = raw;
    }
    if (const char *raw = std::getenv("DEMO_FRAME_TIMES"); raw != nullptr && *raw != '\0')
    {
        options.frameTimesPath = raw;
    }
    return true;
}

// One rendered body: its physics handle, the prototype it draws with, its
// palette slot, and the per-axis scale (the prototypes are unit-sized; the
// draw matrix scales them onto the body's own extents).
struct SandboxBody
{
    engine::physics_rigid::BodyHandle body       = engine::physics_rigid::invalidBody;
    std::uint32_t                     prototypeSlot = 0; // 0 box, 1 sphere
    std::uint32_t                     materialSlot  = 0;
    float                             scaleX = 1.0f;
    float                             scaleY = 1.0f;
    float                             scaleZ = 1.0f;
};

struct SpawnedWorld
{
    engine::physics_rigid::WorldHandle  world = engine::physics_rigid::invalidWorld;
    std::vector<SandboxBody>            bodies;
};

// Creates the deterministic scene: the static ground plane plus the body
// scatter (boxes and spheres alternating, golden-angle placement around the
// anchor, drop heights spread over the first seconds of settling). Both the
// self-test and the render run spawn through this one function, so the
// self-test audits exactly the scene the render run shows.
bool spawnWorld(engine::physics_rigid::PhysicsRigidCapability &physics, const SandboxOptions &options,
    SpawnedWorld &outWorld, std::string &outError)
{
    using namespace engine::physics_rigid;

    WorldDescription worldDescription;
    PhysicsError     error = PhysicsError::None;
    outWorld.world  = physics.createWorld(physics.self, &worldDescription, &error);
    if (outWorld.world == invalidWorld)
    {
        outError = "world creation failed (error " + std::to_string(static_cast<std::uint32_t>(error)) + ")";
        return false;
    }

    // The ground: a static half-space at y = 0 (the plane body ignores its
    // transform by contract; the drawn ground quad sits in the same plane).
    BodyDescription ground;
    ground.shape.kind                  = ShapeKind::Plane;
    ground.shape.planeNormal[0]        = 0.0;
    ground.shape.planeNormal[1]        = 1.0;
    ground.shape.planeNormal[2]        = 0.0;
    ground.shape.planeOffset           = 0.0;
    ground.kind                        = BodyKind::Static;
    ground.material.friction           = 0.7;
    ground.material.restitution        = 0.08;
    ground.categoryBits                = 1u;
    ground.maskBits                    = 0xffffffffu;
    ground.userTag                     = 0u;
    if (physics.createBody(physics.self, outWorld.world, &ground, &error) == invalidBody)
    {
        outError = "ground body creation failed (error " + std::to_string(static_cast<std::uint32_t>(error)) + ")";
        return false;
    }

    // The scatter: a golden-angle spiral keeps neighbors apart without a
    // lattice look, drop heights spread over the first second of settling,
    // and the alternating box/sphere mix shows both prototype paths.
    outWorld.bodies.resize(options.bodyCount);
    for (std::uint32_t index = 0; index < options.bodyCount; ++index)
    {
        const std::uint64_t bodyHash = mix64(options.seed ^ (0x6E07D5A3B2C4F19Eull + index));
        SandboxBody        &rendered = outWorld.bodies[index];
        const double        angle    = unit01(bodyHash, 1) * glm::two_pi<double>();
        const double        radius   = 2.5 + 11.0 * unit01(bodyHash, 2);
        const double        height   = 2.0 + 9.0 * unit01(bodyHash, 3);
        const bool          isBox    = (index % 3u) != 1u;

        BodyDescription description;
        if (isBox)
        {
            const double halfX = 0.35 + 0.40 * unit01(bodyHash, 4);
            const double halfY = 0.30 + 0.35 * unit01(bodyHash, 5);
            const double halfZ = 0.35 + 0.40 * unit01(bodyHash, 6);
            description.shape.kind             = ShapeKind::Box;
            description.shape.boxHalfExtents[0] = halfX;
            description.shape.boxHalfExtents[1] = halfY;
            description.shape.boxHalfExtents[2] = halfZ;
            rendered.prototypeSlot = 0u;
            rendered.scaleX = static_cast<float>(halfX * 2.0);
            rendered.scaleY = static_cast<float>(halfY * 2.0);
            rendered.scaleZ = static_cast<float>(halfZ * 2.0);
        }
        else
        {
            const double sphereRadius = 0.32 + 0.30 * unit01(bodyHash, 4);
            description.shape.kind        = ShapeKind::Sphere;
            description.shape.sphereRadius = sphereRadius;
            rendered.prototypeSlot = 1u;
            rendered.scaleX = rendered.scaleY = rendered.scaleZ = static_cast<float>(sphereRadius * 2.0);
        }
        description.transform.position.x = std::cos(angle) * radius;
        description.transform.position.y = height;
        description.transform.position.z = std::sin(angle) * radius;
        // A random yaw plus a small tilt so every box lands on a different
        // face; spheres roll instead of sliding (rolling resistance keeps
        // the field from creeping).
        const double yaw      = unit01(bodyHash, 7) * glm::two_pi<double>();
        const double tiltAxis = unit01(bodyHash, 8);
        description.transform.rotation.x = tiltAxis * 0.12;
        description.transform.rotation.y = std::sin(yaw * 0.5);
        description.transform.rotation.z = (1.0 - tiltAxis) * 0.12;
        description.transform.rotation.w = std::cos(yaw * 0.5);
        description.kind                 = BodyKind::Dynamic;
        description.density              = 700.0;
        description.material.friction    = 0.65;
        description.material.restitution = 0.08;
        description.material.rollingResistance = 0.25;
        description.linearDamping        = 0.04;
        description.angularDamping       = 0.10;
        description.sleepingEnabled      = true;
        description.gravityEnabled       = true;
        description.categoryBits         = 1u;
        description.maskBits             = 0xffffffffu;
        description.userTag              = index;

        rendered.body = physics.createBody(physics.self, outWorld.world, &description, &error);
        if (rendered.body == invalidBody)
        {
            outError = "body " + std::to_string(index) + " creation failed (error "
                + std::to_string(static_cast<std::uint32_t>(error)) + ")";
            return false;
        }
        // The palette slot: matte colors dominate, one metal accent per
        // three bodies (the drawn material picks this up).
        rendered.materialSlot = (index % 3u) == 0u ? 5u : static_cast<std::uint32_t>(unit01(bodyHash, 9) * 5.0) % 5u;
    }
    return true;
}

void destroyWorld(engine::physics_rigid::PhysicsRigidCapability &physics, SpawnedWorld &spawned)
{
    if (spawned.world != engine::physics_rigid::invalidWorld)
    {
        physics.destroyWorld(physics.self, spawned.world);
        spawned.world = engine::physics_rigid::invalidWorld;
    }
    spawned.bodies.clear();
}

// The self-test's common core: spawn two identically-seeded worlds, step
// them through the same fixed-step sequence, and check the settling
// guarantees (every body finite and above the plane, the step counters
// exact, the contacts recorded) plus the module's core promise - the two
// worlds' final states agree bit for bit.
bool runPhysicsSelfTest(engine::physics_rigid::PhysicsRigidCapability &physics, const SandboxOptions &options,
    std::string &outReport)
{
    using namespace engine::physics_rigid;
    SpawnedWorld first;
    SpawnedWorld second;
    if (!spawnWorld(physics, options, first, outReport) || !spawnWorld(physics, options, second, outReport))
    {
        return false;
    }

    // The fixed-step sequence: 120 steps of 1/60 s (two simulated seconds),
    // driven through simulate() exactly like the frame loop drives it.
    constexpr std::uint32_t kSteps    = 120;
    constexpr double        kStepSeconds = 1.0 / 60.0;
    std::uint64_t           executedSteps = 0;
    PhysicsError            error         = PhysicsError::None;
    // The two worlds' states compare FIELD by field (position, rotation,
    // velocities, awake): a BodyState record's tail padding is outside the
    // module's byte contract (struct assignment leaves it carrying the
    // caller's buffer), so a raw memcmp would see phantom differences the
    // simulation does not have.
    std::vector<BodyState>  probeFirst(first.bodies.size());
    std::vector<BodyState>  probeSecond(second.bodies.size());
    std::vector<BodyHandle> probeHandlesFirst(first.bodies.size());
    std::vector<BodyHandle> probeHandlesSecond(second.bodies.size());
    for (std::size_t index = 0; index < first.bodies.size(); ++index)
    {
        probeHandlesFirst[index] = first.bodies[index].body;
        probeHandlesSecond[index] = second.bodies[index].body;
    }
    std::string divergenceText;
    for (std::uint32_t step = 0; step < kSteps && divergenceText.empty(); ++step)
    {
        executedSteps += physics.simulate(physics.self, first.world, kStepSeconds);
        physics.simulate(physics.self, second.world, kStepSeconds);
        physics.copyBodyStates(physics.self, first.world, probeHandlesFirst.data(),
            static_cast<std::uint32_t>(probeHandlesFirst.size()), probeFirst.data());
        physics.copyBodyStates(physics.self, second.world, probeHandlesSecond.data(),
            static_cast<std::uint32_t>(probeHandlesSecond.size()), probeSecond.data());
        for (std::size_t index = 0; index < probeFirst.size(); ++index)
        {
            const BodyState &a = probeFirst[index];
            const BodyState &b = probeSecond[index];
            const bool equal = a.transform.position.x == b.transform.position.x
                && a.transform.position.y == b.transform.position.y
                && a.transform.position.z == b.transform.position.z
                && a.transform.rotation.x == b.transform.rotation.x
                && a.transform.rotation.y == b.transform.rotation.y
                && a.transform.rotation.z == b.transform.rotation.z
                && a.transform.rotation.w == b.transform.rotation.w
                && a.linearVelocity.x == b.linearVelocity.x && a.linearVelocity.y == b.linearVelocity.y
                && a.linearVelocity.z == b.linearVelocity.z && a.angularVelocity.x == b.angularVelocity.x
                && a.angularVelocity.y == b.angularVelocity.y && a.angularVelocity.z == b.angularVelocity.z
                && a.awake == b.awake;
            if (!equal)
            {
                char detail[192];
                std::snprintf(detail, sizeof(detail),
                    " FIRST_DIVERGENCE step=%u body=%zu yA=%.17g yB=%.17g lvA=%.17g lvB=%.17g",
                    step, index, a.transform.position.y, b.transform.position.y, a.linearVelocity.y,
                    b.linearVelocity.y);
                divergenceText = detail;
                break;
            }
        }
    }

    std::vector<BodyHandle>  handlesFirst(first.bodies.size());
    std::vector<BodyHandle>  handlesSecond(second.bodies.size());
    std::vector<BodyState>   firstStates(first.bodies.size());
    std::vector<BodyState>   secondStates(second.bodies.size());
    // Body handles are module-global (world B's bodies carry different
    // handle values than world A's), so each world reads through its own
    // handle list; the states themselves carry no handles and are the
    // quantities the determinism check compares.
    for (std::size_t index = 0; index < first.bodies.size(); ++index)
    {
        handlesFirst[index]  = first.bodies[index].body;
        handlesSecond[index] = second.bodies[index].body;
    }
    const std::uint32_t resolved = physics.copyBodyStates(
        physics.self, first.world, handlesFirst.data(), static_cast<std::uint32_t>(handlesFirst.size()),
        firstStates.data());
    physics.copyBodyStates(physics.self, second.world, handlesSecond.data(),
        static_cast<std::uint32_t>(handlesSecond.size()), secondStates.data());

    bool pass = resolved == handlesFirst.size();
    std::size_t belowPlane = 0;
    std::size_t nonFinite  = 0;
    for (std::size_t index = 0; index < firstStates.size() && pass; ++index)
    {
        const BodyState &state = firstStates[index];
        const bool finite = std::isfinite(state.transform.position.x) && std::isfinite(state.transform.position.y)
            && std::isfinite(state.transform.position.z) && std::isfinite(state.transform.rotation.w)
            && std::isfinite(state.linearVelocity.x) && std::isfinite(state.linearVelocity.y)
            && std::isfinite(state.linearVelocity.z) && std::isfinite(state.angularVelocity.x)
            && std::isfinite(state.angularVelocity.y) && std::isfinite(state.angularVelocity.z);
        if (!finite)
        {
            ++nonFinite;
        }
        if (state.transform.position.y < -0.5)
        {
            ++belowPlane;
        }
        if (!finite || state.transform.position.y < -0.5)
        {
            pass = false;
        }
    }
    WorldStatistics statistics;
    bool statisticsOk = true;
    bool contactsOk   = true;
    bool deterministic = true;
    if (pass && (!physics.worldStatistics(physics.self, first.world, &statistics)
                 || statistics.bodyCount != first.bodies.size() + 1u // the scatter plus the ground plane
                 || statistics.staticBodyCount != 1u || statistics.stepsSimulated != executedSteps
                 || executedSteps != kSteps))
    {
        statisticsOk = false;
    }
    if (statisticsOk && statistics.contactPairCount == 0u)
    {
        contactsOk = false;
    }
    for (std::size_t index = 0; index < firstStates.size(); ++index)
    {
        const BodyState &a = firstStates[index];
        const BodyState &b = secondStates[index];
        const bool equal = a.transform.position.x == b.transform.position.x
            && a.transform.position.y == b.transform.position.y && a.transform.position.z == b.transform.position.z
            && a.transform.rotation.x == b.transform.rotation.x && a.transform.rotation.y == b.transform.rotation.y
            && a.transform.rotation.z == b.transform.rotation.z && a.transform.rotation.w == b.transform.rotation.w
            && a.linearVelocity.x == b.linearVelocity.x && a.linearVelocity.y == b.linearVelocity.y
            && a.linearVelocity.z == b.linearVelocity.z && a.angularVelocity.x == b.angularVelocity.x
            && a.angularVelocity.y == b.angularVelocity.y && a.angularVelocity.z == b.angularVelocity.z
            && a.awake == b.awake;
        if (!equal)
        {
            deterministic = false; // the deterministic-stepping guarantee: same seed, same steps, same states
            break;
        }
    }
    const bool settledPass = pass && statisticsOk && contactsOk && deterministic;

    std::vector<char> settled(first.bodies.size(), false);
    std::size_t       settledCount = 0;
    for (std::size_t index = 0; index < firstStates.size(); ++index)
    {
        const double speed = glm::length(glm::dvec3(firstStates[index].linearVelocity.x,
            firstStates[index].linearVelocity.y, firstStates[index].linearVelocity.z));
        if (speed < 0.25)
        {
            settled[index] = true;
            ++settledCount;
        }
    }

    char report[384];
    std::snprintf(report, sizeof(report),
        "self-test: %s - %u bodies, %u steps (%u executed), %zu settled, %zu below-plane, %zu non-finite; "
        "stats=%d contacts=%u statsOk=%d contactsOk=%d deterministic=%d",
        settledPass ? "PASS" : "FAIL", static_cast<unsigned>(first.bodies.size()),
        static_cast<unsigned>(kSteps), static_cast<unsigned>(executedSteps), settledCount, belowPlane, nonFinite,
        statistics.bodyCount, statistics.contactPairCount, statisticsOk ? 1 : 0, contactsOk ? 1 : 0,
        deterministic ? 1 : 0);
    outReport = report;
    outReport += divergenceText;
    (void)error;
    destroyWorld(physics, first);
    destroyWorld(physics, second);
    return settledPass;
}

// ---------------------------------------------------------------------------
// Render-path geometry: one ground quad and two unit prototypes (a cube and
// a UV sphere) in the renderer's canonical 11-float vertex layout.
// ---------------------------------------------------------------------------

constexpr std::uint32_t kVertexFloats = 11;
constexpr std::uint32_t kVertexStride = kVertexFloats * sizeof(float);

struct SceneVertex
{
    float position[3];
    float normal[3];
    float color[3];
    float uv[2];
};

engine::renderer::MeshDescription canonicalDescription(
    const std::vector<SceneVertex> &vertices, const std::vector<std::uint32_t> &indices)
{
    static const std::array<engine::renderer::VertexAttribute, 4> attributes = {{
        {engine::renderer::VertexSemantic::Position, engine::renderer::VertexFormat::Float32x3, 0},
        {engine::renderer::VertexSemantic::Normal, engine::renderer::VertexFormat::Float32x3, 3 * sizeof(float)},
        {engine::renderer::VertexSemantic::Color, engine::renderer::VertexFormat::Float32x3, 6 * sizeof(float)},
        {engine::renderer::VertexSemantic::TexCoord0, engine::renderer::VertexFormat::Float32x2, 9 * sizeof(float)},
    }};
    engine::renderer::MeshDescription description;
    description.vertices             = vertices.data();
    description.vertexCount          = static_cast<std::uint32_t>(vertices.size());
    description.indices              = indices.data();
    description.indexCount           = static_cast<std::uint32_t>(indices.size());
    description.indexFormat          = engine::renderer::MeshIndexFormat::UInt32;
    description.vertexStrideBytes    = kVertexStride;
    description.vertexAttributes     = attributes.data();
    description.vertexAttributeCount = static_cast<std::uint32_t>(attributes.size());
    return description;
}

// The material palette: matte albedos with one polished accent; the unit
// prototypes carry white vertex color so the material's baseColor IS the
// drawn color. The commands borrow pointers into this table, so it is a
// function-local static (one stable instance for the whole run).
const std::array<engine::renderer::MeshMaterial, 6> &palette()
{
    static const std::array<engine::renderer::MeshMaterial, 6> materials = []()
    {
        std::array<engine::renderer::MeshMaterial, 6> built = {};
        constexpr float colors[6][3] = {
            {0.62f, 0.66f, 0.74f}, // slate
            {0.78f, 0.52f, 0.36f}, // terracotta
            {0.42f, 0.58f, 0.44f}, // moss
            {0.72f, 0.66f, 0.42f}, // sand
            {0.48f, 0.50f, 0.62f}, // dusk blue
            {0.86f, 0.86f, 0.90f}, // polished (metallic)
        };
        for (std::size_t index = 0; index < built.size(); ++index)
        {
            built[index].baseColor[0]    = colors[index][0];
            built[index].baseColor[1]    = colors[index][1];
            built[index].baseColor[2]    = colors[index][2];
            built[index].roughnessFactor = index == 5 ? 0.18f : 0.62f;
            built[index].metallicFactor  = index == 5 ? 0.85f : 0.04f;
        }
        return built;
    }();
    return materials;
}

} // namespace
} // namespace demo::physics_sandbox

int main(int argumentCount, char *arguments[])
{
    using namespace demo;
    using namespace demo::physics_sandbox;
    namespace physics_ns = engine::physics_rigid;

    // The engine's shared command line: --validate dry-runs the assembly
    // (no module code executes), --help prints the usage, and the staging
    // flags compose over the DEMO_* environment below.
    engine::ApplicationCommandLineOptions commandLine;
    std::string         commandLineError;
    if (!engine::parseApplicationCommandLine(argumentCount, arguments, commandLine, commandLineError))
    {
        std::cerr << "demo_physics_sandbox: " << commandLineError << "\n";
        return 2;
    }
    if (commandLine.helpRequested)
    {
        std::cout << engine::applicationCommandLineUsage("demo_physics_sandbox");
        return 0;
    }

    SandboxOptions options;
    std::string    optionsError;
    if (!sandboxOptionsFromEnvironment(options, optionsError))
    {
        std::cerr << "demo_physics_sandbox: " << optionsError << "\n";
        return 2;
    }
    std::vector<std::string> profilePathList;
    std::vector<std::string> stagedOverrides;
    if (!environment::readProfilePaths(profilePathList, optionsError)
        || !environment::readConfigurationOverrides(stagedOverrides, optionsError))
    {
        std::cerr << "demo_physics_sandbox: " << optionsError << "\n";
        return 2;
    }

    // The demo's requirements: the window/renderer/camera trio plus the
    // physics_rigid module that owns the scene's state of record.
    engine::ApplicationHostOptions hostOptions;
    hostOptions.requiredCapabilities = {"window", "renderer", "camera", "physics_rigid"};
    for (const std::string &profile : profilePathList)
    {
        hostOptions.configurationProfileFiles.push_back(profile);
    }
    hostOptions.configurationOverrides.insert(
        hostOptions.configurationOverrides.end(), stagedOverrides.begin(), stagedOverrides.end());
    harness::applyCommandLineToHostOptions(commandLine, hostOptions);
    if (commandLine.validateOnly)
    {
        engine::ApplicationHost validationHost;
        std::string             validationReport;
        const bool              valid = validationHost.validate(hostOptions, validationReport);
        std::cout << validationReport;
        std::cout << (valid ? "demo_physics_sandbox: validation passed\n" : "demo_physics_sandbox: validation failed\n");
        return valid ? 0 : 1;
    }

    engine::ApplicationHost host;
    std::string             startupReport;
    bool                    runFailed = false;
    if (!host.start(hostOptions, startupReport))
    {
        std::cerr << startupReport << "demo_physics_sandbox: the engine failed to start\n";
        return 1;
    }
    if (!startupReport.empty())
    {
        std::cout << startupReport;
    }
    {
        namespace window   = engine::window;
        namespace renderer = engine::renderer;
        namespace camera   = engine::camera;

        auto                               &context   = host.context();
        window::WindowCapability    &windowCapability   = context.acquireCapability<window::WindowCapability>();
        renderer::RenderCapability  &renderCapability   = context.acquireCapability<renderer::RenderCapability>();
        camera::CameraCapability    &cameraCapability   = context.acquireCapability<camera::CameraCapability>();
        physics_ns::PhysicsRigidCapability &physicsCapability
            = context.acquireCapability<physics_ns::PhysicsRigidCapability>();
        if (windowCapability.abi != window::windowCapabilityAbi
            || renderCapability.abi != renderer::renderCapabilityAbi
            || cameraCapability.abi != camera::cameraCapabilityAbi
            || physicsCapability.abi != physics_ns::physicsRigidCapabilityAbi)
        {
            std::cerr << "demo_physics_sandbox: capability ABI mismatch\n";
            host.stop();
            return 1;
        }

        // The physics-only self-test runs before any window exists: it
        // audits the solver, not the display path.
        if (options.selfTest)
        {
            std::string report;
            const bool  pass = runPhysicsSelfTest(physicsCapability, options, report);
            std::cout << "demo_physics_sandbox: " << report << "\n";
            host.stop();
            return pass ? 0 : 1;
        }

        // ---- window + renderer + camera ---------------------------------
        window::WindowDescription windowDescription;
        windowDescription.title  = "engine physics sandbox";
        windowDescription.width  = 1280;
        windowDescription.height = 720;
        window::WindowError windowError = window::WindowError::None;
        const window::WindowHandle windowHandle
            = windowCapability.createWindow(windowCapability.self, windowDescription, &windowError);
        if (windowHandle == window::invalidWindow)
        {
            std::cerr << "demo_physics_sandbox: window creation failed\n";
            host.stop();
            return 1;
        }
        windowCapability.pollEvents(windowCapability.self);

        renderer::RenderError renderError = renderer::RenderError::None;
        const renderer::RendererHandle rendererHandle
            = renderCapability.createRenderer(renderCapability.self, windowHandle, &renderError);
        if (rendererHandle == renderer::invalidRenderer)
        {
            std::cerr << "demo_physics_sandbox: renderer creation failed\n";
            windowCapability.destroyWindow(windowCapability.self, windowHandle);
            host.stop();
            return 1;
        }
        const std::string backendName = renderCapability.activeBackendName(renderCapability.self, rendererHandle);

        camera::CameraParameters cameraParameters;
        camera::CameraError      cameraError = camera::CameraError::None;
        const camera::CameraHandle cameraHandle
            = cameraCapability.createCamera(cameraCapability.self, &cameraParameters, &cameraError);
        cameraCapability.setProjection(cameraCapability.self, cameraHandle, camera::ProjectionType::Perspective,
            50.0f, 0.1f, 400.0f);
        cameraCapability.setLookAt(cameraCapability.self, cameraHandle,
            glm::value_ptr(glm::vec3(20.0f, 9.0f, 20.0f)), glm::value_ptr(glm::vec3(0.0f, 1.2f, 0.0f)),
            glm::value_ptr(glm::vec3(0.0f, 1.0f, 0.0f)));

        // ---- the world and the meshes ------------------------------------
        SpawnedWorld spawned;
        std::string  spawnError;
        if (!spawnWorld(physicsCapability, options, spawned, spawnError))
        {
            std::cerr << "demo_physics_sandbox: " << spawnError << "\n";
            cameraCapability.destroyCamera(cameraCapability.self, cameraHandle);
            renderCapability.destroyRenderer(renderCapability.self, rendererHandle);
            windowCapability.destroyWindow(windowCapability.self, windowHandle);
            host.stop();
            return 1;
        }

        bool meshesOk = true;
        engine::renderer::MeshHandle groundMesh  = engine::renderer::invalidMesh;
        engine::renderer::MeshHandle boxMesh     = engine::renderer::invalidMesh;
        engine::renderer::MeshHandle sphereMesh  = engine::renderer::invalidMesh;
        const auto uploadMesh = [&](engine::renderer::MeshDescription &description,
                                    engine::renderer::MeshHandle &outMesh, const char *what)
        {
            renderer::RenderError meshError = renderer::RenderError::None;
            outMesh = renderCapability.createMesh(renderCapability.self, rendererHandle, &description, &meshError);
            if (outMesh == engine::renderer::invalidMesh)
            {
                std::fprintf(stderr, "demo_physics_sandbox: %s upload failed (error %u)\n", what,
                    static_cast<std::uint32_t>(meshError));
                meshesOk = false;
            }
        };

        // The ground quad (the drawn twin of the physics half-space).
        {
            std::vector<SceneVertex> vertices;
            std::vector<std::uint32_t> indices;
            const float        half = 60.0f;
            const SceneVertex  groundVertices[4] = {
                {{-half, 0.0f, -half}, {0.0f, 1.0f, 0.0f}, {0.34f, 0.36f, 0.33f}, {0.0f, 0.0f}},
                {{-half, 0.0f,  half}, {0.0f, 1.0f, 0.0f}, {0.34f, 0.36f, 0.33f}, {0.0f, 1.0f}},
                {{ half, 0.0f,  half}, {0.0f, 1.0f, 0.0f}, {0.34f, 0.36f, 0.33f}, {1.0f, 1.0f}},
                {{ half, 0.0f, -half}, {0.0f, 1.0f, 0.0f}, {0.34f, 0.36f, 0.33f}, {1.0f, 0.0f}},
            };
            vertices.insert(vertices.end(), groundVertices, groundVertices + 4);
            indices.insert(indices.end(), {0u, 1u, 2u, 0u, 2u, 3u});
            engine::renderer::MeshDescription description = canonicalDescription(vertices, indices);
            uploadMesh(description, groundMesh, "ground quad");
        }
        // The unit cube: 24 verts (4 per face), outward winding, white so
        // the material palette colors it.
        {
            std::vector<SceneVertex> vertices;
            std::vector<std::uint32_t> indices;
            const float faces[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
            for (const float (&normal)[3] : faces)
            {
                const glm::vec3 n(normal[0], normal[1], normal[2]);
                const glm::vec3 tangent = std::abs(normal[1]) == 1.0f ? glm::vec3(1.0f, 0.0f, 0.0f)
                                                                      : glm::vec3(0.0f, 1.0f, 0.0f);
                const glm::vec3 bitangent = glm::cross(n, tangent);
                for (std::uint32_t corner = 0; corner < 4; ++corner)
                {
                    const float u = (corner == 1u || corner == 2u) ? 0.5f : -0.5f;
                    const float v = (corner >= 2u) ? 0.5f : -0.5f;
                    const glm::vec3 position = n * 0.5f + tangent * u + bitangent * v;
                    SceneVertex     vertex{};
                    vertex.position[0] = position.x;
                    vertex.position[1] = position.y;
                    vertex.position[2] = position.z;
                    vertex.normal[0]   = n.x;
                    vertex.normal[1]   = n.y;
                    vertex.normal[2]   = n.z;
                    vertex.color[0] = vertex.color[1] = vertex.color[2] = 1.0f;
                    vertex.uv[0]    = (corner == 1u || corner == 2u) ? 1.0f : 0.0f;
                    vertex.uv[1]    = (corner >= 2u) ? 1.0f : 0.0f;
                    vertices.push_back(vertex);
                }
                const std::uint32_t base = static_cast<std::uint32_t>(vertices.size()) - 4u;
                indices.insert(indices.end(), {base + 0u, base + 1u, base + 2u, base + 0u, base + 2u, base + 3u});
            }
            engine::renderer::MeshDescription description = canonicalDescription(vertices, indices);
            uploadMesh(description, boxMesh, "cube prototype");
        }
        // The unit sphere.
        {
            std::vector<SceneVertex> vertices;
            std::vector<std::uint32_t> indices;
            constexpr std::uint32_t kSegments = 24;
            constexpr std::uint32_t kBands    = 12;
            vertices.reserve((kSegments + 1u) * (kBands + 1u));
            for (std::uint32_t band = 0; band <= kBands; ++band)
            {
                const float latitude = glm::pi<float>() * (static_cast<float>(band) / static_cast<float>(kBands) - 0.5f);
                for (std::uint32_t segment = 0; segment <= kSegments; ++segment)
                {
                    const float azimuth = glm::two_pi<float>() * static_cast<float>(segment) / static_cast<float>(kSegments);
                    const glm::vec3 direction(std::cos(azimuth) * std::cos(latitude), std::sin(latitude),
                        std::sin(azimuth) * std::cos(latitude));
                    SceneVertex vertex{};
                    vertex.position[0] = direction.x * 0.5f;
                    vertex.position[1] = direction.y * 0.5f;
                    vertex.position[2] = direction.z * 0.5f;
                    vertex.normal[0]   = direction.x;
                    vertex.normal[1]   = direction.y;
                    vertex.normal[2]   = direction.z;
                    vertex.color[0] = vertex.color[1] = vertex.color[2] = 1.0f;
                    vertex.uv[0] = static_cast<float>(segment) / static_cast<float>(kSegments);
                    vertex.uv[1] = static_cast<float>(band) / static_cast<float>(kBands);
                    vertices.push_back(vertex);
                }
            }
            for (std::uint32_t band = 0; band < kBands; ++band)
            {
                for (std::uint32_t segment = 0; segment < kSegments; ++segment)
                {
                    const std::uint32_t a = band * (kSegments + 1u) + segment;
                    const std::uint32_t b = a + 1u;
                    const std::uint32_t c = a + (kSegments + 1u);
                    const std::uint32_t d = c + 1u;
                    indices.insert(indices.end(), {a, c, b, b, c, d});
                }
            }
            engine::renderer::MeshDescription description = canonicalDescription(vertices, indices);
            uploadMesh(description, sphereMesh, "sphere prototype");
        }
        if (!meshesOk)
        {
            cameraCapability.destroyCamera(cameraCapability.self, cameraHandle);
            renderCapability.destroyRenderer(renderCapability.self, rendererHandle);
            windowCapability.destroyWindow(windowCapability.self, windowHandle);
            host.stop();
            return 1;
        }

        const std::uint32_t bodyTotal  = static_cast<std::uint32_t>(spawned.bodies.size());
        std::cout << "demo_physics_sandbox: backend '" << backendName << "', " << bodyTotal
                  << " bodies (boxes + spheres) on a ground plane, seed " << options.seed << "\n";

        // ---- the frame loop ----------------------------------------------
        const double frameDelta = 1.0 / 30.0;
        auto         lastWallClock = std::chrono::steady_clock::now();
        const std::int64_t maxFps
            = context.configurationIntegerInSection("engine", "max_fps").value_or(60);
        const bool headless = backendName.find("headless") != std::string::npos;
        const bool presentedPacing = renderCapability.waitsForPresentation != nullptr
            && renderCapability.waitsForPresentation(renderCapability.self, rendererHandle);
        engine::FramePacer framePacer;
        harness::FrameTimingRecorder frameTiming;
        frameTiming.setAutoFlushPath(options.frameTimesPath);
        std::vector<window::WindowEvent> eventBuffer(64);

        double monitorRefreshHz = 0.0;
        if (windowCapability.getWindowAttributes != nullptr)
        {
            window::WindowAttributes windowAttributes;
            if (windowCapability.getWindowAttributes(windowCapability.self, windowHandle, &windowAttributes))
            {
                monitorRefreshHz = windowAttributes.monitorRefreshRateHz;
            }
        }
        const double effectiveTargetHz = harness::applyFramePaceTarget(
            framePacer, !headless, std::max<std::int64_t>(maxFps, 0), presentedPacing, monitorRefreshHz,
            "demo_physics_sandbox");
        (void)effectiveTargetHz;

        if (!headless)
        {
            std::cout << "demo_physics_sandbox: controls - Escape quits, F12 saves a screenshot\n";
            if (!options.screenshotPath.empty())
            {
                std::cout << "demo_physics_sandbox: DEMO_SCREENSHOT is a headless-run hook and is ignored on this "
                             "windowed run (use F12)\n";
            }
        }

        std::uint32_t framesRendered = 0;
        const std::uint32_t totalFrames = headless ? options.frames : 0u;
        bool          screenshotTaken = options.screenshotPath.empty();
        const std::uint32_t screenshotFrame
            = options.screenshotFrame == 0xffffffffu ? totalFrames - 1u : options.screenshotFrame;
        double        simSeconds   = 0.0;
        const bool    windowedRun  = !headless;
        bool          screenshotQueued = false;
        std::uint64_t screenshotIndex  = 0;
        // Rolling wall-clock window for the periodic stats line (the same
        // convention the lighting demo's rate prints use).
        auto          statsWindowStart  = std::chrono::steady_clock::now();
        std::uint64_t statsWindowFrames = 0;

        // Per-frame scratch: the batched body-state read and the command
        // stores (reserved once; the commands borrow the matrix store's
        // slots until the frame is submitted).
        std::vector<physics_ns::BodyHandle> bodyHandles(bodyTotal);
        std::vector<physics_ns::BodyState>  bodyStates(bodyTotal);
        for (std::uint32_t index = 0; index < bodyTotal; ++index)
        {
            bodyHandles[index] = spawned.bodies[index].body;
        }
        std::vector<glm::mat4>                  matrixStore;
        std::vector<engine::renderer::RenderDrawCommand> drawCommands;
        matrixStore.reserve(1u + bodyTotal);
        drawCommands.reserve(1u + bodyTotal);

        for (; windowedRun || framesRendered < totalFrames + options.warmupFrames;)
        {
            if (windowCapability.shouldClose(windowCapability.self, windowHandle))
            {
                break;
            }
            frameTiming.beginFrame();
            windowCapability.pollEvents(windowCapability.self);
            harness::drainWindowEvents(windowCapability, windowHandle, eventBuffer,
                [&](const window::WindowEvent &event)
                {
                    if (event.kind == window::WindowEventKind::KeyPressed && event.key == window::Key::F12)
                    {
                        screenshotQueued = true;
                    }
                });
            if (windowCapability.isKeyDown != nullptr
                && windowCapability.isKeyDown(windowCapability.self, windowHandle, window::Key::Escape))
            {
                std::cout << "demo_physics_sandbox: escape pressed\n";
                break;
            }
            if (screenshotQueued)
            {
                screenshotQueued = false;
                std::string writtenPath;
                const std::string request
                    = environment::timestampedScreenshotPath("screenshot_physics_sandbox", screenshotIndex++);
                if (harness::exportScreenshot(context, windowCapability, windowHandle, renderCapability,
                        rendererHandle, request, writtenPath))
                {
                    std::cout << "demo_physics_sandbox: F12 screenshot written to " << writtenPath << "\n";
                }
                else
                {
                    std::cerr << "demo_physics_sandbox: F12 screenshot export failed for backend '" << backendName
                              << "'\n";
                }
            }

            const auto   now             = std::chrono::steady_clock::now();
            const double wallDeltaSeconds = std::min(0.25, std::chrono::duration<double>(now - lastWallClock).count());
            lastWallClock                = now;
            const double deltaSeconds    = headless ? frameDelta : wallDeltaSeconds;

            // The orbiting camera: a slow circle over the drop zone.
            simSeconds += deltaSeconds;
            {
                const double angle  = 0.9 + simSeconds * 0.06;
                const double radius = 26.0;
                const glm::vec3 eye(static_cast<float>(std::cos(angle) * radius), 9.0f,
                    static_cast<float>(std::sin(angle) * radius));
                cameraCapability.setLookAt(cameraCapability.self, cameraHandle, glm::value_ptr(eye),
                    glm::value_ptr(glm::vec3(0.0f, 1.2f, 0.0f)), glm::value_ptr(glm::vec3(0.0f, 1.0f, 0.0f)));

                std::uint32_t windowWidth  = 0;
                std::uint32_t windowHeight = 0;
                windowCapability.getSize(windowCapability.self, windowHandle, &windowWidth, &windowHeight);
                if (windowWidth == 0 || windowHeight == 0)
                {
                    windowWidth  = 1280;
                    windowHeight = 720;
                }
                camera::ViewState viewState;
                cameraCapability.viewState(cameraCapability.self, cameraHandle, windowWidth, windowHeight, &viewState);
                renderCapability.setViewport(renderCapability.self, rendererHandle, windowWidth, windowHeight);
                renderer::CameraMatrices cameraMatrices{};
                std::memcpy(cameraMatrices.view, viewState.view, sizeof(cameraMatrices.view));
                std::memcpy(cameraMatrices.projection, viewState.projection, sizeof(cameraMatrices.projection));
                std::memcpy(cameraMatrices.position, viewState.position, sizeof(cameraMatrices.position));
                renderCapability.setCamera(renderCapability.self, rendererHandle, &cameraMatrices);
            }

            const bool warmupFrame = headless && framesRendered < options.warmupFrames;

            // The world advances in whole fixed steps (the module's
            // deterministic-stepping contract); the batched state read feeds
            // the draw list.
            (void)physicsCapability.simulate(physicsCapability.self, spawned.world, deltaSeconds);
            const std::uint32_t resolved = physicsCapability.copyBodyStates(physicsCapability.self, spawned.world,
                bodyHandles.data(), static_cast<std::uint32_t>(bodyHandles.size()), bodyStates.data());
            if (resolved != bodyTotal)
            {
                std::cerr << "demo_physics_sandbox: body state read resolved " << resolved << " of " << bodyTotal
                          << " bodies\n";
                runFailed = true;
                break;
            }

            drawCommands.clear();
            matrixStore.clear();
            matrixStore.push_back(glm::mat4(1.0f)); // the ground quad's identity transform
            {
                engine::renderer::RenderDrawCommand ground;
                ground.mesh        = groundMesh;
                ground.modelMatrix = &matrixStore.back()[0][0];
                ground.material    = &palette()[0];
                drawCommands.push_back(ground);
            }
            for (std::uint32_t index = 0; index < bodyTotal; ++index)
            {
                const physics_ns::BodyState &state = bodyStates[index];
                const glm::dvec3 position(state.transform.position.x, state.transform.position.y,
                    state.transform.position.z);
                const glm::quat rotation(state.transform.rotation.w, state.transform.rotation.x,
                    state.transform.rotation.y, state.transform.rotation.z);
                const SandboxBody &rendered = spawned.bodies[index];
                const glm::mat4    transform = glm::translate(glm::mat4(1.0f), glm::vec3(position))
                    * glm::mat4_cast(rotation)
                    * glm::scale(glm::mat4(1.0f), glm::vec3(rendered.scaleX, rendered.scaleY, rendered.scaleZ));
                matrixStore.push_back(transform);
                engine::renderer::RenderDrawCommand command;
                command.mesh        = rendered.prototypeSlot == 0u ? boxMesh : sphereMesh;
                command.modelMatrix = &matrixStore.back()[0][0];
                command.material    = &palette()[rendered.materialSlot];
                drawCommands.push_back(command);
            }

            if (warmupFrame)
            {
                // Converge-only frame: the solver stepped (the simulate call
                // above); skip the draw.
                ++framesRendered;
                (void)framePacer.pace(&host.kernel().profiler());
                continue;
            }

            renderer::FrameParameters frameParameters{};
            frameParameters.clearColor[0] = 0.012f;
            frameParameters.clearColor[1] = 0.014f;
            frameParameters.clearColor[2] = 0.028f;
            frameParameters.clearColor[3] = 1.0f;
            frameTiming.markUpdateDone();
            renderCapability.beginFrame(renderCapability.self, rendererHandle, &frameParameters);
            renderCapability.drawMeshes(renderCapability.self, rendererHandle, drawCommands.data(),
                static_cast<std::uint32_t>(drawCommands.size()));
            renderer::FrameStatistics frameStats{};
            renderCapability.frameStatistics(renderCapability.self, rendererHandle, &frameStats);
            if (frameStats.gpuTimingAvailable)
            {
                frameTiming.recordGpuMilliseconds(frameStats.gpuFrameMilliseconds);
            }
            renderCapability.endFrame(renderCapability.self, rendererHandle);
            frameTiming.markDrawDone();

            if (!screenshotTaken && static_cast<std::uint32_t>(framesRendered - options.warmupFrames)
                    == screenshotFrame)
            {
                std::string writtenPath;
                screenshotTaken = harness::exportScreenshot(context, windowCapability, windowHandle,
                    renderCapability, rendererHandle, options.screenshotPath, writtenPath);
                if (screenshotTaken)
                {
                    std::cout << "demo_physics_sandbox: screenshot written to " << writtenPath << "\n";
                }
                else
                {
                    std::cerr << "demo_physics_sandbox: screenshot export failed for backend '" << backendName
                              << "'\n";
                }
            }

            const std::uint32_t renderedFrame = framesRendered - options.warmupFrames;
            ++framesRendered;
            ++statsWindowFrames;
            if (options.statsEveryFrames != 0 && renderedFrame > 0 && renderedFrame % options.statsEveryFrames == 0)
            {
                physics_ns::WorldStatistics statistics;
                if (physicsCapability.worldStatistics(physicsCapability.self, spawned.world, &statistics))
                {
                    const auto   now2         = std::chrono::steady_clock::now();
                    const double windowSeconds = std::chrono::duration<double>(now2 - statsWindowStart).count();
                    const double framesPerSecond
                        = windowSeconds > 0.0 ? static_cast<double>(statsWindowFrames) / windowSeconds : 0.0;
                    statsWindowStart  = now2;
                    statsWindowFrames = 0;
                    char fpsText[16];
                    std::snprintf(fpsText, sizeof(fpsText), "%.1f", framesPerSecond);
                    std::cout << "demo_physics_sandbox: frame " << renderedFrame << " | " << fpsText << " fps | steps "
                              << statistics.stepsSimulated << ", awake " << statistics.awakeBodyCount << ", contacts "
                              << statistics.contactPairCount << ", step " << statistics.lastStepMilliseconds << " ms\n";
                }
            }
            (void)framePacer.pace(&host.kernel().profiler());
        }

        std::cout << frameTiming.summary();
        if (!options.frameTimesPath.empty())
        {
            if (frameTiming.writeCsv(options.frameTimesPath))
            {
                std::cout << "demo_physics_sandbox: frame timings written to " << options.frameTimesPath << "\n";
            }
            else
            {
                std::cerr << "demo_physics_sandbox: could not write frame timings to " << options.frameTimesPath << "\n";
            }
        }

        destroyWorld(physicsCapability, spawned);
        renderCapability.destroyMesh(renderCapability.self, rendererHandle, groundMesh);
        renderCapability.destroyMesh(renderCapability.self, rendererHandle, boxMesh);
        renderCapability.destroyMesh(renderCapability.self, rendererHandle, sphereMesh);
        cameraCapability.destroyCamera(cameraCapability.self, cameraHandle);
        renderCapability.destroyRenderer(renderCapability.self, rendererHandle);
        windowCapability.destroyWindow(windowCapability.self, windowHandle);
    }
    host.stop();
    return runFailed ? 1 : 0;
}
