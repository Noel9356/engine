# The physics sandbox demo: the physics_rigid module driving the scene, the
# renderer drawing what the solver poses. The demo's own configuration keys
# (source/main.cpp) ride DEMO_* environment variables; the engine.toml below
# carries the kernel-facing sections (trust, window, module defaults).

engine_add_application(
    demo_physics_sandbox
    SOURCES
    source/main.cpp
    ../common/demo_harness.cpp
    ../common/demo_environment.cpp
    INCLUDE_DIRECTORIES
    "${CMAKE_CURRENT_SOURCE_DIR}/../common"
    CAPABILITIES
    window
    renderer
    camera
    physics_rigid
    LIBRARIES
    engine_dep_glm
    CONFIG_DIRECTORY
    "${CMAKE_CURRENT_SOURCE_DIR}/config"
)
