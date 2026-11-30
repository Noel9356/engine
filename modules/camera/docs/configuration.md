# camera configuration

All keys live in the `[camera]` section. Defaults ship in `config.toml`; the application config (or a profile) may override them.

The `config_keys` list in `module.toml` documents the section's keys and the kernel feeds them into its unknown-key validation, so keys the module recognizes are not reported as unknown.

Every value is read once per `loadCameraDefaults()` (in `construct()`, and again whenever a `ConfigurationReloadedEvent` touches `camera.*` keys). A value outside its documented range is reported on stderr and ignored — the built-in default stays active; nothing is clamped. Keys are listed alphabetically.

| Key | Type | Valid range (validated in `loadCameraDefaults()`) | Default (`config.toml`) | Effect |
| --- | --- | --- | --- | --- |
| `camera.far_z` | float | finite, `(0, 1.0e9]` | `100.0` | Default far-plane distance. Independently of the range check, `far_z` must exceed `near_z`; otherwise the module warns and uses `max(built-in far plane, near_z + 1)`. |
| `camera.fly_movement_follows_pitch` | bool | - | `true` | Fly-mode movement plane: `true` moves the forward axis along the full pitched view direction (free-flight convention - looking down and pressing forward dives), `false` walks the orientation basis's horizontal plane (first-person convention - pitch only steers the gaze, Space/Ctrl ride the height axis). Orbit and `Fixed` modes ignore it. |
| `camera.fov_degrees` | float | finite, exclusive `(0.1, 179)` | `55.0` | Default vertical FOV in degrees for perspective cameras (the hard clamp bounds every camera's FOV, endpoints excluded). |
| `camera.look_down_key` | string | a window key name | `"down"` | Look-down key binding; see the key-binding section below the table. |
| `camera.look_left_key` | string | a window key name | `"left"` | As above. |
| `camera.look_right_key` | string | a window key name | `"right"` | As above. |
| `camera.look_speed` | float | finite, `(0, 3600]` | `60.0` | Rotation speed in degrees per second for axis-driven look input. |
| `camera.look_up_key` | string | a window key name | `"up"` | As above. |
| `camera.max_delta_seconds` | float | finite, `(0, 5]` | `0.25` | Upper clamp (seconds) applied to `update()`'s `deltaSeconds`, so a pause or debugger break cannot teleport the camera. |
| `camera.maximum_cameras` | integer | 1 - 65536 | `256` | Maximum simultaneously live camera records. Existing cameras survive a lower hot-reloaded limit; new cameras are refused until the live count drops below it. |
| `camera.mode` | string | `"fly"`, `"orbit"`, or `"fixed"` | `"fly"` | Default `CameraControlMode` for newly created cameras. An unknown value prints `unknown [camera] mode ...` and falls back to `"fly"`. |
| `camera.mouse_sensitivity` | float | finite, `(0, 100]` | `0.11` | Degrees of rotation per pixel of mouse movement. |
| `camera.move_backward_key` | string | a window key name | `"s"` | As above. |
| `camera.move_down_key` | string | a window key name | `"left_control"` | As above. |
| `camera.move_forward_key` | string | a window key name | `"w"` | As above. |
| `camera.move_left_key` | string | a window key name | `"a"` | As above. |
| `camera.move_right_key` | string | a window key name | `"d"` | As above. |
| `camera.move_speed` | float | finite, `(0, 1.0e6]` | `4.0` | Fly-mode movement speed in units per second (`defaultMoveSpeed_`). |
| `camera.move_up_key` | string | a window key name | `"space"` | As above. |
| `camera.near_z` | float | finite, `(0, 1.0e6]` | `0.1` | Default near-plane distance in world units. |
| `camera.orbit_distance` | float | finite, `(0, 1.0e8]` | `6.0` | Initial orbit radius for orbit cameras without an explicit pose. |
| `camera.orbit_mouse_look` | bool | - | `false` | Orbit-mode mouse look: `true` applies the mouse deltas to yaw/pitch while orbiting, with the move axes keeping their rotation role; `false` keeps the keys-only orbit rotation convention. `Fixed` mode ignores it. |
| `camera.orbit_zoom_in_key` | string | a window key name | `"space"` | As above. |
| `camera.orbit_zoom_out_key` | string | a window key name | `"left_control"` | As above. |
| `camera.orbit_zoom_speed` | float | finite, `(0, 1.0e6]` | `4.0` (tracks `move_speed`) | Radius change per second of zoom input in orbit mode. Reset to the resolved `move_speed` before the key is read, so with no key present it follows `move_speed`. |
| `camera.orthographic_height` | float | finite, `(0, 1.0e8]` | `10.0` | Vertical half-extent of the orthographic frustum. |
| `camera.pitch_limit_degrees` | float | finite, exclusive `(0, 90)` | `89.0` | Pitch clamp in degrees for both axes of look rotation. |
| `camera.sprint_key` | string | a window key name | `"left_shift"` | Sprint key binding; see the key-binding section below the table. |
| `camera.sprint_multiplier` | float | finite, `(0, 100]` | `3.0` | Fly-speed multiplier while the sprint input is held. |

## Key bindings

The thirteen `*_key` entries form one keyboard vocabulary shared by every host that turns raw key state into `CameraInputState` values.

The camera module owns that interpretation in `include/engine/camera/input_mapping.hpp`: `loadCameraKeyBindings(ParticipantContext&)` reads the thirteen keys into a `CameraKeyBindings` (each axis gets its positive and negative key, zoom the orbit zoom pair, sprint the sprint key), and `sampleKeyboardInput(bindings, isKeyDown)` maps held keys onto an input sample.

Each entry must name a key from the window module's stable name table (`include/engine/window/key_names.hpp`, for example `"w"`, `"space"`, `"left_control"`, `"page_up"`). An unknown name is reported on stderr and keeps the built-in binding, and a `Key::Unknown` binding disables its axis.

The demo harness (`demos/common/demo_camera_input.hpp`) loads the bindings from configuration and feeds its window keys through `sampleKeyboardInput`, so rebinding a key in config moves the demo controls. The camera capability itself stays input-abstract: `update` still consumes `CameraInputState`, never raw keys.

## Out-of-range / invalid values

Failures leave the built-in default in place and report on stderr.

Each scalar key is validated with an explicit range check; failures print a `camera module: ignoring [camera] ...` message on stderr (for `mode`: `unknown [camera] mode ...`) and leave the built-in default in place. The `*_key` entries report an unknown name with `camera module: ignoring [camera] <key>; '<name>' is not a window key name`. The `far_z <= near_z` case is also repaired at load time, not just at camera creation.

`module.toml` `config_keys` mirrors the keys above, and the kernel feeds that list into its unknown-key validation.

Note that all of these are defaults for *new* cameras. A `ConfigurationReloadedEvent` refreshes them, but cameras that already exist keep their current settings.
