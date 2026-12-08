# Box3D physics module

This module integrates [Box3D](https://github.com/erincatto/box3d), Erin Catto's 3D
rigid body engine, into Godot as a built-in `PhysicsServer3D` backend.

Select it per project with:

```
physics/3d/physics_engine = "Box3D"
```

or via **Project Settings > Physics > 3D > Physics Engine**.

The module registers itself at the `SERVERS` initialization level and does not
change the default physics engine. Projects that don't opt in keep using
GodotPhysics3D.

## Layout

| File | Purpose |
| --- | --- |
| `config.py`, `SCsub` | SCons build integration. Compiles `thirdparty/box3d/src/*.c` as C and the module sources as C++. |
| `register_types.cpp` | Registers the server as `Box3D` and installs Box3D logging/assert hooks. |
| `box3d_physics_server_3d.*` | `PhysicsServer3D` implementation: RID ownership, all server entry points. |
| `box3d_space_3d.*` | One `b3WorldId` per space, stepping, sensor event dispatch, debug contacts. |
| `box3d_body_3d.*` | Bodies: modes, mass properties, state, contact reporting, callbacks. |
| `box3d_area_3d.*` | Areas, implemented as static sensor bodies; body/area monitor callbacks. |
| `box3d_collision_object_3d.*` | Shared body/area base: shape instances, filters, native body/shape creation. |
| `box3d_shape_3d.*` | Shape data conversion (box, sphere, capsule, cylinder, convex, concave, heightmap, boundary, ray). |
| `box3d_direct_body_state_3d.*` | `PhysicsDirectBodyState3D` implementation. |
| `box3d_direct_space_state_3d.*` | Ray/shape/point queries built on Box3D world queries. |
| `box3d_motion_test.cpp` | `body_test_motion()` / `move_and_slide()` support. |
| `box3d_joint_3d.*` | Pin, hinge, slider, cone-twist and (approximated) 6-DOF joints. |

## Box3D version

The engine is vendored in `thirdparty/box3d` (upstream commit
`c49bcc63b0a4adabab43042cdcafd6cf9d5cedf3`, runtime version 0.2.0, MIT).

To update it, replace `thirdparty/box3d/include` and `thirdparty/box3d/src`
with the new upstream tree and check the notes below. Public API churn between
Box3D releases is expected while the engine is pre-1.0.

## Build notes

* Box3D is C17. MSVC is told to use `/std:c11` for the vendored translation
  units because `_Alignas` is not available in MSVC's default C dialect.
* `wide8.c` (AVX2 kernels) requires `/arch:AVX2` for the whole target on MSVC,
  which would make Godot binaries require AVX2. The module therefore defines
  `BOX3D_DISABLE_AVX2` on MSVC and uses the SSE2 width-4 path instead.
* Double-precision Godot builds (`precision=double`) also define
  `BOX3D_DOUBLE_PRECISION`, because it changes the Box3D ABI.
* The physics thread setting is honored only as a command-queue wrapper. The
  backend currently forces Godot's physics thread to stay on the main thread
  (see limitations).

## Project settings

| Setting | Default | Meaning |
| --- | --- | --- |
| `physics/box3d_physics_3d/simulation/sub_step_count` | `4` | Box3D sub-steps per simulation step. |
| `physics/box3d_physics_3d/simulation/worker_threads` | `0` | Box3D internal worker threads (`0` = single-threaded stepping). |
| `physics/box3d_physics_3d/motion_queries/recovery_iterations` | `4` | Depenetration iterations in `body_test_motion()`. |
| `physics/box3d_physics_3d/motion_queries/recovery_amount` | `0.4` | Fraction of the penetration correction applied per iteration. |

## Supported

* Rigid, kinematic and static bodies, `RIGID_LINEAR`, gravity scale, damp modes,
  CCD (`bullet`), sleeping, collision priorities, user callbacks.
* Box, sphere, capsule, cylinder (tessellated hull), convex polygon, concave
  polygon (triangle mesh), heightmap (converted to a triangle mesh so Godot's
  centered layout is preserved), world boundary (large oriented box) and
  separation ray shapes.
* Multiple shapes per body/area, per-shape transforms (baked where Box3D requires
  it), shape filters, collision exceptions.
* Areas with body and area monitoring callbacks.
* Contact reporting through `max_contacts_reported` and
  `PhysicsDirectBodyState3D`.
* Ray casts, point overlap, shape overlap, shape casts and rest info queries.
* `body_test_motion()` / `move_and_slide()` for capsule characters, including
  depenetration and separation ray support.
* Pin, hinge, slider, cone-twist joints and a free-spherical approximation of the
  generic 6-DOF joint.
* Area gravity/damping parameters are stored and the space's default area drives
  world gravity.

## Smoke test

The module ships a headless smoke test project in `tests/smoke_test/`. Run it with a
built editor or template binary:

```sh
godot --headless --path modules/box3d_physics/tests/smoke_test --quit-after 1500
```

It selects `physics/3d/physics_engine = "Box3D"` and covers a rigid body resting on a box
floor, area body monitoring and area-to-area monitoring, `intersect_ray` and
`intersect_shape`, `CharacterBody3D.move_and_slide()` with floor detection, pin and hinge
joints, a concave (triangle mesh) floor and a height map floor. Every case prints `PASS` or
`FAIL`, and the process exits non-zero if any check fails.

## Limitations

These are known gaps of this first port; they are reported at runtime with
`WARN_PRINT_ONCE` where applicable:

* **Soft bodies are not simulated.** `SoftBody3D` nodes get a stub RID and the
  related server calls are no-ops.
* **Generic 6-DOF joints are approximated by a free spherical joint.** Per-axis
  limits, springs and motors are ignored. Pin joint bias/damping/impulse clamp
  and hinge/slider softness/restitution/relaxation are not supported either.
* **Area gravity and damping overrides are not applied per body.** Box3D has a
  single world gravity; only the space's default area controls it.
* **Partial linear axis locks are ignored.** Locking all three angular axes maps
  to `fixedBodyRotation`.
* **Mesh and heightmap shapes are static-only** (a Box3D restriction). A
  heightmap body cannot change its body mode.
* **Mesh and heightmap shapes cannot be used as query shapes** (`intersect_shape`,
  `cast_motion`, `body_test_motion`), and heightmap `CollisionShape3D` local
  transforms are ignored.
* **Collision exceptions do not affect queries**, matching Box3D's query filter
  model. They also never disable area monitoring.
* **Debug contacts and debug collision shapes** are limited to point pairs; there
  is no shape-level debug drawing yet.
* **The physics server does not run on a separate thread.** Setting
  `physics/3d/run_on_separate_thread` is ignored with a warning, because the
  event/callback dispatch is not thread-safe yet. Set
  `physics/box3d_physics_3d/simulation/worker_threads` to use Box3D's internal
  worker threads during a step instead.
* `space_set_param()` values are stored but only contact recycle radius and
  solver sub-step count are forwarded to Box3D.
* `body_get_direct_state()` and `space_get_direct_state()` follow the usual
  "physics processing only" window.
