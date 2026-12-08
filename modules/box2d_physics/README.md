# box2d_physics module

Godot 4.8 module that integrates [Box2D](https://github.com/erincatto/box2d) (Erin Catto's
Box2D v3, C API) as a native `PhysicsServer2D` backend.

Select it per project with:

```ini
[physics]

2d/physics_engine="Box2D"
```

Or in the editor: **Project Settings > Physics > 2D > Physics Engine = Box2D**.

The vendored library lives in `thirdparty/box2d` and is compiled from source directly into
the engine (no extra runtime library). The width-8 contact solver translation unit is
compiled with AVX2 enabled and selected at runtime when the CPU supports it.

## What is implemented

- **Shapes:** world boundary, separation ray, segment, circle, rectangle, capsule, convex
  polygon (up to 8 vertices, Box2D's polygon limit), concave polygon (segment soup).
- **Bodies:** static, kinematic, rigid and rigid-linear (fixed rotation), sleeping, collision
  layers/masks, collision exceptions, CCD (Box2D bullet mode), mass/inertia/center of mass,
  friction/bounce, damping, gravity scale, contact reporting, force integration callbacks.
- **Areas:** gravity/damping parameters, monitorable flags, body and area monitor callbacks.
- **Joints:** pin (Box2D revolute; angular limits and motor), groove (Box2D prismatic with
  limits), damped spring (Box2D distance joint with spring).
- **Queries:** `intersect_ray`, `intersect_point`, `intersect_shape`, `cast_motion`,
  `collide_shape`, `get_rest_info`, `shape_collide`, `body_collide_shape`.
- **Character motion:** `body_test_motion` (used by `CharacterBody2D.move_and_slide()`), with
  capsule depenetration recovery and separation ray support.

The 2D server runs on the main thread. `physics/2d/run_on_separate_thread` is ignored, and
Box2D worker threads are disabled because the module does not install a task scheduler.

## Project settings

| Setting | Default | Description |
| --- | --- | --- |
| `physics/box2d_physics_2d/simulation/sub_step_count` | `4` | Box2D solver sub-steps per physics tick. |
| `physics/box2d_physics_2d/simulation/worker_threads` | `0` | Reserved; currently must stay `0`. |
| `physics/box2d_physics_2d/motion_queries/recovery_iterations` | `4` | Depenetration iterations for capsule motion queries. |
| `physics/box2d_physics_2d/motion_queries/recovery_amount` | `0.4` | Fraction of each recovery correction applied. |

## Limitations

- One-way collision (`body_set_shape_as_one_way_collision`) is not supported; it logs a
  warning once and is ignored.
- Area gravity and damping overrides are stored but not applied to bodies. The default area
  gravity works (`physics/2d/default_gravity` / `default_gravity_vector`).
- Convex polygons are limited to 8 vertices by Box2D; larger shapes are ignored with a warning.
- Concave polygons are created as one Box2D segment shape per segment. This is correct for
  static world collision but expensive for very large segment soups and not recommended for
  moving bodies.
- World boundary shapes are approximated by a large oriented box (1000 units half-size).
- `JOINT_PARAM_BIAS` / `JOINT_PARAM_MAX_BIAS` are ignored; `JOINT_PARAM_MAX_FORCE` is used as
  the pin joint motor's maximum torque.
- Collision priority is stored but ignored; CCD modes cast-ray/cast-shape both map to Box2D's
  bullet mode.
- `shape_collide()` ignores the motion arguments (static overlap test only).
- `collide_shape()` / `get_rest_info()` return approximate closest-point contacts.

## Testing

```sh
godot --headless --path modules/box2d_physics/tests/smoke_test --quit-after 3000
```

The test project forces `physics/2d/physics_engine="Box2D"` and checks rigid body settling,
area monitoring, contacts, ray/shape queries, a capsule `CharacterBody2D`, pin/groove/damped
spring joints, concave segment collision and world boundary collision.

## License

Box2D is MIT licensed; its license is included in `thirdparty/box2d/LICENSE` and recorded in
`COPYRIGHT.txt`. The module itself follows the engine's MIT license.
