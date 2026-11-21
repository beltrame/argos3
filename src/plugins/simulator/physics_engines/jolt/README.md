# Jolt physics engine plugin

A 3D dynamics physics engine based on
[Jolt Physics](https://github.com/jrouwe/JoltPhysics) (MIT license,
the engine used by Godot 4 and many commercial games), following the
same architecture as the dynamics3d (Bullet) plugin.

## Building

The plugin is disabled by default because Jolt is downloaded (pinned
tag v5.2.0) and built at configure time, which requires network
access:

    cmake -DARGOS_BUILD_JOLT=ON ../src

Jolt is built with `CROSS_PLATFORM_DETERMINISTIC=ON` and statically
linked into the plugin.

## Usage

```xml
<physics_engines>
  <jolt id="jolt" iterations="10" threads="1">
    <floor height="0" friction="1.0" />
    <gravity g="9.81" />
  </jolt>
</physics_engines>
```

With `threads="1"` (the default) stepping is single-threaded and the
simulation is bitwise deterministic across runs (verified by the
`jolt_determinism` test). `iterations` sets the physics sub-steps per
simulation tick; keep the sub-step at or below 0.01 s. Without the
`<gravity>` plugin bodies float, mirroring dynamics3d.

Run `argos3 -q jolt` for the full configuration reference.

The engine works in the ARGoS coordinate system directly (z up); no
axis conversion is needed. Ray casts (`CheckIntersectionWithRay`) are
served by Jolt's narrow-phase query, so ray-based sensors work.

## Supported entities

- **box**, **cylinder**: static or dynamic bodies (`movable`, `mass`
  attributes), shapes shared through `CJoltShapeManager`.
- **Bunker**: a body on Jolt's vehicle constraint (sprung wheel contacts). The
  rigid hull is the track outline of the AgileX "major dimensions" drawing,
  inset by 3 cm, with the 90 mm chassis clearance; 150 kg. Per track a front
  idler, three road wheels and the bottom run between them, the rear sprocket,
  and contacts on the front and rear belt runs, all on springs and driven at
  the belt speed; each belt is a speed servo limited by 650 W and, contact by
  contact, by friction (0.75) times load (`jolt_bunker_drive.cpp`). Contacts
  of the hull's belt region move with their own track's belt (along the belt,
  never sideways; each track keeps its own contact manifolds, since Jolt's
  manifold reduction would merge the two tracks' contacts into one that can
  carry only one speed). Known limitation: it climbs 0.10 m steps at 0.5 and
  1.5 m/s and 0.17 m at 1.5 m/s, but stalls nose-up (about 40 degrees) on a
  0.17 m step at 0.5 m/s: the bottom run teeters on the edge with the centre
  of mass behind it, where the real belt and bogie springs let the front land
  on the upper level.
  Turning slips 1-2 % (less than real skid steering). Sideways, every track
  contact resists with the coefficient of lateral resistance of rubber tracks
  on hard ground (0.65; Wong), not with its grip along the track: with full
  grip sideways the track could not slide off a rail head it stood beside, and
  the robot could not turn on the spot there.
  Standing astride a rail (SubT finals: head 7 cm above the bed, 11 cm above
  the floor, sides 77-87 degrees) it cannot spin on the spot further than
  about 30 degrees from the rail: the head then lies under the diagonally
  opposite track-end corners, where the drawing's belt is lower than the head
  (approach run 42 degrees, departure run 19 degrees), and a belt side cannot
  climb a near-vertical face. This is the real robot's geometry, not a model
  defect; it drives straight over the rail at that angle forward or back.
  Pushed head-on into a vertical wall the front belt climbs it and can roll
  the robot over backward (as the old box body does).
- **Bunker Mini, Scout Mini, Spot**: dynamic single-body approximations
  with contact-driven roll and pitch. Differential commands set linear and
  angular contact-surface velocities; Jolt supplies traction bounded by friction
  and normal load. The motor does not overwrite chassis velocities or propel
  an airborne robot. Bodies inherit `default_friction` and enable enhanced
  internal-edge removal for triangle-mesh terrain. These are not articulated
  wheel, suspension, or leg models.
- **foot-bot**: a dynamic cylinder with differential-drive kinematics.
  Wheel velocities are applied as body velocities like dynamics2d, so
  existing controllers behave the same; rotation is locked to the
  z axis (the robot cannot tip) and gravity keeps it on the floor.
  Turret dynamics and gripping are not simulated (the turret and
  perspective-camera anchors are updated kinematically).
- **drone**: a dynamic body driven by the cascaded-PID flight
  controller ported from `pointmass3d_drone_model.cpp` (same gains,
  limits, mass, and inertia). Thrust and torques are applied to the
  body and Jolt integrates the rigid-body dynamics, so the drone can
  collide with and rest on things. The MEMS sensor noise of the
  pointmass3d model is not simulated. Note that the drone responds
  faster than in pointmass3d: the original's trapezoid integrator
  effectively halves accelerations, while Jolt integrates the same
  commands exactly.

Ground-robot models can subclass `CJoltGroundRobotModel` for contact traction.
Other single-body models subclass `CJoltSingleBodyObjectModel`, and multi-body
models subclass `CJoltModel`. Register them with
`REGISTER_STANDARD_JOLT_OPERATIONS_ON_ENTITY`.

## Implementation notes

- ARGoS's `general.h` defines `Log`/`Sqrt`/`Exp`/`Mod` as macros that
  break Jolt's headers; always include Jolt through `jolt_common.h`,
  which suspends them.
- Jolt shape settings passed to compound shapes (for example
  `RotatedTranslatedShapeSettings`) are reference-counted: never pass
  a stack-allocated settings object, create the inner shape first.
- Jolt's default 5 cm convex radius is too large for robot-scale
  geometry; `CJoltShapeManager` shrinks it for small shapes.
- The contact-constraint buffer is allocated from the temp allocator
  at every update: its size (10240 constraints, 32 MB scratch) bounds
  the number of simultaneous contacts, not the number of bodies
  (`max_bodies`, default 16384).

Tests live in `src/testing/jolt/`: box-stack settling, bitwise determinism,
foot-bot differential drive and ray casts, drone takeoff/velocity-limit/hover,
ground-robot incline attitude and steering, and absence of airborne propulsion.
