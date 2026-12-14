# Rigid-body joints

`PhysicsCore` supports Distance, Ball, Hinge and Fixed joints. Anchors are given
in world coordinates at creation and stored in each body's local frame. A null
`bodyB` attaches to the world. Angles use radians; lengths use metres.

```cpp
Physics::HingeJointParams p;
p.bodyA = door;                  // already registered with the solver
p.bodyB = nullptr;               // stationary world
p.anchor = {0.f, 3.5f, 0.f};
p.axis = {0.f, 0.f, 1.f};
auto id = solver.addHingeJoint(p);
if (id) {
    auto state = solver.getJointState(*id);
    // state->positionError: anchor separation; angularError: axis misalignment
    solver.removeJoint(*id);
}
```

The other creation APIs take `DistanceJointParams` (two anchors and a positive
`distance`), `BallJointParams` (one shared anchor), or `FixedJointParams` (one
shared anchor; preserves the relative orientation at creation). Ball joints
allow all rotations, hinges allow rotation about the specified axis, and fixed
joints lock all six relative degrees of freedom. Distance joints keep only the
anchor separation fixed. `Joint.h` defines the public types.

The solver owns the joints, but does not own their bodies. Bodies must remain
alive and registered until all referencing joints have been removed.
`clearBodies()` removes joints before clearing body references; `clearJoints()`
leaves bodies intact. IDs are never reused during the solver's lifetime.
`reset()` restores the existing body snapshot, keeps joint configuration and
IDs, and clears transient solver data. It does not undo joint creation/deletion
or change the anchors/reference orientation saved at creation.

Creation rejects unregistered/same bodies, two static endpoints (including a
static body connected to the world), non-finite parameters, non-positive
distance and a zero/degenerate hinge axis. Failures return `std::nullopt`;
unknown IDs return `std::nullopt` on lookup or `false` on removal.

## PhysicsView commands

Use `Window > Command`. Arguments use colons, like the existing rigid-body
commands. Body indices refer to `getBodies()` (the Custom preset's floor is
body 0); body B index `-1` denotes the world.

| Command | Arguments |
|---|---|
| `AddDistanceJoint` | `a:b:ax:ay:az:bx:by:bz:distance[:collideConnected]` |
| `AddBallJoint` | `a:b:x:y:z[:collideConnected]` |
| `AddHingeJoint` | `a:b:x:y:z:axisX:axisY:axisZ[:collideConnected]` |
| `AddFixedJoint` | `a:b:x:y:z[:collideConnected]` |
| `RemoveJoint` | `id` |
| `ClearJoints` | none |
| `GetJointCount` | none; returns `Count:N` |
| `GetJointState` | `id`; returns JSON |
| `SetJointVisible` | `true` / `false` (also `1` / `0`) |

Successful creation returns `Joint:<id>`. State JSON contains `id`, `type`,
`bodyA`, `bodyB`, `collideConnected`, `positionError`, and `angularError`.
Distance position error is the absolute deviation from the requested distance;
other position errors are anchor separation. Angular error is zero for Distance
and Ball, axis misalignment for Hinge, and relative rotation error for Fixed.
The scenario runner can inspect these fields with `path: "positionError"` or
`path: "angularError"` and `expect_range`.

```text
SetPreset:Custom
AddBox:0:3:0:0.3:0.5:0.2:1
AddHingeJoint:1:-1:0:3.5:0:0:0:1
SetCameraTarget:0,3,0
SetCameraOrbit:5,0.4,0.2
Step:120
GetJointState:1
```

Connected bodies do not collide by default; pass `true` as the last argument
to allow collision. If multiple joints connect a pair, any joint requesting
suppression suppresses both contact response and overlap events (also triggers).
Removing the last suppressing joint restores ordinary collision detection on
the next step. The event history then emits the corresponding Begin/End change.

Cyan anchor crosses, connecting lines and hinge axes are visible by default in
wire and shaded rendering. `SetJointVisible` toggles them independently of body
rendering. New Scene clears joints and restores visibility; preset changes
clear joints. Reset keeps them.

## Solver and validation

With joints present, force/damping integration precedes constraint solving and
pose integration follows it. Contact-only scenes retain their previous order.
Each substep prepares small effective-mass blocks (1, 3, 5 or 6 constraint rows),
then solves contacts and joints within every `solverIterations` iteration.
Block inversion uses double precision, with independent supported rows as a
fallback for singular inertia. Baumgarte correction uses `baumgarteBeta`.
There is no cross-step warm start; substeps reset accumulated impulses.

The `JointTest` suite covers ten-second world/static-endpoint simulations for
all four types, dynamic endpoints, momentum conservation, axial torque,
half-turn recovery, collapsed distance anchors, a five-link loaded chain with
floor contact, collision filtering, lifecycle, parsing and wire visibility.
Standard 1 m scenes use dt=1/120, 20 iterations and require position/angle
errors below 0.01 m / 0.01 rad. Fast motion and long/heavy chains benefit from
additional `substeps` and solver iterations; this is a discrete solver, without
continuous collision detection.

Viewer regressions: `run_physics_scenarios.ps1 -Tag joint`. These include native
screenshots with the hinge overlay visible/hidden in shaded mode.

Sliders, limits, motors, springs, breakage, scene-file persistence and
PhantomStudio controls are outside this implementation.
