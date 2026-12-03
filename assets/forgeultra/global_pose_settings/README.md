# Forge full-task state machine

This directory is the single source of truth for robot/workcell poses and the
scripted portions of the Forge teacher. Teacher training/replay and online
distillation load these files through
`forge_ultra.utils.state_machine.global_pose_settings`.

The intended full task is:

```text
episode reset
    |
    v
pickup policy
    |
    | final G1 waypoint + nut-position relay gate
    v
pickup-to-threading handover
    |
    | threading reset pose physically reached
    v
threading policy: approach -> grasp -> clockwise turn
    |
    | directional turn >= 55 degrees
    v
four complete joint-PD waypoints -> reset joint state
    |
    | return pose physically reached
    +----> rebase the next +60-degree target ----> threading policy
    |
    | configured cycle cap or any terminal failure
    v
episode reset
```

Every vectorized environment owns its state independently. One environment can
still be in pickup while another is handing over or threading.

## State ownership

The state machine is part of the teacher, not part of either learned PPO
policy. It owns:

- pickup/threading phase selection;
- the pickup-asset to threading-asset scene switch;
- scripted handover and cyclic release/return targets;
- holding the thread coordinates during scripted motion;
- physical completion gates and transition failures;
- threading-cycle rebasing and the cycle cap;
- teacher-policy recurrent-state reset at its policy-entry boundaries.

The pickup and threading policies own their learned motions only. At 15 Hz a
policy produces its native action, Forge applies the configured EMA, and the
OSC controller executes the resulting target. Scripted transitions produce
targets in that same native OSC action space for online distillation. A replay
may execute the same scripted target trajectory through the supported joint-PD
backend, but its phase order, targets, timing, and completion contract come
from this directory.

In teacher-controlled collection, the combined teacher action is executed. In
student-owned DAgger or evaluation, the student action is executed while the
same coordinator observes the live physical state and supplies the matching
teacher label. Coordinator side effects are never inferred from imitation
loss.

## 1. Episode reset and pickup policy

An episode starts from the named `pickup` pose in `initial_pose.yaml`. The
pickup policy performs its learned pickup, lift, G0 reach, and G1 reach.

The full-task handover trigger is deliberately separate from the pickup
success latch. It becomes ready when both conditions are true:

1. the pickup waypoint index is at the final G1 waypoint; and
2. the live nut-to-goal position distance passes the full-task relay tolerance.

Grip, lift, and alignment remain useful diagnostics, but they do not replace
this relay condition.

## 2. Pickup-to-threading stage switch

When the relay fires, the coordinator:

1. parks and hides the pickup nut/bolt pair;
2. activates the collision-live threading pair;
3. initializes its axial and twist coordinates at the standalone threading
   initial condition;
4. marks the row as being in the threading stage;
5. temporarily disables active thread coupling while the hand moves.

This is the intended full-task scene handoff. The learned pickup action does
not directly move the pickup nut into the threading articulation.

The handover then follows `waypoints_pickup_threading_handover.yaml` exactly:

| Phase | Duration | Arm target | Hand target |
| --- | ---: | --- | --- |
| `handover_open_fingers` | 0.40 s | Hold the achieved live pose | Release thumb/index pinch |
| `handover_move_arm_to_threading_start` | 1.50 s | `threading_m24` policy initial pose | Keep pinch released |
| `handover_close_fingers_at_threading_start` | 0.40 s | `threading_m24` policy initial pose | Threading initial hand pose |
| `threading_reset_settle` | 0.25 s | `threading_m24` policy initial pose | Threading initial hand pose |

Time defines the nominal interpolation profile; it does not certify arrival.
After the settle interval, the final target is held until all three conditions
pass:

- grasp-frame position error is at most 1 mm;
- grasp-frame orientation error is at most 1 degree;
- maximum hand-joint error is at most 0.15 rad.

The convergence allowance is 2 seconds. If it expires, the transition is a
failure and the row is reset. Threading policy inference must not start from an
unreached reset pose.

On successful arrival, the coordinator validates the live threading pair,
anchors the simplified thread state, applies the standalone threading policy
contract, seeds action history, and resets the threading teacher recurrent
state. Only then does the threading policy receive control.

## 3. Threading policy

The threading policy owns approach, grasp, and the clockwise turn. Its target
is 60 degrees farther along the thread from the cycle's preserved starting
pose.

The cyclic transition trigger is directional turn progress of at least 50
degrees. The 50-degree release threshold intentionally permits a successful
policy motion to hand control to the scripted release before an exact
60-degree endpoint.

## 4. Release and return

The four recorded manual waypoints are the only runtime release trajectory.
`tune_threading_release_waypoints.py --auto-four-waypoint-recipe` retargets
the four complete joint-state waypoints proven on `origin/chi_testing` onto the
FR3 arm and current official-hand mount. The TG2 arm coordinates cannot be
copied onto FR3. The recorded TG2 horizontal distances, height changes, and
relative orientations are used only during this offline solve. Horizontal
motion is projected monotonically along the current nut-to-grasp exit ray so
the changed setup cannot bend a segment back across the nut. The resulting
artifact contains four complete 19-DOF FR3 joint-position targets.

At release entry, the coordinator captures the live thread axial/twist state,
disables active coupling/resistance, and holds those thread coordinates at the
physics rate. The nut is therefore locked during hand exit and return; its
accumulated threaded pose is preserved rather than reset.

The scripted motion uses the four calibrated FR3 joint states in
`waypoints_release_and_reset_franka.yaml`:

```text
live release pose
    -> waypoint1: open
    -> waypoint2: TG2-style first exit pose
    -> waypoint3: TG2-style exit/lift pose
    -> waypoint4: TG2-style high-clearance pose
    -> threading_m24 policy initial pose
```

At runtime there is no Cartesian planner or grasp-center controller. Each
segment is a smooth interpolation between complete robot joint vectors and is
tracked through physical joint PD, matching the `chi_testing` TG2 recipe. The
stored grasp-frame poses are diagnostics for regeneration and validation only.
The current 90-degree mount difference is already absorbed into the four FR3
arm solutions and the official-hand mimic followers stored in the artifact.

Standalone `cyclic_threading` captures the achieved live policy-entry TCP pose
after environment reset and uses that pose for the final return. Full-task mode
caches the same live pose per row immediately after handover calls
`prepare_threading_policy_start`. This post-preparation capture is important:
preparation installs the standalone transported grasp-frame basis, so the
Cartesian handover quaternion is no longer the policy/return quaternion even
though the physical robot has not jumped. Both modes therefore return to the
actual coordinate frame seen by the threading policy.

Each recorded waypoint segment lasts 0.70 seconds. The final return lasts 1.00
second.

In the nominal state machine, the recorded retreat segments are timed.
They advance after their calibrated duration, matching the recorded nominal
trajectory. Only the final return is a physical completion gate. It requires:

- grasp-frame position error at most 5 mm;
- grasp-frame orientation error at most 5 degrees;
- maximum hand-joint error at most 0.15 rad.

The final target may be held for up to 16 seconds. Timeout is a transition
failure and ends the row without crediting a completed cycle.

## 5. Cycle rebase and repetition

After a successful return, the coordinator:

1. restores the thread constraint;
2. preserves the nut's achieved physical position and orientation;
3. clears only the per-cycle threading progress state;
4. selects the body-near grasp face for the next cycle;
5. defines a new clockwise 60-degree target relative to the preserved nut pose;
6. reseeds policy action history and resets the threading teacher recurrent
   state;
7. returns control to the threading policy.

The robot does not reset the entire environment between successful cycles.
The configured cycle cap, currently 10 by default in the online teacher, ends
the episode after that many completed release/return cycles.

## Progressive transition curriculum

The progressive curriculum is an optional training mode, not the nominal
teacher trajectory. When enabled, it adds a physical gate to every intermediate
release waypoint and exposes the sequence progressively:

```text
waypoint1 -> waypoint2 -> waypoint3 -> waypoint4 -> final return
```

A curriculum horizon ends the episode after its current target waypoint is
physically reached. Once the configured cohort success rate exceeds the
promotion threshold, new attempts train the next waypoint. With curriculum
disabled, intermediate waypoints remain time-driven and the complete sequence
is attempted every time.

## Failure and reset rules

A row is reset when any of the following occurs:

- the environment reports a normal task termination or timeout;
- pickup-to-threading physical convergence exceeds 2 seconds;
- a curriculum-gated intermediate waypoint exceeds its timeout;
- the final cyclic return exceeds 16 seconds;
- the configured completed-cycle cap is reached.

A timed-out scripted transition must never silently fall through to a learned
policy. Failed cyclic returns do not increment the completed-cycle count. In
online vectorized training/evaluation the affected row is reset; synchronous
canonical replay propagates the transition failure and stops instead of
continuing from a mismatched state.

At a full episode reset, environment phase, transition progress, policy action
history, and LSTM state are cleared for that row. At a successful cycle rebase,
only the threading cycle state and teacher-policy recurrent state are reset;
the student LSTM and physical nut/thread pose are retained.

## Supported task modes

The online hybrid teacher exposes four modes from the same components:

- `pickup`: pickup policy only;
- `threading`: one standalone threading episode without cyclic release;
- `cyclic_threading`: threading policy plus repeated release/return cycles;
- `full_task`: pickup policy, pickup-to-threading handover, threading policy,
  and repeated release/return cycles.

The full state diagram in this document applies to `full_task`.

## Full-task student phase encoding

The full-task LSTM student receives the coordinator state in eight reserved
proprioceptive slots:

```text
[pickup_stage,
 threading_stage,
 policy_source,
 pickup_handover_source,
 cyclic_transition_source,
 normalized_subphase_index,
 subphase_progress,
 completion_wait]
```

This encoding tells the student which behavior is expected, but it does not
own stage switching or scripted side effects. The nut-status coordinator
remains authoritative.

## Files

- `initial_pose.yaml`: named pickup/threading policy reset poses and the
  calibrated Cartesian plus complete-joint reference for threading entry.
- `waypoints_pickup_threading_handover.yaml`: ordered handover phases, timing,
  and physical OSC completion tolerances.
- `waypoints_release_and_reset_franka.yaml`: FR3 collision-clear cyclic
  release/overhead-return waypoints, trigger, timing, return target, and
  validation settings.
- `threading_release_start_pose_franka.yaml`: trained FR3 M24 cycle-1 release
  state used to solve the FR3 waypoint IK.
- `relative_pose/`: named robot/table/bolt workcell profiles.

The single-M24 pickup, full-task, standalone threading, and cyclic-threading
distillation configurations default to `relative_pose/nominal.yaml`, matching
the workcell frame used by the stored teachers and nominal manual trajectory.
`measurement_0817.yaml` is an explicit measured-bench experiment override; it
must not become an implicit default for replay or distillation.

Do not add task-local copies. Change these canonical files when changing the
designed teacher, or pass an explicit alternate path for an intentionally
separate experiment. Any replay/distillation-specific override must be treated
as an experiment override and recorded in its run configuration.
