# Red Modular Auto

Select **Red Modular Auto** on the Driver Station. This replaces the displayed
name **Red Solo (2 Tip)** and uses preloaded pollen. Auto checks whether each selected hive appears upright.
The implementation is in `RedAuto.java`.

During INIT, [Marrow Prompter](https://marrow.skeletonarmyftc.com/dev-tools/prompter)
asks for the start side, auto type, and park side. Every mode then asks for optional
pickups **in execution order**, followed by 0–3 extra attempts per hive (default
selection: 1). Use D-pad up/down to navigate and A/Cross to select
each pickup, select DONE, then confirm the summary. B goes back. Each pickup may
be selected once; leave unwanted pickups unselected. START before completing the
menu leaves the robot stopped.

| Option | Behavior |
| --- | --- |
| Start CLOSE | Start at (53.0036, 6.0788, 90°) |
| Start FAR | Start at (64.2742, 134.4415, 270°), reused from the existing far partner auto |
| Solo: both hives | Shoot the starting-side hive first; use the selected pickups and retry policy |
| Partner: close hive only | Shoot the close hive, using optional selected pickups for retries, then park |
| Partner: far hive only | Shoot the far hive, using optional selected pickups for retries, then park |
| Park CLOSE | Park at (12.71, 93.61, 0°) |
| Park FAR | Park at (12, 118.64, 0°) |

With no pickups selected, auto can feed the preload once before parking. With pickups
selected, partner mode reloads and retries only its chosen hive until it tips,
the attempt limit is reached, the pickups are exhausted, or time runs out. It
never switches to the other hive. A partner hive opposite the starting side first
receives a direct trip carrying the preload to that hive's shooting pose.
Far-start solo and far-start/far-hive partner mode shoot the preload in place at
FAR_START. Later solo reloads return to FAR_SHOT at (58.878, 128.2045, 270°).
There is no added 20-second delay in these modular partner modes.

The usual selection is Garden → Flower (46.83, 137.89) → Flower (2.35, 46.08).
Choose DONE without selecting pickups for a preload-only auto in any mode. In the
simulation, set all three pickup slots to Omit for the same behavior. The flower labels are field object coordinates,
not robot-center coordinates:

| Pickup | Robot-center pickup pose (inches, degrees) |
| --- | --- |
| Garden | (6.469, 7.35, 270°) |
| Flower (46.83, 137.89) | (47.2381, 132.3215, 90°) |
| Flower (2.35, 46.08) | (11.495, 46.8662, 180°) |

These pickup poses and the original travel corridors come from Chrome's `redTwoTipSolo.pp`.
The two original far shooting endpoints are consolidated at `(58.878, 128.2045,
270°)`. Explicit quadratic and cubic
curves now cover each pickup from either shooting pose. Their clearance,
rotation, intake reach, and timing need field validation. Both park coordinates
are user-specified robot-center positions; their headings remain 0°.

## Scenario paths in Pedro Visualizer

`doc/auto-routes/` contains 29 individual route `.pp.json` projects, eight preload-only
partner examples (both starts × both target hives × both parks), and a ZIP bundle:

| Scenario | Routes |
| --- | --- |
| Close shooting pose ↔ each of the three pickups | 6 |
| Far shooting pose ↔ each of the three pickups | 6 |
| Far start → each of the three pickups | 3 |
| Either start → the opposite hive's shooting pose with preload | 2 |
| Both shooting poses, far start, or any pickup → either park | 12 |

Open a project with **File → Open from computer** in Pedro Visualizer. The
`close-shot-all-options.pp.json` and `far-shot-all-options.pp.json` review projects
show every pickup round trip from that shooting pose, then its park route. These
are route catalogs for review, not single-match autonomous sequences. The
original project is retained as `original-red-two-tip-reference.pp.json`.
The `partner-*.pp.json` examples include a labeled two-second illustrative
shooting dwell; actual readiness and tip timing are handled by the robot code.

Runtime route selection uses the authored origin/destination pair directly.
There is no shortest-path search through pickup or shooting poses. For example,
after a close-hive retry, the robot drives directly to the far-flower approach;
it does not revisit the used garden or stop at the far shooting pose first.
Only the destination pickup's approach/withdrawal waypoint is included. Parking
also goes directly from the current location, without visiting another hive.

`two-tip-route-catalog.json` records the same robot poses and control points as
the Java implementation. The inline simulation covers the original 29 route cases. The robot can also follow the close-to-far shooting route in reverse to redirect a load.

## Behavior

1. Aim at the starting-side hive in solo, or the selected hive in partner mode.
2. Check the hive before releasing the preload. If it appears tipped, solo can
   carry the same load directly to the other available hive when time permits.
   Partner mode parks with the load. Skipping a hive consumes zero attempts.
3. After a completed feed, check the hive again. If the hive is still visible or
   its state is unknown and retries remain, collect the next pickup for a retry.
   After a likely tip or the attempt limit, solo can reload for the other hive.
4. Park when the plan, pickups, or cycle time run out.

Every shooting cycle targets **4 balls**, including the preload, retries, and
changes to the other hive. This applies to both red and blue modular autos and
all solo/partner selections.

There is no ball-count sensor. All shots use `BaseModularAuto.feedMs` (default
1000 ms), with the shared transfer speed of 1925 RPM. This is an initial timing
estimate, not a measured ball count; calibrate the feed window on the robot using
a known four-ball load.

The modular planner explicitly selects the turret's hive before initial travel
and after collection. Odometry points the turret at the hive. When Limelight
acquires a tag on that hive, its horizontal offset fine-tunes the aim toward
the hive center. TeleOp retains automatic selection by field Y.

For either flower pickup, auto lowers the ramp before driving to the flower,
keeps it down through the return trip and shot, and raises it when feeding ends.
Garden pickups use the raised ramp. If auto skips the shot and goes directly
to park, it raises the ramp before driving to park.

The turret is stopped during collection and parking. Aiming resumes after the
collection dwell for the loaded return to the selected shooting pose. Collection
completion is inferred from the timed intake step; this does not add a ball sensor.

Every preload and reload has a 1500 ms readiness window. Auto stops the chassis
and waits for the turret to align. When Limelight is correcting aim, both the
turret position and corrected tag error must be within tolerance. A visible
target hive and a ready flywheel release the shot. If readiness times out with an unknown
view or unavailable aim or speed, the robot parks with its load.

Pedro owns path completion and arrival tolerances. The auto stops if a path
times out or is cancelled, without applying a second set of position/heading
checks. The existing 7.5-second cycle cutoff and shooter spin-up timing remain
unchanged. All mechanisms stop at 30 seconds; parking can be interrupted by that
limit.

## Tip detection

A fresh AprilTag frame captured after alignment determines the hive state.
Any tag belonging to the selected hive means it is upright. An empty frame
after the turret settles on the odometry bearing means it is assumed tipped.
A missing or stale frame, a different pipeline, or
a view containing only unrelated tags leaves its state unknown.

The turret continues tracking the hive throughout the feed. After the transfer closes,
it waits `BaseModularAuto.tipObservationMs` (default 500 ms) for the last ball
to reach the hive, then checks the current view using the same rule.

`BaseModularAuto.collectionDwellMs` (default 800 ms) is configurable before START
and captured for that run. Feed and observation windows are also validated and
captured at START; dashboard changes take effect on the next run.
Tag loss is only a likely-tip signal: an obstruction or turret motion can also
remove the tag from view, so it does not verify the hive's physical angle.

## Code ownership

- `modular.TwoTipPlan`: solo/partner mode, first-hive selection, bounded retries, and target selection.
- `modular.TwoTipRoutes`: authored paths, both starts, pickup approach/withdrawal legs,
  and both park destinations.
- `Limelight.getHiveView`: aligned-frame visibility for the selected hive.
- `BaseModularAuto`: Prompter, collect/travel/shoot modules, timing, and telemetry.

The autonomous-to-TeleOp pose handoff remains owned by `core.BaseAuto`.
