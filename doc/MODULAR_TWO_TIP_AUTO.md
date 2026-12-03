# Modular Auto

Select **Red Auto** or **Blue Auto** on the Driver Station. Both use preloaded
pollen and check whether each selected hive appears upright.

During INIT, [Marrow Prompter](https://marrow.skeletonarmyftc.com/dev-tools/prompter)
asks for the start side, auto type, park side, and optional pickups **in execution
order**. Use D-pad up/down to
navigate and A/Cross to select each pickup. Select DONE, then confirm the
summary. B goes back. Each pickup may be selected once. Starting without
confirming the menu runs the default close-start solo auto with far parking
and all three pickups in the order below. Each hive can receive up to four
shot attempts if pickups and time are available.

The table shows red-side field coordinates. Blue rotates each pose by 180°
about the field center. The Visualizer footprint shows about 1 inch behind
the close start and 0.76 inches behind the far start. Match setup requires
physical contact with the perimeter under G304.C.

| Option | Behavior |
| --- | --- |
| Start CLOSE | Start at (53.0036, 9.0, 90°) |
| Start FAR | Start at (30.257825, 132.73728, 270°) |
| Solo: both hives | Shoot the starting-side hive first; use the selected pickups and retry policy |
| Partner: close hive only | Shoot the close hive, using optional selected pickups for retries, then park |
| Partner: far hive only | Shoot the far hive, using optional selected pickups for retries, then park |
| Park CLOSE | Park at (12.71, 93.61, 0°) |
| Park FAR | Park at (12, 118.64, 0°) |

With no pickups selected, auto can feed the preload once before parking. With pickups
selected, partner mode reloads and retries only its chosen hive until it tips,
the attempt limit is reached, the pickups are exhausted, or time runs out. It
can switch to the close hive if the opening far-side handoff times out. A
partner hive opposite the starting side first receives a direct trip carrying
the preload to that hive's shooting pose.
Far-start solo and far-start/far-hive partner mode wait up to 15 seconds at
FAR_START and shoot in place once the far tags are visible and the shot is
ready. If the far tags never appear, the robot takes the preload to CLOSE_SHOT.
Partner mode then retries the close hive using the selected pickups and
attempt limit. Solo continues its usual target selection after the close shot.
Both use the selected park. Later far reloads return to FAR_SHOT at
(29.23, 123.42, 270°).
The close-side preload shoots at CLOSE_START. Reloads and far-start trips to
the close hive shoot at CLOSE_SHOT (29.23, 18.08, 90°).
There is no added 20-second delay in these modular partner modes.

The usual selection is Garden → Flower (46.83, 137.89) → Flower (2.35, 46.08).
Choose DONE without selecting pickups for a preload-only auto in any mode. In the
simulation, set all three pickup slots to Omit for the same behavior. The flower labels are field object coordinates,
not robot-center coordinates:

| Pickup | Robot-center pickup pose (inches, degrees) |
| --- | --- |
| Garden | (7.75, 8.5, 270°) |
| Flower (46.83, 137.89) | (47.2381, 132.3215, 90°) |
| Flower (2.35, 46.08) | (11.495, 46.8662, 180°) |

The flower pickup poses and original travel corridors come from Chrome's
`redTwoTipSolo.pp`. The two shooting poses are mirrored across the field in Y
and have the same nominal distance to their target hives. The close and far
starts and the Garden approach and pickup were moved inward for the
16 × 14.05512 in chassis. The far start is
on the outside of the hive, with direct drives to the Garden and side-flower
approaches and to either park. From the far start to the close shooting pose,
the route stays outside the hive. Travel between the shooting poses and the
close-start crossover to the far shot also stay outside the hive. The direct
close-start route to the far flower still passes under the alliance hive.
The halfway line is X = 70.75 inches.

The route check uses Pedro Visualizer's two hive support and four flower
obstacles. The full planned chassis stays on its own half and clears the
obstacles during transit. The final flower approaches and withdrawals
deliberately enter their target flower outline for collection. Verify
under-hive vertical clearance, tracking, and intake reach on the field.

## Scenario paths in Pedro Visualizer

`doc/auto-routes/` contains 36 individual route `.pp.json` projects, eight preload-only
partner examples (both starts × both target hives × both parks), and a ZIP bundle:

| Scenario | Routes |
| --- | --- |
| Close shooting pose ↔ each of the three pickups | 6 |
| Far shooting pose ↔ each of the three pickups | 6 |
| Far start → each of the three pickups | 3 |
| Opposite shooting pose from either start, plus far-shot → close-shot | 3 |
| Both shooting poses, far start, or any pickup → either park | 12 |
| Close start → each pickup, either park, or far shot | 6 |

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
the Java implementation.

## Behavior

1. Aim at the starting-side hive in solo, or the selected hive in partner mode.
2. Check the hive before releasing the preload. If it appears tipped, solo can
   carry the same load directly to the other available hive when time permits.
   Partner mode parks with the load. Skipping a hive consumes zero attempts.
3. After a completed feed, check the hive again. If the hive is still visible or
   its state is unknown and retries remain, collect the next pickup for a retry.
   After a likely tip, solo can reload for the other hive. If the attempt
   limit is reached with the tip still unconfirmed, it parks.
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
The final drive from the flower approach to the pickup pose uses a 15 in/s
path-speed limit. The two-dimensional Visualizer can still show footprint
overlap at the pickup pose. Check the ramp and chassis clearance in person.
Garden pickups use the raised ramp. If auto skips the shot and goes directly
to park, it raises the ramp before driving to park.

The turret is stopped during collection and parking. Aiming resumes after the
collection dwell for the loaded return to the selected shooting pose. Collection
completion is inferred from the timed intake step; this does not add a ball sensor.

The opening far-side handoff uses the 15-second window above. Other shots
have a 1500 ms readiness window. Auto stops the chassis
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
