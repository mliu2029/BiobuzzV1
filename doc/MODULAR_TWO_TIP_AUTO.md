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
about the field center. The 16-inch chassis model is flush with the perimeter
at the close and Far Partner starts. The regular far start has 0.76 inches
behind the chassis model. Match setup requires
physical contact with the perimeter under G304.C.

| Option | Behavior |
| --- | --- |
| Start CLOSE | Start at (53.0036, 8.0, 90°) |
| Start FAR | Start at (30.257825, 132.73728, 270°) |
| Solo: both hives | Shoot the starting-side hive first; use the selected pickups and retry policy |
| Partner: close hive only | Shoot the close hive, using optional selected pickups for retries, then park |
| Partner: far hive only | Shoot the far hive, using optional selected pickups for retries, then park |
| Start FAR + Partner: far hive only | Start at (16.50773966246547, 133.5, 270°) |
| Opening → Park only | Available for Partner: far hive only. Drive directly to the selected park without spinning up, feeding, or collecting. |
| Park CLOSE | Park at (12.71, 93.61, 0°) |
| Park FAR | Park at (12, 118.64, 0°) |

In Far Partner, choose **Shoot** to run the shooting routine, or **Park only**
to go directly to the selected park. The pickups prompt is skipped in Park only.
Confirm the INIT summary before pressing START.

Each pickup in the list is used once, in order. The first shot uses the
preload. Far Start Solo and Far Partner wait up to 15 seconds at the start for
the far tags. If they never appear, the robot takes the preload to the close hive.
The default Close Start Solo order is Garden → Side Flower (2.35, 46.08) →
Far Flower (46.83, 137.89).

Choose DONE without selecting pickups for a preload-only auto in any mode. In the
simulation, set all three pickup slots to Omit for the same behavior. The flower labels are field object coordinates,
not robot-center coordinates:

| Pickup | Robot-center pickup pose (inches, degrees) |
| --- | --- |
| Garden | (7.0, 8.0, 270°) |
| Flower (46.83, 137.89) | (45.2381, 129.15, 90°) |
| Flower (2.35, 46.08) | (10.25, 48.0662, 180°) |

The flower pickup poses and original travel corridors come from Chrome's
`redTwoTipSolo.pp`. The two shooting poses are mirrored across the field in Y
and have the same nominal distance to their target hives. The close and far
starts account for the 16 × 14.05512 in chassis. The Garden pickup starts at
(7.0, 18.2961, 270°) and drives straight forward along the side wall to Y = 8 inches.
The Far Shot return to Garden curves away from Side Flower and finishes turning
before passing it.
Far Partner holds its starting heading for the first part of the Far Flower
approach so the rear corner has room to swing.
The far start is
on the outside of the hive, with direct drives to the Garden and side-flower
approaches and to either park. From the far start to the close shooting pose,
the route stays outside the hive. Travel between the shooting poses and the
close-start crossover to the far shot also stay outside the hive. The direct
close-shot to far-shot crossover keeps the same endpoints and turns the chassis
25° while driving forward. Both the crossover and the Side Flower return
arrive at 65° on Red or 245° on Blue, with the turret aiming back at the far
hive. The direct close-start route to the far flower still passes under the
alliance hive.
The halfway line is X = 70.75 inches.

The route check uses Pedro Visualizer's two hive support and four flower
obstacles. The modeled chassis stays on its own half and clears the hive
supports. The Garden lane runs alongside the wall, and the Side Flower
entry and withdrawal overlap the target outline. Check under-hive vertical
clearance, ramp reach, and tracking on the field.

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

`two-tip-route-catalog.json` records the runtime stop coordinates and control
points. Java also applies route-specific heading changes. The packaged
Visualizer projects predate the updated Far Partner start.

## Behavior

1. Aim at the starting-side hive in solo, or the selected hive in partner mode.
2. Wait for the turret to align on a visible hive tag and the flywheel to reach
   speed: up to 100 ms, 350 ms in Close Start Solo, or 15 s for the far opening.
3. Decide whether to feed:
   - Far opening with no far tag: take the preload to the close hive.
   - Solo with no tag while odometry says the turret points within 60° of the
     hive: treat that hive as down and take the same load to the other one.
   - Close Start Solo feeds only with the target tag in view (see below).
   - Otherwise feed, even if the tag, aim, or flywheel is still pending.
4. Feed for `feedMs` (default 2000 ms), wait `tipObservationMs` (default 300 ms),
   and record a likely tip only if the tag is gone **and** the turret points
   within 60° of the hive. A turret pointed elsewhere leaves the result unconfirmed.
5. While pickups and at least 7 s remain, collect the next pickup and shoot the
   hive chosen by `TwoTipPlan` (same hive until it tips, then the other; four
   attempts per hive at most).
6. Park. Everything stops at 30 s.

Close Start Solo shoots the preload at Close, then takes every load to Far.
If the close tag is missing before the preload, it carries the preload to Far.
If the Close preload fired and no Far tag has been seen by the Garden load's
Far shot, it rechecks for 350 ms, then carries that load back to Close once.
A likely Far tip ends the cycles. Far shots get 150 ms extra tip observation.
With Far Park selected, the Far Flower load is shot from Far Park if the
remaining time covers the shot plus a 250 ms buffer.

Collection raises the ramp for Garden and lowers it for the flowers, stops the
turret, and runs the intake. Garden gets two passes and a 100 ms dwell. At a
flower, if the robot is within 3 in of the pickup pose, it backs up 3 in and
drives back in once; the motion counts toward `collectionDwellMs` (default
600 ms), keeping at least 100 ms to settle. Legs into the Garden or a flower are
capped at 50 in/s and end once the robot sits still near the end of the path.
Every leg also has a `Drivetrain.pathMaxDurationMs` (default 5 s) limit; auto
continues from the measured pose after a timeout.

The shot RPM uses the same flywheel regression as TeleOp, set from the planned
shooting pose before travel and recalculated from the measured pose on arrival.
Tag loss is only a likely-tip signal: an obstruction can also hide the tag.

## Code ownership

- `modular.TwoTipPlan`: solo/partner mode, first-hive selection, bounded retries.
- `modular.TwoTipRoutes`: authored paths, starts, pickups, and parks.
- `BaseModularAuto`: Prompter, collect/travel/shoot steps, and telemetry.

`core.BaseAuto` saves the field pose and turret encoder zero every loop.
TeleOp for the same alliance uses them as its starting pose and turret
reference.
