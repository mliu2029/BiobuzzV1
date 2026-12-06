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
about the field center. The 16-inch chassis model is flush at the close start
and has 0.76 inches behind the far start. Match setup requires
physical contact with the perimeter under G304.C.

Modular Auto initializes Pinpoint during INIT and checks its measured pose
against the selected start at START. The **Auto start pose** telemetry row
shows both values. Auto holds position if Pinpoint cannot confirm the start.
During the run, telemetry shows position in inches and heading in degrees
on separate rows. A reset to the origin or a position well outside the field
stops Modular Auto and clears the pose handoff. The **Auto odometry fault**
row retains the first invalid reading and its active path.

| Option | Behavior |
| --- | --- |
| Start CLOSE | Start at (53.0036, 8.0, 90°) |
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
(29.23, 123.42, 270°). In Close Start Solo with Far Park selected, a far-hive
shot loaded at Far Flower is taken from FAR_PARK. If another pickup is needed,
the robot leaves from FAR_PARK. Otherwise it finishes in place. When the load
is already collected, auto drives to FAR_PARK and checks the actual time left
on arrival. It feeds if readiness, feed, and tip observation fit with a
250 ms buffer.
The close-side preload shoots at CLOSE_START. Reloads and far-start trips to
the close hive shoot at CLOSE_SHOT (29.23, 18.08, 90°).
There is no added 20-second delay in these modular partner modes.

The default Close Start Solo order is Garden → Side Flower (2.35, 46.08) →
Far Flower (46.83, 137.89).
Close Start Solo checks for a fresh AprilTag from the selected side before
feeding, including the preload. After the preload it assumes a tip and aims
the Garden load at Far. If the close tag is missing before the preload shot,
it takes the preload to Far when time allows. A fresh far-side tag permits
another shot from Far. Aligned tag loss after a far shot ends the run in the
selected park. If the Close preload fired and no far-side tag has been seen
by the end of the Garden load's shot check at Far, auto can carry that load
back to Close once. It gives the Far tag an extra 350 ms to appear before
starting that recovery. It shoots at Close only with a fresh close-side tag, then
uses the next selected flower to try Far again. It parks with the load if a
shot has no tag and the recovery is unavailable. The plan targets at most two
tips.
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
points. Java also applies route-specific heading changes. Some older Visualizer
projects show earlier pickup coordinates.

## Behavior

1. Aim at the starting-side hive in solo, or the selected hive in partner mode.
2. Feed the preload once the shot is ready or its readiness window expires.
   In Far Start Solo, if the turret is within 60° of the odometry bearing and the
   selected hive has no visible tags, skip the feed and take the load to the
   other hive.
   If the opening far-side handoff sees no far tags, carry the preload to the
   close hive and shoot there.
3. After a completed feed, check the hive again. In Far Start Solo and partner
   modes, if the hive is still visible or
   its state is unknown and retries remain, collect the next pickup for a retry.
   After a likely tip, solo can reload for the other hive. If the attempt
   limit is reached with the tip still unconfirmed, it parks.
4. Park when the plan, pickups, or cycle time run out.

Every shooting cycle targets **4 balls**, including the preload, retries, and
changes to the other hive. This applies to both red and blue modular autos and
all solo/partner selections.

There is no ball-count sensor. All shots use `BaseModularAuto.feedMs` (default
1750 ms), with the shared transfer speed of 1925 RPM. This is an initial timing
estimate, not a measured ball count; calibrate the feed window on the robot using
a known four-ball load.

The modular planner explicitly selects the turret's hive before initial travel
and after collection. Odometry points the turret at the hive. When Limelight
acquires a tag on that hive, its horizontal offset fine-tunes the aim toward
the hive center. TeleOp retains automatic selection by field Y.

Auto raises the ramp for Garden and lowers it for Flower. The pickup sets the
ramp position for the return, shot, and park.
Both flowers follow the lineup and entry as one drive. The final approach is
limited to 25 in/s for Far Flower and 30 in/s for Side Flower. At the pickup,
the robot backs 3 inches away from the wall and returns once with the intake
running. The motion counts toward `collectionDwellMs`, with up to 100 ms of
that time reserved for settling after the return. A skipped or timed-out motion
keeps the configured dwell. Check the ramp and chassis clearance in person.

The turret is stopped during collection and parking. Aiming resumes after the
collection dwell for the loaded return to the selected shooting pose. Collection
completion is inferred from the timed intake step; this does not add a ball sensor.

The opening far-side handoff uses the 15-second window above. Close Start Solo
uses a 350 ms readiness window. The other shots use 100 ms. Auto stops the chassis
and waits for the turret to align. When Limelight is correcting aim, both the
turret position and corrected tag error must be within tolerance. A visible
target hive and a ready flywheel release the shot early. At the end of the
window, Close Start Solo requires a fresh target tag to feed. The other modes
can feed with tags, aim, or flywheel speed still pending, subject to the
Far Start Solo hive switch above.
The opening far-side handoff can redirect the preload to the close hive as
described above. Driver Station telemetry shows the latest shot's tag view,
turret alignment, and measured and target flywheel RPM at feed time.

Auto uses the same cubic flywheel RPM regression as TeleOp, with its
48–83 inch input clamp. It sets RPM from the planned shot pose before travel
and recalculates from the measured pose before the readiness wait.

Pedro owns path completion and arrival tolerances. A path timeout stops the
current leg and advances the sequence. The next leg starts from the measured
pose and follows the scheduled route. Driver Station telemetry shows the last
leg that timed out. A path cancellation stops auto. The 7.5-second cutoff applies
before starting pickups and before loaded returns to regular shooting poses.
All mechanisms stop at 30 seconds.

## Tip detection

After the transfer closes, auto waits `BaseModularAuto.tipObservationMs`
(default 300 ms) for the balls to reach the hive. Close Start Solo adds 150 ms
after Far shots. For the other modes, if the turret is within 60°
of the odometry bearing and Limelight cannot see the selected hive, auto
assumes it tipped.
This also applies when the camera has no current frame or never acquired
the hive. Outside the 60° window, the tip remains unconfirmed.

Far Start Solo uses the same 60° window to check tag visibility before it feeds. If
it skips the feed, it drives directly from the shooting position to the
other available hive with the balls it already has, using no pickup or shot
attempt. If it detects the tip after feeding, it uses the next selected
pickup to reload for the other hive. Both switches depend on time remaining.
Driver Station telemetry shows the tip result and the reason for parking.

In Close Start Solo, Garden backs up as soon as the first pass ends and starts
the second pass once it reaches the lineup pose. It keeps the intake running
and waits 100 ms after the second pass. The other modes wait 100 ms after
each Garden pass. Flower intake uses
`BaseModularAuto.collectionDwellMs` (default 300 ms), captured at START.
Feed and observation windows are also validated and
captured at START; dashboard changes take effect on the next run.
Tag loss is only a likely-tip signal: an obstruction or turret motion can also
remove the tag from view, so it does not verify the hive's physical angle.

## Code ownership

- `modular.TwoTipPlan`: solo/partner mode, first-hive selection, bounded retries, and target selection.
- `modular.TwoTipRoutes`: authored paths, both starts, pickup approach/withdrawal legs,
  and both park destinations.
- `Limelight.getHiveView`: aligned-frame visibility for the selected hive.
- `BaseModularAuto`: Prompter, collect/travel/shoot modules, timing, and telemetry.

`core.BaseAuto` saves the measured field pose and turret angle together.
When TeleOp starts in the same Robot Controller session, it consumes the
snapshot and uses it to initialize odometry and the turret encoder offset
if the alliance matches. TeleOp checks the first odometry readings and
retries the pose write if the readings disagree. The Driver Station shows
the requested starting values and the odometry confirmation in the
**TeleOp start** row.
