# Hamilton design (v0.1 plan)

Renamed from MJRedux on 2026-12-29: older notes below use the old name. The Unity project folder is still `MJReduxProject`.

A MechJeb 2 style autopilot for KSP2 Redux. First version: orbital info, maneuver planner with node executor, ascent, landing, docking.

Facts marked (ref) were read in the reference mods' source code (`Reference/K2D2Redux`, `Reference/KSP2R-Mods/Assets/FlightPlanRedux`) but not yet confirmed in our editor. Confirm each one in phase 1 or 2 before building on it.

## Decisions taken

- UI (changed 2026-12-25): one window, tabs **Go** (the ship flies), **Plan** (only nodes change), **Info** (read only, can pop out). One card open at a time; bottom bar with status, auto-warp, Abort; the window shrinks to progress while an autopilot runs. Keep the Go/Plan split strict.
- Build order: 1 Orbital info, 2 Maneuver planner and node executor, 3 Ascent, 4 Landing, 5 Docking. Each phase is tested in the editor before the next starts.
- License: GPL-3 (decided 2026-12-12), so the MechJeb 2 math port from FlightPlanRedux can be reused. Full text in `LICENSE`.

## Architecture

```
MJReduxMod (GeneralMod)            entry point, app bar button, save data
MJReduxRunner (MonoBehaviour)      DontDestroyOnLoad; Update() drives the active controller
Core/
  VesselControl                    throttle, attitude, RCS translation, staging (the only code that touches controls)
  OrbitMath                        burn calculators, return (UT, world delta-v)
  NodeService                      create / read / remove maneuver nodes
  NodeExecutor                     point at node, burn, cut off at zero remaining delta-v
Modules/
  OrbitalInfo, ManeuverPlanner, Ascent, Landing, Docking   each = settings + window + optional controller
UI/
  MainWindow, GoTab, PlanTab, InfoPanel (UitkForKsp2, oab-* styles)
```

Only one controller may drive the vessel at a time. Starting a module stops the running one, and the player pressing a control key or toggling SAS stops all of them.

## Game API from the reference code

- Throttle (ref): `vehicle.AtomicSet(new FlightCtrlStateIncremental { mainThrottle = t })`. Call from `Update`, not `FixedUpdate` (K2D2 comment). Read with `VesselComponent.flightCtrlState.mainThrottle`.
- Attitude (ref): `autopilot.Enabled = true; autopilot.SetMode(AutopilotMode.StabilityAssist); autopilot.SAS.lockedMode = false; autopilot.SAS.SetTargetOrientation(new Vector(frame, dir), false)`. Built-in modes such as `AutopilotMode.Retrograde` also work through `SetMode`. This uses the game's own SAS, so no custom PID is needed at first.
- RCS translation (ref): `FlightCtrlStateIncremental { X, Y, Z }`, with K2D2's axis remap: its Y is the game's Z, and its Z is the game's -Y. No RCS on/off toggle was found yet.
- Staging (ref): `VesselComponent.ActivateNextStage()`. K2D2 stages when any engine's tank fraction reaches 0.
- Nodes (ref): `new ManeuverNodeData(vessel.GlobalId, onManeuver, ut)`, `InitializeTransform()`, `SetManeuverState(conics)` when the patch is a `PatchedConicsOrbit`, `BurnVector = orbit.DeltaVToManeuverNodeCoordinates(ut, worldDv)`, `Game.SpaceSimulation.Maneuvers.AddNodeToVessel(node)`. Read with `GetNodesForVessel(guid)`. Remove with `RemoveNodesFromVessel`. A node after another node must have `onManeuver = true` and a later time.
- Remaining delta-v during a burn: not found in either mod. To find in phase 2 (candidates: the node's `BurnVector` as the game updates it, or `ManeuverPlanSolver`).
- Target (ref): `vessel.TargetObject` with `.CelestialBody`, `.Vessel`, `.Part` (docking port is a part).
- Orbit math (ref): FlightPlanRedux contains a port of MechJeb's `OrbitalManeuverCalculator` and `MechJebLib` (circularize, inclination, match planes, Hohmann/Lambert, suicide burn countdown). No Harmony patches are used by either mod.

## Status (as of 2026-12-29)

Read this section first. The "Game API from the reference code" and "Phase 2 plan" sections below are the original plan and are partly outdated.

### Next session: start here (handoff of 2026-12-29)

**Where we are.** The mod is now **Hamilton** 0.1.0, committed (`d0a99ca`, local only, no remote). Zip: `MJReduxProject/Deploy/Hamilton.zip` (holds `Hamilton.dll`, `swinfo.json`). The user is installing it in the real game and playing; they will report problems or say it is ready to release.

**Next, in order**
1. Fix what the user reports from the real game.
2. Release, only on the user's say-so: create the GitHub repo, set `Version Check` (raw `swinfo.json` URL) and `source` on the mod asset, `Deploy To Zip File` again, push, tag `v0.1.0`, GitHub release, SpaceDock (tick the AI content box). Steps are in the root `CLAUDE.md`. Ask before anything outward-facing.
3. Later ideas: "Launch to <planet>" in one click, tracking-center management of several ships.

**Not proven in game**
- Launch to target with **Dock on arrival** (Transfer with it docked; the final "Docked" message was fixed afterwards and not reflown).
- Atmosphere landing after the high-altitude braking fix: the engine stayed off high up, the rest of the descent is unseen. The user tests reentry (stages, fairings, legs). Targeted atmosphere landing needs Settings > Precise Reentry.
- Docking to a targeted port, a side-mounted port, a ship without reaction wheels; RCS switching back off.

**Known limits (also in README)**
- Airless ascent still ends a few degrees off the asked inclination (2.5 on the Mun).
- Transfer to a ship refuses when both orbits are within 15 km in height.
- `could not refresh the map marker` warnings while planning nodes: not examined.

**Automation.** `..\Tools\autotest` (`sweep-lib.sh` has `start`, `step`, `finish`; C# pieces beside it, updated to the `Hamilton` names). Compile check without Unity: `..\Tools\mjredux-check\check.rsp`. Editor save `mjredux_dock.json` in `ReduxNov2026`: two docking ships 146 m apart. Run long flights in the background with no timeout; never edit scripts in play mode.

### Older handoff (2026-12-24 to 2026-12-29)

**Hands-off test sweep, 2026-12-29 (`..\Tools\autotest\sweep-*.sh`, editor, `Lander R46-S`).** Passed: launch to Mun, targeted Mun landing (1 m), Mun ascent, return to Kerbin, transfer to a vessel + rendezvous (146 m), transfer to Mun, Plan tab (add, edit, delete, execute, clear). Open:
- **Atmosphere landing crashed (no target):** `AtmoLandingPilot.Entry` started engine braking at 73 km (thrust barely above 1.1 g makes `falling^2 / (full - g)` huge), spent the fuel stopping drift, then hit the ground.
- **Airless ascent uses Kerbin turn defaults (2-51 km):** nearly vertical on the Mun, 524 m/s circularization, 7.9 degrees inclination for 0 asked.
- Not tested: targeted Kerbin landing (Settings > Precise Reentry is off in the editor).

**Docking (phase 5), 2026-12-29.** `DockingPilot.cs`, Go > Rendezvous > Dock, within 500 m. Turns RCS on and off itself, controls from its own port, goes around the target ship if needed. Docked once hands-off (two Apollo craft, save `mjredux_dock.json` in `ReduxNov2026`). Translation input must be written in `VesselBehavior.OnAutopilotUpdate` (the game clears it each frame). Untested: a targeted port, a side-mounted port, a ship without reaction wheels.


**New UI and Go > Transfer to a moon or vessel: written 2026-12-25, compiles, not yet run in game. Next: the user's tests.** `TargetTransfer.cs` was extracted from `LaunchToTarget` (which now uses it), so retest launch to target. A `Controller` can list `Stages` for the shrunk window. Older notes below name windows that are gone (Target Planner, Maneuver Manager and so on).

First Duna flight (2026-12-25): the SOI switch came minutes after the predicted `EndUT`, so the pilot gave up. Fixed, untested: `Controller.Arrive` keeps waiting, corrections are skipped near or past the entry, and Go offers "Finish arrival at X" on a flyby path.
Second flight: the capture node sat about 480 s before periapsis (fit FAIL, orbit 33 x 394 km) and was flown anyway. Now also searched around `TimeToPe`, refused if not at periapsis, and an inexact node is not flown. Root cause not proven: see the `MJRedux TEST periapsis` log line.
Third flight: periapsis was found correctly, the node still came out early (cause unproven: long planning horizon or a wrong first burn duration). Now the capture is planned 15 minutes before periapsis, the fit re-centres once, and logs `MJRedux TEST fit centre`. Node burns auto-stage (`Staging.cs`, bottom-bar checkbox). Untested.
Review (2026-12-26): `node.Time` is the burn start (game XML doc and predictor). The early node came from a stale `BurnDuration` after the 5% throttle trim burn (inferred, not logged). `NodeFit.Settle` now rests at zero throttle and recomputes before centring. Hands-off flight 2026-12-29 (`Tools/autotest/run-duna.sh`): PASS, Duna 60.4 x 60.6 km, capture burn 52.4 s, node -26.2 s. The 900 s wait was still in place, so this does not prove `Settle` alone would do it.

**Phase 6, planetary transfers: written 2026-12-24, compiles, offline math tests pass. The user reports it worked well in game (2026-12-25).**

Planet to planet and moon back to its planet, in the Target Planner ("Planetary transfer": Plan transfer, Execute transfer). `TransferMath.cs` (propagation, Lambert, window search, ejection, aim point; tests in `..\Tools\mjredux-check\transfertest`, copy the file there before running), `TransferPilot.cs` (departure, corrections, trim, circularize; Execute again resumes, the target planet selected). Windows within 10Â° of a half-turn transfer are skipped (the plane is unstable there). An inclined parking orbit costs a lot: leave from a near-equatorial one.

Unverified: conic patch limit and `CelestialTilt` in game (logged at start; identity assumed), aiming on the prediction at interplanetary distance, warp over months, resume after reload.

Left out: gravity assists, split burns, auto-staging, moon to another planet, choosing a date.


**Phase 4b, landing on bodies with an atmosphere: written 2026-12-24. The user reports tests good (2026-12-24); the logs show one Kerbin landing without a target (2.0 m/s) and no targeted one. Duna test waits until planetary transfers exist (not planned yet).**

Decisions by the user: parachutes slow the craft, the engine assists if it is still too fast; a landing target is wanted from the first version; the mod never stages on its own (it only arms parachutes).

Code: `AtmoLandingPilot.cs` (deorbit node moved in time until the game's prediction is on target, plane change if more than 5 km aside, one correction node, entry, chute arming, engine braking, steering under chutes within 1 km), `ImpactReader.cs` (the game's prediction by reflection, lookup follows K2-D2: credit it in the README), `Descent.cs` (final descent shared with `LandingPilot.cs`, which now uses it too). `LandingWindow.cs` picks the pilot by `hasAtmosphere`.

Unverified: whether the prediction allows for parachutes, whether it re-solves after a node moves, whether setting `armedToggle` arms the chute, how steering under a canopy behaves. Expect misses of kilometres.

Left out: entry steering, engine-only landing, heat warnings, auto-staging, slope avoidance.

**Airless landing, waiting for a user test:** braking prediction and second correction, safer move-over, zero-thrust tolerance. The last "crash" was the craft running out of fuel. A targeted landing with inclination change ended within a few hundred metres.

**Also open:** a `NullReferenceException` once in a launch-to-target run (not examined); weak-engine and Kerbin refusals, abort during braking and far Rendezvous never tested; window positions are lost on each `Test In Editor`. Later: docking (phase 5), README with credits, release.

**Checking without Unity:** `..\Tools\mjredux-check\check.rsp` compiles the mod with Unity's csc (run from `MJReduxProject`; add new `.cs` files to the rsp): `"C:/Program Files/Unity/Hub/Editor/6000.6.8f1/Editor/Data/DotNetSdk/dotnet.exe" ".../DotNetSdk/sdk/8.0.318/Roslyn/bincore/csc.dll" -nologo @<full path to check.rsp>`. Math tests: copy `LandingMath.cs` into `..\Tools\mjredux-check\landtest`, then `dotnet run -c Release` there with `DOTNET_CLI_TELEMETRY_OPTOUT=1` and `DOTNET_GENERATE_ASPNET_CERTIFICATE=false`. Before editing scripts, check the user is not in play mode (`MJReduxProject/Temp/__Backupscenes` exists only in play mode).

### Older notes (2026-12-22)

**Tested by the user 2026-12-22:** window memory in session, ascent (defaults, 45° inclination, side boosters), manager edit/execute/delete (deleting the first node also removes the second: keep), planner execute all pass. Positions are lost on each `Test In Editor` (test folder rebuilt); check they persist in a real install. Unverified fix: manager list no longer scrolls (one-node layout). Open: Hohmann refuses existing nodes (so it cannot follow Match planes); one sluggish session, cause unknown (69 `could not refresh the map marker` warnings in that log). Local git repo at `MJRedux/` (nothing pushed). Next: plan phase 4, landing.

1. Test phase 2c (Maneuver Manager, `ManeuverManagerWindow.cs`, written 2026-12-22). Node list and revert ran; layout, the "Execute" label and saved window positions changed afterwards and are untested. Check: node list, delta-v and time buttons, revert, delete, "Execute" with two nodes, and deleting the first of two nodes.
   - Then test phase 3 (Ascent: `AscentPilot`, `AscentWindow`, written 2026-12-22, compiles, never run). Launch from the KSC to 100 km at 0°, then grep `MJRedux TEST ascent`. Also try a side-booster rocket and a non-zero inclination. Left out by plan: max-Q limit, roll control, launch to target plane, retrograde. The README must credit K2-D2 (CC BY-SA 4.0) for the staging fuel check. First flight (2026-12-22) reached 88.5 x 91.2 km for a 90 km target, i 0.43° for 0° (small error, open). Afterwards changed, untested: turn defaults 2-51 km shape 0.75 (close to K2-D2), 4x physics warp while coasting, Maneuver Manager layout.
2. In the same session fly one plane-change burn, then grep `MJRedux TEST` in `MJReduxProject/Logs/Editor.log` and compare the `result:` line (orbit reached against planned). This decides whether the "off-axis" leftover is a real error.
3. Confirm "Circularize at arrival" end to end (node fitted at the Mun, burn not confirmed).
4. Later: target hold for the manager (left out of 2c by user decision), then 3 Ascent, 4 Landing, 5 Docking. Plan each with the user before writing code.

### Done and confirmed in the editor

- Phase 1: launcher, Orbital Info.
- Maneuver Planner: circularize, set Ap/Pe, inclination, node executor with auto-warp, align before warp, warp easing during a burn.
- Hohmann to the Mun, prograde and retrograde: very accurate. **The user calls this accuracy non-negotiable.**
- Target Planner window (match planes, Hohmann), checkbox options.

### Written but not confirmed

- Match velocity, vessel-target Hohmann and its "match velocity" arrival node: never tested.
- A vessel or "Ascending/Descending node" choice in Match planes: not reported on.

### Code map (`MJReduxProject/Assets/MJRedux/Code`)

- `MJReduxPlugin`, `Launcher`, `Runner` (one `Controller` at a time), `GameUi`, `Fmt`, `AppIcon`
- `OrbitalInfoWindow`, `ManeuverPlannerWindow`, `TargetPlannerWindow`, `NodePanel` (shared lower half of both planners)
- `OrbitMath` (closed-form burns), `PlanStart`, `NodeFit` (centre and fit a node; `PlanController`), `NodeTools`
- `HohmannPlanner`, `ArrivalWatch`, `NodeExecutor`, `Attitude`, `VesselControl`
- `ManeuverManagerWindow` (phase 2c), `WindowMemory` (window positions, `windows.txt` in the mod folder)
- `AscentPilot`, `AscentWindow` (phase 3)
- `LaunchToTarget` (phase 3b, written 2026-12-22, compiles, never run): button in the Ascent window. Waits for the target plane, ascends to a parking orbit, match planes, Hohmann, match velocity (moon: ArrivalWatch circularizes). Logs `MJRedux TEST target`. To confirm in game: `launching, site N° from the predicted position` should be near 0 (else use GetRelSurfacePosition with ZupAtUT). Docking is still phase 5; landing (phase 4) is next.
- Added 2026-12-22 after the first flights (compiles, never run): course correction (`HohmannPlanner` with `correct`, also "Course correction" in the Target Planner; LaunchToTarget flies it after the transfer), small burns use less throttle and finish at 0.02 m/s (`NodeExecutor`), velocity-match nodes skip `NodeFit` (`PlannedBurn.NoFit`; the fit turned a 338 m/s match into 408 m/s and ended 110 km off).
- Second round, same day (compiles, never run): vessel targets finish with `Rendezvous` (node-free closed loop on relative position and velocity, also "Rendezvous now" in the Target Planner). The node match ended 26 km off because the game underestimates burn duration (planned 44 s, burned 87 s). Moon targets get a second correction half way; the correction also aims for low inclination.
- Phase 4, landing, first version (2026-12-24, compiles, never run in game): `LandingPilot`, `LandingWindow`, `LandingMath` (braking simulation, checked outside Unity). Airless bodies only, no target spot, no auto-staging, no slope avoidance. Logs `MJRedux TEST landing`. To confirm: the `start:` line compares our terrain lookup with the game radar height.
- After the first landing (2026-12-24): landed on the first try at 5.4 m/s. Changed since, untested: braking now ends about 200 m up and nearly stopped, drift is removed before descending; launch to target now circularizes at the moon itself (before, the node was only created, never flown); the executor and the waits slow a manual warp.
- Targeted landing (2026-12-24, compiles, targeting math checked outside Unity, never run in game): `LandingTarget` (the game's waypoint placement by reflection, one marker "MJRedux target"), and in `LandingPilot` plane change, deorbit search, node-free correction burn, side steering while braking, sideways move up to 3 km. To confirm: the picker starts from our button; `own position check off by` is near 0 (else the target conversion is wrong).
- First targeted flights (2026-12-24): picker, marker, coordinate check and plane change work. Braking ended 1.3 km short and the 20 m/s move-over flew into rising ground (29 m/s impact). Changed since, untested: finer prediction in the correction, a second correction 5 min before braking, move-over at 12 m/s that looks 400 m ahead and climbs first.
- Second targeted flight: all good until the move-over, then the craft free fell (impact 25 m/s matches a fall from the last logged 188 m). The controller had stopped without logging; suspected a momentary zero thrust reading (or an empty tank). Changed, untested: zero thrust must last 3 s before giving up, and every end is logged.

### Findings (learned in the editor)

- The formulas assume an instant burn. A node's time is the burn start, so `NodeFit` moves it half a burn earlier and fits the burn to the predicted orbit. Without this a 65 s plane change was 1.2° off.
- The game mispredicts a node planned inside another sphere of influence (inferred: changing the burn from 225 to 119 m/s barely changed the predicted orbit). So the moon circularize node is created on arrival (`ArrivalWatch`). It is not saved; after a reload use "Circularize at Pe", which also works on an open orbit.
- The predicted path updates a few frames after a node changes, and `PatchedConicsList` holds no patch during a finite burn.
- Setting the SAS mode every frame makes its buttons flicker.
- Aiming at the missing delta-v ourselves made the nose swing off the marker at the end of a plane change. Removed. Follow the game's marker.
- "Off-axis" (delta-v left across the burn direction): 20 to 58 m/s on a 1046 m/s plane change, 0.04 m/s on the Mun transfer. The plane still came out within 0.08°.
- Flight Plan Redux has no burn executor; it hands execution to K2-D2.
- The map's maneuver line cannot safely be hidden while a node is being adjusted.

- Open (2026-12-22): a 65 s plane change keeps the plane exact (0.06°) but misses the orbit shape: planned 1,007.9 x 1,014.2 km, reached 992.5 x 1,039.5 km, 24 m/s off-axis. Not fixed yet.

### Known gaps

- No auto-staging in the executor.
- Cancelled or game-cut auto-warp is not restarted.
- No interplanetary transfer, no moon-to-planet return.
- Closing the launcher and campaign unload paths are only lightly tested.
- Not yet made: `README.md` with credits, `.gitignore` allow-list, git repo, name/author/version on the mod asset.

## Phase 2 plan: maneuver planner and node executor

### What the reference code shows

- Pointing (ref, K2D2 `BurnManeuvre.cs`): `AutopilotMode.Maneuver` makes the game's SAS steer at the next node. No custom steering needed.
- Remaining delta-v (ref, K2D2 `BurnManeuvre.cs:130-147`): `vessel.Orbiter.ManeuverPlanSolver.GetVelocityAfterFirstManeuver(out ut)` gives the planned velocity after the burn. Remaining = that minus `vessel.Orbit.GetOrbitalVelocityAtUTZup(ut)`. The sign comes from a dot product with the direction captured at the start, so an overshoot reads negative. This is MechJeb's own method. `ManeuverNodeData.BurnRequiredDV` exists but K2D2 stopped using it.
- Node burn vector (ref, FlightPlanRedux `OrbitExtensions.cs:907-912`): local frame, x = radial out, y = normal, z = prograde. FlightPlanRedux notes the normal sign was flipped to match KSP2: confirm in the editor.
- A node's `Time` is the burn start (verified in Alarmy), so ignition is at `node.Time`.

### Math: own closed-form math first, MechJeb port later

The MechJeb port needs about 20-25 files, plus alglib (6 large files) for change Ap/Pe and Hohmann. The v0.1 operations all have short exact formulas when the burn is at an apsis or a node:

- Circularize at next Ap or Pe: prograde burn, `v_circ - v_apsis` from vis-viva.
- Change Pe (burn at Ap) and change Ap (burn at Pe): prograde burn, vis-viva.
- Change inclination: normal burn at the next AN or DN, `2 v sin(di/2)` split into normal and prograde parts.
- Match planes with target: same, at the relative AN/DN.
- Hohmann to target: see the next section. It is not a plain closed-form burn.

The MechJeb port (Lambert, "at a chosen time", fine intercepts) comes later if needed. GPL-3 already allows it.

### Hohmann transfer, precise version (user decision 2026-12-12)

MechJeb's Hohmann was often inexact. Here the closed-form Hohmann burn is only the first guess. The node is then refined against the game's own trajectory prediction, so the result matches what the map shows and what the burn will fly.

Inputs:
- Target: the current target, a vessel or a moon orbiting the same body as the ship.
- Arrival distance: for a vessel, the closest approach distance (default 200 m). For a moon, the periapsis altitude above its surface (default 30 km above the atmosphere or terrain).
- Moon only: orbit direction at arrival, prograde or retrograde (the side of the moon you pass). Default prograde.
- "Circularize at arrival" checkbox: for a moon, a second node at the moon periapsis, retrograde, that makes a circular orbit at that altitude. For a vessel, a second node at closest approach that matches the target's velocity (rendezvous).

Method:
1. First guess: closed-form Hohmann (phase angle wait time, prograde delta-v) from the two orbits' semi-major axes.
2. Create the node, wait for the game to update its prediction (the solver runs in its own update, so wait a frame or two), then read the result:
   - Moon: the node's `ManeuverTrajectoryPatch`, then its next patch inside the moon's sphere of influence. Read its periapsis and inclination (sign gives the side).
   - Vessel: sample the distance between the post-burn patch and the target's orbit around the arrival time, and take the minimum.
3. Adjust the node's prograde delta-v with a secant search until the result is within tolerance (moon: 1 km or 0.5%, vessel: 10 m or 5%), up to about 20 tries. Burn time stays at the guess; if no encounter is found, scan the delta-v over a range first. If the wrong moon side comes out, search the other branch.
4. If the checkbox is on, add the second node on the predicted patch (`onManeuver = true`) at the arrival time.
5. The status line reports the achieved value ("Pe 30.4 km, prograde"), never just "done".

Limits (shown as messages, not silent failures):
- Relative inclination above about 1 degree: closest approach and moon periapsis are poor. Suggest "Match planes" first. A normal delta-v component as a second search variable is a later improvement.
- Target with a different parent body (Kerbin orbit to Duna): needs an ejection burn. Not in v0.1.
- Moon back to its planet: not in v0.1.
- After the first burn, small execution errors move the arrival. A "fine-tune" button that re-runs step 3 on a mid-course node is a later improvement.
- Verify in the editor: the game accepts a node inside another sphere of influence, and the prediction updates within a few frames.

### New files

- `MJReduxRunner` (MonoBehaviour, DontDestroyOnLoad): calls the active controller's `Update()` every frame. Throttle must be set from `Update`.
- `VesselControl`: throttle (`FlightCtrlStateIncremental` + `AtomicSet`), SAS mode.
- `Nodes`: create a node from (UT, radial, normal, prograde), get next node, remove node.
- `OrbitMath`: the formulas above, each returning (UT, radial, normal, prograde).
- `NodeExecutor`: Idle, Warp (to 30 s before ignition, optional), Align (SAS Maneuver), Burn, Done. Throttle is full until the remaining burn is under 1 s, then proportional. Acceleration is measured from how fast remaining delta-v drops, so no engine-thrust API is needed. Stops at 0.1 m/s or on overshoot, removes the node, sets throttle 0 and SAS StabilityAssist. Abort button.
- `ManeuverPlannerWindow`: an operation selector, one input field when the operation needs one (km or degrees), "Create node", "Execute next node", "Execute all", an auto-warp toggle, and one status line.

### Risks

- The game's SAS may need time to settle on the node before ignition. Align starts 30 s early. If it is not pointed by ignition, the burn waits (needs a facing check: API still to find).
- Physics warp during a burn: the executor drops warp to 1x when the burn starts.

## Maneuver manager and fine tuner (phase 2c, added 2026-12-21)

Original design. KSP1 and Flight Plan Redux are inspiration only; nothing is copied.

- A separate window listing every node, one row each: number, time to it, delta-v, and the orbit that results
  (Ap, Pe, inclination, or the encounter). Selecting a row edits that node. Rows have delete and "execute up to here".
- Edit delta-v: prograde, normal and radial, each with minus and plus buttons and one shared step size
  (0.01, 0.1, 1, 10, 100 m/s). Each axis can be zeroed.
- Edit time: by the step (1 s, 10 s, 1 min, 10 min), by one orbit earlier or later, or snapped to Ap, Pe, AN or DN.
- A live result panel shows the orbit after the node and how it changed since editing started. "Revert" restores it.
- Target hold (the original idea): pick one result (Pe, Ap, inclination or closest approach) and the mod solves for
  the one delta-v axis that gives it, while the user adjusts the others. Reuses the Hohmann refiner's search, so it is
  built after phase 2b.

## Phases

1. Orbital info: project setup, launcher, one read-only window (Ap, Pe, time to Ap/Pe, period, inclination, eccentricity, situation, SOI, target distance and relative speed). Proves the UI and the launcher.
2. Maneuver planner and node executor: circularize at Ap/Pe/now, change Ap, change Pe, change inclination, match planes with target, Hohmann transfer to target, execute next node (and all nodes). Confirms throttle, attitude and node APIs.
3. Ascent: target altitude and inclination, gravity turn profile (start altitude, turn shape), auto-stage, limit to terminal velocity or a max-Q throttle limit (optional), coast to Ap, circularize through the executor.
4. Landing: deorbit burn, suicide burn timing, final descent with a touchdown speed, auto gear. Target landing at lat/long comes after v0.1.
5. Docking: select target port, kill relative speed, align to port axis, approach on RCS with a speed limit by distance. Requires RCS and an aligned SAS target orientation.

## License: GPL-3

- MJRedux is GPL-3. FlightPlanRedux and its MechJeb 2 port are GPL-3, so their code may be copied in.
- Copied files keep their original copyright headers. Add a one-line note at the top of each file we change: "Modified for MJRedux, <date>".
- K2D2Redux is CC BY-SA 4.0, which is one-way compatible with GPL-3. Code copied from it needs credit in `README.md`.
- The README credits MechJeb 2, Flight Plan / Flight Plan Redux and K2-D2 for any code copied from them.
