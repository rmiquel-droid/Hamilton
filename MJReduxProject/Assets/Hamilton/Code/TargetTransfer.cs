using System;
using System.Collections;
using KSP.Sim;
using KSP.Sim.impl;

namespace Hamilton
{
    // From an orbit to a moon or vessel around the same body: clean up the plane, transfer, correct the course,
    // then circularize at the moon or close in on the vessel. A moon already on the path is picked up from the
    // correction, so flying it again after an abort carries on.
    internal class TargetTransfer : Controller
    {
        private const double PlaneTolerance = 0.1; // degrees
        private const double MinHeightGap = 15000; // m between the two orbits, or the phase wait gets very long

        private readonly VesselComponent _vessel;
        private readonly double _periapsis;        // wanted periapsis altitude at a moon, m
        private readonly double _approach;         // wanted closest approach to a vessel, m
        private readonly bool _retrograde, _circularize, _closeIn;
        private readonly bool _dock;               // at a vessel: dock once there
        private readonly Func<bool> _autoWarp;

        private IEnumerator _routine;
        private Controller _sub;

        public TargetTransfer(VesselComponent vessel, double periapsis, double approach, bool retrograde, bool circularize,
            bool closeIn, bool dock, Func<bool> autoWarp)
        {
            _vessel = vessel;
            _periapsis = periapsis;
            _approach = approach;
            _retrograde = retrograde;
            _circularize = circularize;
            _closeIn = closeIn || dock;
            _dock = dock;
            _autoWarp = autoWarp;
        }

        public bool Docking => _sub is DockingPilot;

        public override string[] Stages => _dock
            ? new[] { "Planes", "Transfer", "Correct", "Arrive", "Dock" }
            : new[] { "Planes", "Transfer", "Correct", "Arrive" };

        // True when the path already meets this moon.
        private static bool OnTheWay(VesselComponent vessel, string moonName) =>
            vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter
            && (vessel.Orbit as IPatchedOrbit)?.NextPatch?.referenceBody.bodyName == moonName;

        // Returns why this cannot start, or null.
        public static string Check(VesselComponent vessel, double periapsis, bool circularize)
        {
            var target = VesselControl.TargetOrbit(vessel);
            if (target == null) return "Select a target first";
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            if (vessel.LandedOrSplashed || vessel.Situation == VesselSituations.PreLaunch) return "Get into orbit first";
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            if (target.referenceBody.bodyName != body.bodyName) return "The target orbits a different body";

            bool moon = vessel.TargetObject.IsCelestialBody;
            if (moon)
            {
                var there = vessel.TargetObject.CelestialBody;
                double air = there.hasAtmosphere ? there.atmosphereDepth : 0;
                if (circularize && periapsis < air)
                    return $"That periapsis is inside the atmosphere: use at least {air / 1000 + 1:N0} km or do not circularize";
                if (OnTheWay(vessel, there.bodyName)) return null;
            }

            if (orbit.eccentricity >= 1 || target.eccentricity >= 1) return "Both orbits must be closed";
            if (orbit.Periapsis < body.radius + (body.hasAtmosphere ? body.atmosphereDepth : 0))
                return "Get into a closed orbit above the atmosphere first";
            double ut = VesselControl.UT;
            if (Vector3d.Angle(LaunchToTarget.Normal(orbit, ut), LaunchToTarget.Normal(target, ut)) > 90)
                return "Your orbit goes the opposite way to the target's";
            if (!moon && orbit.Apoapsis > target.Periapsis - MinHeightGap && orbit.Periapsis < target.Apoapsis + MinHeightGap)
                return "The orbits are too close in height: use Rendezvous, or change your orbit";
            return null;
        }

        public override void Update()
        {
            var active = VesselControl.Vessel();
            // Docking merges the two ships, so their id may change; the docking pilot watches for that itself.
            if (active == null || (active.GlobalId != _vessel.GlobalId && !Docking)) { Stop(); Status = "The active vessel changed"; Finished = true; return; }
            if (_routine == null) _routine = Run();
            if (!_routine.MoveNext()) Finished = true;
        }

        private IEnumerator Run()
        {
            var target = VesselControl.TargetOrbit(_vessel);
            if (target == null) { Status = "Select a target first"; yield break; }
            bool moon = _vessel.TargetObject.IsCelestialBody;
            string moonName = moon ? _vessel.TargetObject.CelestialBody.bodyName : null;
            bool resume = moon && OnTheWay(_vessel, moonName);

            if (!resume)
            {
                // ----- match planes -----

                double planeError = Vector3d.Angle(LaunchToTarget.Normal(_vessel.Orbit, VesselControl.UT),
                    LaunchToTarget.Normal(target, VesselControl.UT));
                Log($"parking orbit, plane error {planeError:N2}°");
                if (planeError > PlaneTolerance)
                {
                    string error = OrbitMath.MatchPlanesEarliest(_vessel.Orbit, VesselControl.UT, target, out var plan);
                    if (error != null) { Status = error; yield break; }
                    _sub = new PlanController(_vessel, plan);
                    while (Step()) yield return null;
                    if (NodeTools.Nodes(_vessel).Count == 0) yield break;
                    _sub = new NodeExecutor(1, _autoWarp);
                    while (Step()) yield return null;
                    if (NodeTools.Nodes(_vessel).Count > 0) yield break; // the executor gave up
                }

                // ----- transfer -----

                StageIndex = 1;
                // For a moon the planner is always asked to circularize: its arrival watch is the sign that it found an encounter.
                ArrivalWatch.Cancel();
                _sub = new HohmannPlanner(_vessel, _periapsis, _approach, _retrograde, moon);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count == 0) yield break;
                if (moon && !ArrivalWatch.Pending) { Log("no encounter: " + Status); yield break; }
                if (!_circularize) ArrivalWatch.Cancel();
                _sub = new NodeExecutor(1, _autoWarp, false);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count > 0) yield break;
            }

            // ----- course correction -----

            StageIndex = 2;
            if (!TooLateToCorrect(moonName))
            {
                _sub = new HohmannPlanner(_vessel, _periapsis, _approach, _retrograde, false, true);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count > 0)
                {
                    _sub = new NodeExecutor(1, _autoWarp, false);
                    while (Step()) yield return null;
                    if (NodeTools.Nodes(_vessel).Count > 0) yield break;
                }
            }
            if (moon)
            {
                // A second correction half way: a tiny error right after the burn grows to kilometres on a long trip.
                if (_vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter && !TooLateToCorrect(moonName))
                {
                    var half = Wait(VesselControl.UT + (_vessel.Orbit.EndUT - VesselControl.UT) / 2, "Mid-course correction in ", _autoWarp);
                    while (half.MoveNext()) yield return null;
                    if (!TooLateToCorrect(moonName))
                    {
                        _sub = new HohmannPlanner(_vessel, _periapsis, _approach, _retrograde, false, true);
                        while (Step()) yield return null;
                    }
                    if (NodeTools.Nodes(_vessel).Count > 0)
                    {
                        _sub = new NodeExecutor(1, _autoWarp, false);
                        while (Step()) yield return null;
                        if (NodeTools.Nodes(_vessel).Count > 0) yield break;
                    }
                }

                // ----- arrival: wait for the moon's sphere of influence, then circularize -----

                StageIndex = 3;
                if (_vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter)
                {
                    var arrive = Arrive(moonName, _vessel.Orbit.EndUT, "Arriving in ", _autoWarp);
                    while (arrive.MoveNext()) yield return null;
                }
                if (_vessel.mainBody.bodyName != moonName) { Log("the ship did not reach the moon"); Status = "The moon was not reached"; yield break; }
                ArrivalWatch.Cancel();
                VesselControl.StopWarp();
                if (!_circularize)
                {
                    Status = $"At {moonName}: periapsis {(_vessel.Orbit.Periapsis - _vessel.mainBody.radius) / 1000:N1} km";
                    Log(Status);
                    yield break;
                }
                // Planned close to the periapsis: a node made hours ahead can come out early.
                if (_vessel.Orbit.TimeToPe > 900)
                {
                    var near = Wait(VesselControl.UT + _vessel.Orbit.TimeToPe - 900, "Periapsis in ", _autoWarp);
                    while (near.MoveNext()) yield return null;
                    VesselControl.StopWarp();
                }
                string problem = OrbitMath.CircularizeAtPeriapsis(_vessel.Orbit, VesselControl.UT, out var circle);
                if (problem != null) { Status = problem; yield break; }
                var planner = new PlanController(_vessel, circle);
                _sub = planner;
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count == 0) yield break;
                if (!planner.Exact) { Status += ". Not flown: check the node in Plan"; yield break; }
                _sub = new NodeExecutor(1, _autoWarp);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count == 0) Log("done: orbiting the moon");
                yield break;
            }

            // ----- rendezvous -----

            StageIndex = 3;
            if (!_closeIn) { Status = "Transfer flown. Use Rendezvous to close in"; yield break; }
            _sub = new Rendezvous(_autoWarp);
            while (Step()) yield return null;
            if (!_dock) yield break;

            // Docking itself says why it cannot go on, for one if the rendezvous ended too far away.
            StageIndex = 4;
            _sub = new DockingPilot();
            while (Step()) yield return null;
        }

        // Inside the moon's sphere already, or so close that the burn would fall past the entry.
        private bool TooLateToCorrect(string moonName) =>
            moonName != null && (_vessel.mainBody.bodyName == moonName || _vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter
                && _vessel.Orbit.EndUT - VesselControl.UT < 900);

        // Runs the current sub-controller for one frame. False once it has finished.
        private bool Step()
        {
            _sub.Update();
            Status = _sub.Status;
            return !_sub.Finished;
        }

        public override void Stop()
        {
            Log("stopped");
            _sub?.Stop();
            VesselControl.StopWarp();
            VesselControl.SetThrottle(0);
        }

        private static void Log(string text) => HamiltonPlugin.Log.LogInfo("Hamilton target " + text);
    }
}
