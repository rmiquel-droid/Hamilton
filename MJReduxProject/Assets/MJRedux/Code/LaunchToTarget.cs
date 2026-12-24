using System;
using System.Collections;
using KSP.Sim;
using KSP.Sim.impl;

namespace MJRedux
{
    // From the ground to a target around the same body: wait until the launch site passes under the target's
    // orbit plane, ascend into that plane to a parking orbit, clean up the plane, transfer, and for a vessel
    // close in on it. The phase with the target is waited out in the parking orbit by the Hohmann planner.
    internal class LaunchToTarget : Controller
    {
        private const double LaunchLead = 120;    // s before the plane passes overhead, about half an ascent
        private const double MinPhaseGap = 15000; // m between parking and target orbit, or the phase wait gets very long
        private const double PlaneTolerance = 0.1; // degrees
        private const double MoonPeriapsis = 30000; // m

        private readonly AscentSettings _set;
        private readonly Func<bool> _autoWarp;

        private VesselComponent _vessel;
        private IEnumerator _routine;
        private Controller _sub;
        private bool _warping;

        public LaunchToTarget(AscentSettings settings, Func<bool> autoWarp)
        {
            _set = settings;
            _autoWarp = autoWarp;
        }

        // Returns why this cannot start, or null.
        public static string Check(VesselComponent vessel, AscentSettings set)
        {
            var target = TargetPlannerWindow.TargetOrbit(vessel);
            if (target == null) return "Select a target first";
            if (target.referenceBody.bodyName != vessel.mainBody.bodyName) return "The target orbits a different body";
            if (vessel.Situation != VesselSituations.PreLaunch && vessel.Situation != VesselSituations.Landed)
                return "Launch to target starts from the ground";
            if (target.eccentricity >= 1) return "The target orbit must be closed";

            if (!vessel.TargetObject.IsCelestialBody)
            {
                double parking = vessel.mainBody.radius + set.TargetKm * 1000;
                if (parking > target.Periapsis - MinPhaseGap && parking < target.Apoapsis + MinPhaseGap)
                    return $"Set the orbit altitude at least {MinPhaseGap / 1000:N0} km below or above the target orbit";
            }

            set.Inclination = Math.Abs(vessel.Latitude); // not used for the heading here, only has to pass the check
            return AscentPilot.Check(vessel, set);
        }

        public override void Update()
        {
            var active = VesselControl.Vessel();
            if (active == null) { Status = "No active vessel"; Finished = true; return; }
            if (_vessel == null) _vessel = active;
            if (active.GlobalId != _vessel.GlobalId) { Stop(); Status = "The active vessel changed"; Finished = true; return; }
            _vessel = active;

            if (_routine == null) _routine = Run();
            if (!_routine.MoveNext()) Finished = true;
        }

        private IEnumerator Run()
        {
            var target = TargetPlannerWindow.TargetOrbit(_vessel);
            if (target == null) { Status = "Select a target first"; yield break; }
            bool moon = _vessel.TargetObject.IsCelestialBody;
            string moonName = moon ? _vessel.TargetObject.CelestialBody.bodyName : null;
            var body = _vessel.mainBody;

            double start = VesselControl.UT;
            Vector3d normal = Normal(target, start);
            Vector3d site = _vessel.Orbit.GetRelativePositionAtUTZup(start);
            double siteLatitude = Math.Asin(site.normalized.z) * 180 / Math.PI;
            if (Math.Abs(siteLatitude - _vessel.Latitude) > 1)
            {
                Log($"frame check failed: site latitude {siteLatitude:N2}° here, {_vessel.Latitude:N2}° in the game");
                Status = "Cannot work out the launch window (see the log)";
                yield break;
            }

            // ----- wait for the plane -----

            double inclination = Math.Acos(Math.Max(-1, Math.Min(1, normal.z))) * 180 / Math.PI;
            double omega = body.rotationPeriod > 0 ? 2 * Math.PI / body.rotationPeriod : 0;
            double launch = start;
            // A plane at or below the site's latitude is never crossed cleanly: launch now and match planes later.
            if (omega > 0 && Math.Min(inclination, 180 - inclination) > Math.Abs(siteLatitude) + 0.5
                && FindCrossing(site, normal, omega, start, body.rotationPeriod, out double crossing))
                launch = crossing - LaunchLead;
            Log($"window: target inclination {inclination:N2}°, site latitude {siteLatitude:N2}°, launch in {launch - start:N0} s");

            var wait = Wait(launch, "Launch window in ");
            while (wait.MoveNext()) yield return null;

            // Shows whether the site was turned the right way: should be close to zero.
            double off = Vector3d.Angle(Turn(site, omega * (VesselControl.UT - start)),
                _vessel.Orbit.GetRelativePositionAtUTZup(VesselControl.UT));
            Log($"launching, site {off:N2}° from the predicted position");

            // ----- ascent -----

            var set = _set;
            set.Inclination = Math.Abs(_vessel.Latitude);
            var ascent = new AscentPilot(set, _autoWarp, normal);
            _sub = ascent;
            while (Step()) yield return null;
            if (!ascent.Succeeded) yield break;

            // ----- match planes -----

            double planeError = Vector3d.Angle(Normal(_vessel.Orbit, VesselControl.UT), normal);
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

            _sub = new HohmannPlanner(_vessel, MoonPeriapsis, 200, false, moon);
            while (Step()) yield return null;
            if (NodeTools.Nodes(_vessel).Count == 0) yield break;
            if (moon && !ArrivalWatch.Pending) { Log("no encounter: " + Status); yield break; }
            _sub = new NodeExecutor(1, _autoWarp, false);
            while (Step()) yield return null;
            if (NodeTools.Nodes(_vessel).Count > 0) yield break;

            // ----- course correction -----

            _sub = new HohmannPlanner(_vessel, MoonPeriapsis, 200, false, false, true);
            while (Step()) yield return null;
            if (NodeTools.Nodes(_vessel).Count > 0)
            {
                _sub = new NodeExecutor(1, _autoWarp, false);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count > 0) yield break;
            }
            if (moon)
            {
                // A second correction half way: a tiny error right after the burn grows to kilometres on a long trip.
                if (_vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter)
                {
                    wait = Wait(VesselControl.UT + (_vessel.Orbit.EndUT - VesselControl.UT) / 2, "Mid-course correction in ");
                    while (wait.MoveNext()) yield return null;
                    _sub = new HohmannPlanner(_vessel, MoonPeriapsis, 200, false, false, true);
                    while (Step()) yield return null;
                    if (NodeTools.Nodes(_vessel).Count > 0)
                    {
                        _sub = new NodeExecutor(1, _autoWarp, false);
                        while (Step()) yield return null;
                        if (NodeTools.Nodes(_vessel).Count > 0) yield break;
                    }
                }
                // ----- arrival: wait for the moon's sphere of influence, then circularize -----

                if (_vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter)
                {
                    wait = Wait(_vessel.Orbit.EndUT + 60, "Arriving in ");
                    while (wait.MoveNext()) yield return null;
                }
                if (_vessel.mainBody.bodyName != moonName) { Log("the ship did not reach the moon"); Status = "The moon was not reached"; yield break; }
                ArrivalWatch.Cancel();
                VesselControl.StopWarp();
                string problem = OrbitMath.CircularizeAtPeriapsis(_vessel.Orbit, VesselControl.UT, out var circle);
                if (problem != null) { Status = problem; yield break; }
                _sub = new PlanController(_vessel, circle);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count == 0) yield break;
                _sub = new NodeExecutor(1, _autoWarp);
                while (Step()) yield return null;
                if (NodeTools.Nodes(_vessel).Count == 0) Log("done: orbiting the moon");
                yield break;
            }

            // ----- rendezvous -----

            _sub = new Rendezvous(_autoWarp);
            while (Step()) yield return null;
        }

        // Waits for a time, warping there when auto-warp is on.
        private IEnumerator Wait(double until, string label)
        {
            _warping = false;
            while (VesselControl.UT < until)
            {
                bool wanted = _autoWarp() && until - VesselControl.UT > 15;
                if (wanted && !_warping) VesselControl.WarpTo(until - 10);
                else if (!wanted && _warping && !_autoWarp()) VesselControl.StopWarp();
                _warping = wanted;
                if (!wanted) VesselControl.SlowWarp(until - VesselControl.UT, 10); // a warp set by hand
                Status = label + Fmt.Time(until - VesselControl.UT);
                yield return null;
            }
            VesselControl.StopWarp();
        }

        // Runs the current sub-controller for one frame. False once it has finished.
        private bool Step()
        {
            _sub.Update();
            Status = _sub.Status;
            return !_sub.Finished;
        }

        private static Vector3d Normal(IKeplerPatch orbit, double ut) =>
            Vector3d.Cross(orbit.GetRelativePositionAtUTZup(ut), orbit.GetOrbitalVelocityAtUTZup(ut)).normalized;

        // A point on the ground after the planet has turned by an angle (radians) about its pole, Z.
        private static Vector3d Turn(Vector3d p, double angle)
        {
            double c = Math.Cos(angle), s = Math.Sin(angle);
            return new Vector3d(p.x * c - p.y * s, p.x * s + p.y * c, p.z);
        }

        // The next time, at least LaunchLead from now, when the site passes through the plane (either direction).
        private static bool FindCrossing(Vector3d site, Vector3d normal, double omega, double start, double day, out double ut)
        {
            double Side(double t) => Vector3d.Dot(Turn(site, omega * (t - start)), normal);

            const int samples = 720;
            double previous = start + LaunchLead;
            double previousSide = Side(previous);
            for (int i = 1; i <= samples; i++)
            {
                double t = start + LaunchLead + day * i / samples;
                double side = Side(t);
                if ((side < 0) != (previousSide < 0))
                {
                    double low = previous, high = t;
                    for (int k = 0; k < 50; k++)
                    {
                        double mid = (low + high) / 2;
                        if ((Side(mid) < 0) == (previousSide < 0)) low = mid; else high = mid;
                    }
                    ut = (low + high) / 2;
                    return true;
                }
                previous = t;
                previousSide = side;
            }
            ut = 0;
            return false;
        }

        public override void Stop()
        {
            Log("stopped by the user");
            _sub?.Stop();
            VesselControl.StopWarp();
            VesselControl.SetThrottle(0);
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST target " + text);
    }
}
