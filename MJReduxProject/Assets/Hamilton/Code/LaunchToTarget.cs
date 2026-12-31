using System;
using System.Collections;
using KSP.Sim;
using KSP.Sim.impl;

namespace Hamilton
{
    // From the ground to a target. Another planet (or the parent of a moon): ascend around the equator, then
    // TransferPilot flies the rest. A target around the same body: wait until the launch site passes under the target's
    // orbit plane, ascend into that plane to a parking orbit, clean up the plane, transfer, and for a vessel
    // close in on it. The phase with the target is waited out in the parking orbit by the Hohmann planner.
    internal class LaunchToTarget : Controller
    {
        private const double LaunchLead = 120;    // s before the plane passes overhead, about half an ascent
        private const double MinPhaseGap = 15000; // m between parking and target orbit, or the phase wait gets very long
        private const double MoonPeriapsis = 30000; // m

        private readonly AscentSettings _set;
        private readonly Func<bool> _autoWarp;
        private readonly bool _dock;

        private VesselComponent _vessel;
        private IEnumerator _routine;
        private Controller _sub;

        public LaunchToTarget(AscentSettings settings, bool dock, Func<bool> autoWarp)
        {
            _set = settings;
            _dock = dock;
            _autoWarp = autoWarp;
            _toPlanet = Elsewhere(VesselControl.Vessel());
        }

        private bool _toPlanet;

        public override string[] Stages => _toPlanet ? new[] { "Ascent", "Depart", "Cruise", "Arrive" } : _dock
            ? new[] { "Window", "Ascent", "Planes", "Transfer", "Correct", "Arrive", "Dock" }
            : new[] { "Window", "Ascent", "Planes", "Transfer", "Correct", "Arrive" };

        // The target is a body that does not orbit the one we are at, so getting there leaves its sphere of influence.
        private static bool Elsewhere(VesselComponent vessel)
        {
            var target = vessel?.TargetObject;
            return target != null && target.IsCelestialBody && target.CelestialBody.bodyName != vessel.mainBody.bodyName
                && target.CelestialBody.referenceBody.bodyName != vessel.mainBody.bodyName;
        }

        // A low orbit just above the destination's air, the same default as Go > Transfer.
        private static double ArrivalAltitude(CelestialBodyComponent body) =>
            body.hasAtmosphere ? body.atmosphereDepth + 10000 : 30000;

        // Returns why this cannot start, or null.
        public static string Check(VesselComponent vessel, AscentSettings set)
        {
            var target = VesselControl.TargetOrbit(vessel);
            if (target == null) return "Select a target first";
            bool elsewhere = Elsewhere(vessel);
            if (!elsewhere && target.referenceBody.bodyName != vessel.mainBody.bodyName) return "The target orbits a different body";
            if (vessel.Situation != VesselSituations.PreLaunch && vessel.Situation != VesselSituations.Landed)
                return "Launch to target starts from the ground";
            if (elsewhere)
            {
                string problem = TransferPilot.Destination(vessel, out var destination);
                if (problem != null) return problem;
                // Found out now, not after the ascent.
                int patches = KSP.Game.PersistentProfileManager.ConicPatchLimit, needed = TransferPilot.AtMoon(vessel.mainBody) ? 2 : 3;
                if (patches < needed) return $"Raise the conic patch limit in the game settings to at least {needed}";
                set.Inclination = Math.Abs(vessel.Latitude);
                return AscentPilot.Check(vessel, set);
            }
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
            if (active.GlobalId != _vessel.GlobalId && (_sub as TargetTransfer)?.Docking != true) { Stop(); Status = "The active vessel changed"; Finished = true; return; }
            _vessel = active;

            if (_routine == null) _routine = Run();
            if (!_routine.MoveNext()) Finished = true;
        }

        private IEnumerator Run()
        {
            var target = VesselControl.TargetOrbit(_vessel);
            if (target == null) { Status = "Select a target first"; yield break; }
            var body = _vessel.mainBody;

            if (_toPlanet)
            {
                var flight = ToPlanet();
                while (flight.MoveNext()) yield return null;
                yield break;
            }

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

            var wait = Wait(launch, "Launch window in ", _autoWarp);
            while (wait.MoveNext()) yield return null;

            // Shows whether the site was turned the right way: should be close to zero.
            double off = Vector3d.Angle(Turn(site, omega * (VesselControl.UT - start)),
                _vessel.Orbit.GetRelativePositionAtUTZup(VesselControl.UT));
            Log($"launching, site {off:N2}° from the predicted position");

            // ----- ascent -----

            StageIndex = 1;
            var set = _set;
            set.Inclination = Math.Abs(_vessel.Latitude);
            var ascent = new AscentPilot(set, _autoWarp, normal);
            _sub = ascent;
            while (Step()) yield return null;
            if (!ascent.Succeeded) yield break;

            // ----- the rest, from the parking orbit -----

            _sub = new TargetTransfer(_vessel, MoonPeriapsis, 200, false, true, true, _dock, _autoWarp);
            while (Step()) { StageIndex = 2 + _sub.StageIndex; yield return null; }
        }

        private IEnumerator ToPlanet()
        {
            string error = TransferPilot.Destination(_vessel, out var destination);
            if (error != null) { Status = error; yield break; }

            var set = _set;
            set.Inclination = Math.Abs(_vessel.Latitude); // around the equator, eastwards
            var ascent = new AscentPilot(set, _autoWarp);
            _sub = ascent;
            while (Step()) yield return null;
            if (!ascent.Succeeded) yield break;

            double altitude = ArrivalAltitude(destination);
            error = TransferPilot.Check(_vessel, destination, altitude, true, true);
            if (error != null) { Status = error; yield break; }
            _sub = new TransferPilot(_vessel, destination, altitude, false, true, true, _autoWarp);
            while (Step()) { StageIndex = 1 + _sub.StageIndex; yield return null; }
        }

        // Runs the current sub-controller for one frame. False once it has finished.
        private bool Step()
        {
            _sub.Update();
            Status = _sub.Status;
            return !_sub.Finished;
        }

        internal static Vector3d Normal(IKeplerPatch orbit, double ut) =>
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

        private static void Log(string text) => HamiltonPlugin.Log.LogInfo("Hamilton target " + text);
    }
}
