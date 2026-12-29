using System;
using KSP.Sim;
using KSP.Sim.impl;
using UnityEngine;

namespace MJRedux
{
    internal struct AscentSettings
    {
        public double TargetKm, Inclination, TurnStartKm, TurnEndKm, TurnShape;
            }

    // Flies from the ground to a circular orbit: gravity turn by altitude until the apoapsis reaches the target,
    // coast out of the atmosphere, then a circularize node flown by the node executor.
    internal class AscentPilot : Controller
    {
        private enum Mode { Launch, Climb, Coast, Node, Circularize }

        private const double TaperMeters = 2000;  // throttle falls off over the last part of the apoapsis climb
        private const double TopUpMeters = 500;   // drag may lower the apoapsis this much before a new push
        private const double StuckAfter = 5;      // seconds without climbing before warning

        private readonly AscentSettings _set;
        private readonly Func<bool> _autoWarp;

        private Mode _mode = Mode.Launch;
        private VesselComponent _vessel;
        private Controller _sub;                  // node creation or node execution
        private double _heading;
        private double _turnStart, _turnEnd, _turnShape; // km, km, exponent
        private readonly Vector3d? _plane;        // normal of the orbit plane to ascend into, instead of the inclination
        public bool Succeeded { get; private set; }
        private double _launchUT;
        private bool _pushing;                    // coasting, but burning to restore the apoapsis
        private bool _warping;                    // physics warp was set for the coast
        private readonly Staging _staging = new Staging();

        public AscentPilot(AscentSettings settings, Func<bool> autoWarp, Vector3d? plane = null)
        {
            _plane = plane;
            _set = settings;
            _autoWarp = autoWarp;
        }

        // Returns why this ascent cannot start, or null.
        public static string Check(VesselComponent vessel, AscentSettings set)
        {
            var body = vessel.mainBody;
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            if (set.TargetKm <= 0 || (body.hasAtmosphere && set.TargetKm * 1000 <= body.atmosphereDepth))
                return body.hasAtmosphere ? $"The altitude must be above {body.atmosphereDepth / 1000:N0} km" : "The altitude must be above 0";
            if (set.TurnEndKm <= set.TurnStartKm || set.TurnShape <= 0) return "The turn needs an end above its start and a shape above 0";
            if (vessel.Orbit.Apoapsis - body.radius > set.TargetKm * 1000) return "The apoapsis is already above the target";
            double latitude = Math.Abs(vessel.Latitude);
            if (Math.Abs(set.Inclination) > 90) return "The inclination must be between -90 and 90";
            if (Math.Abs(set.Inclination) < latitude - 0.5) return $"The inclination cannot be below the launch latitude ({latitude:N1}°)";
            return null;
        }

        // Compass heading for the wanted inclination, allowing for the speed the planet's rotation already gives.
        // A negative inclination heads south of east.
        private double Heading(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            double latitude = vessel.Latitude * Math.PI / 180;
            double sin = Math.Min(1, Math.Cos(_set.Inclination * Math.PI / 180) / Math.Cos(latitude));
            double azimuth = Math.Asin(sin);
            if (_set.Inclination < 0) azimuth = Math.PI - azimuth;

            double orbit = Math.Sqrt(body.gravParameter / (body.radius + _set.TargetKm * 1000));
            double ground = body.rotationPeriod > 0 ? 2 * Math.PI * body.radius * Math.Cos(latitude) / body.rotationPeriod : 0;
            double east = orbit * Math.Sin(azimuth) - ground;
            double north = orbit * Math.Cos(azimuth);
            return Math.Atan2(east, north) * 180 / Math.PI;
        }

        // Points the heading at the velocity still missing in the wanted plane. Left alone for the last 200 m/s.
        private void SteerIntoPlane(VesselComponent vessel)
        {
            if (!_plane.HasValue) return;
            double now = VesselControl.UT;
            Vector3d up = vessel.Orbit.GetRelativePositionAtUTZup(now).normalized;
            Vector3d v = vessel.Orbit.GetOrbitalVelocityAtUTZup(now);
            double speed = Math.Sqrt(vessel.mainBody.gravParameter / (vessel.mainBody.radius + _set.TargetKm * 1000));
            Vector3d want = Vector3d.Cross(_plane.Value, up).normalized * speed - (v - up * Vector3d.Dot(v, up));
            if (want.magnitude < 200) return;
            Vector3d east = Vector3d.Cross(new Vector3d(0, 0, 1), up).normalized;
            Vector3d north = Vector3d.Cross(up, east);
            _heading = Math.Atan2(Vector3d.Dot(want, east), Vector3d.Dot(want, north)) * 180 / Math.PI;
        }


        public override void Update()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { Fail("No active vessel"); return; }
            if (_vessel != null && vessel.GlobalId != _vessel.GlobalId) { Fail("The active vessel changed"); return; }
            _vessel = vessel;

            var body = vessel.mainBody;
            double target = _set.TargetKm * 1000;
            double altitude = vessel.AltitudeFromSeaLevel;
            double apoapsis = vessel.Orbit.Apoapsis - body.radius;
            double now = VesselControl.UT;

            switch (_mode)
            {
                case Mode.Launch:
                    _heading = Heading(vessel);
                    SteerIntoPlane(vessel);
                    _launchUT = now;
                    // The default turn is made for Kerbin's air. Without air, lean over right after lift-off,
                    // or the climb is nearly vertical. Values the player changed are kept.
                    (_turnStart, _turnEnd, _turnShape) = !body.hasAtmosphere && _set.TurnStartKm == 2 && _set.TurnEndKm == 51 && _set.TurnShape == 0.75
                        ? (altitude / 1000 + 0.1, altitude / 1000 + 5, 0.5)
                        : (_set.TurnStartKm, _set.TurnEndKm, _set.TurnShape);
                    VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
                    VesselControl.SetThrottle(1);
                    _staging.Ignite(vessel, now);
                    Log($"launch: target {_set.TargetKm:N0} km, inclination {_set.Inclination:N1}°, heading {_heading:N1}°, turn {_turnStart:N1}-{_turnEnd:N1} km shape {_turnShape}");
                    _mode = Mode.Climb;
                    return;

                case Mode.Climb:
                    _staging.Update(vessel, now);
                    SteerIntoPlane(vessel);
                    double turn = Math.Max(0, Math.Min(1, (altitude / 1000 - _turnStart) / (_turnEnd - _turnStart)));
                    double elevation = 90 - 90 * Math.Pow(turn, _turnShape);
                    Point(vessel, elevation);
                    if (apoapsis >= target)
                    {
                        VesselControl.SetThrottle(0);
                        Log($"cutoff: apoapsis {apoapsis / 1000:N1} km at altitude {altitude / 1000:N1} km");
                        _mode = Mode.Coast;
                        return;
                    }
                    VesselControl.SetThrottle(Taper(target - apoapsis));
                    Status = now - _launchUT > StuckAfter && vessel.SrfSpeedMagnitude < 1
                        ? "Not moving: check staging and engines"
                        : $"Climbing: pitch {elevation:N0}°, Ap {Fmt.Dist(apoapsis)}";
                    return;

                case Mode.Coast:
                    VesselControl.SetSas(vessel, AutopilotMode.Prograde);
                    bool inAir = body.hasAtmosphere && altitude < body.atmosphereDepth;
                    if (inAir && apoapsis < target - TopUpMeters) _pushing = true;
                    if (apoapsis >= target) _pushing = false;
                    CoastWarp(inAir && !_pushing);
                    if (_pushing) _staging.Update(vessel, now);
                    VesselControl.SetThrottle(_pushing ? Taper(target - apoapsis) : 0);
                    Status = $"Coasting: altitude {Fmt.Dist(altitude)}, Ap {Fmt.Dist(apoapsis)}";
                    if (!inAir) _mode = Mode.Node;
                    return;

                case Mode.Node:
                    VesselControl.SetThrottle(0);
                    if (_sub == null)
                    {
                        // shortcut: if the apoapsis is under 15 s away the node lands one orbit later; plan earlier if that happens.
                        string error = OrbitMath.Plan(Op.CircularizeAp, vessel.Orbit, now, 0, null, out var plan);
                        if (error != null) { Fail(error); return; }
                        _sub = new PlanController(vessel, plan);
                    }
                    if (!RunSub()) return;
                    if (NodeTools.Nodes(vessel).Count == 0) { Fail(Status); return; }
                    _sub = new NodeExecutor(1, _autoWarp);
                    _mode = Mode.Circularize;
                    return;

                case Mode.Circularize:
                    if (!RunSub()) return;
                    if (NodeTools.Nodes(vessel).Count > 0) { Fail(Status); return; } // the executor gave up
                    var orbit = vessel.Orbit;
                    string reached = $"{(orbit.Periapsis - body.radius) / 1000:N1} x {(orbit.Apoapsis - body.radius) / 1000:N1} km, i {orbit.inclination:N2}°";
                    Log("done: orbit " + reached);
                    Status = "In orbit: " + reached;
                    Succeeded = true;
                    Finished = true;
                    return;
            }
        }

        // Inside the atmosphere the game only allows physics warp, up to 4x. Set once, so the player can change it.
        private void CoastWarp(bool wanted)
        {
            wanted = wanted && _autoWarp();
            if (wanted == _warping) return;
            _warping = wanted;
            if (!wanted) { VesselControl.StopWarp(); return; }
            var warp = VesselControl.Game?.ViewController?.TimeWarp;
            if (warp == null) return;
            int index = 0;
            while (index < 6 && warp.GetRate(index + 1) <= 4) index++;
            warp.SetRateIndex(index, false);
        }

        // Runs the current sub-controller for one frame. True once it has finished.
        private bool RunSub()
        {
            _sub.Update();
            Status = _sub.Status;
            if (!_sub.Finished) return false;
            if (_mode == Mode.Node) _sub = null;
            return true;
        }

        private static float Taper(double missing) => (float)Math.Max(0.05, Math.Min(1, missing / TaperMeters));

        // Holds the nose at an elevation above the horizon, on the launch heading (K2-D2's method).
        private void Point(VesselComponent vessel, double elevation)
        {
            var telemetry = Attitude.Telemetry(vessel);
            var autopilot = vessel.Autopilot;
            if (telemetry == null || autopilot == null) return;
            var up = telemetry.HorizonUp;
            Vector3d direction = QuaternionD.Euler(-elevation, _heading, 0) * Vector3d.forward;
            autopilot.SAS.lockedMode = false;
            autopilot.SAS.SetTargetOrientation(new Vector(up.coordinateSystem, direction), false);
        }

        private void Fail(string reason)
        {
            VesselControl.SetThrottle(0);
            Log("abort: " + reason);
            Status = reason;
            Finished = true;
        }

        public override void Stop()
        {
            Log("stopped by the user");
            _sub?.Stop();
            CoastWarp(false);
            VesselControl.SetThrottle(0);
            var vessel = VesselControl.Vessel();
            if (vessel != null) VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST ascent " + text);
    }
}
