using System;
using KSP.Sim;
using KSP.Sim.impl;

namespace MJRedux
{
    // Lands on a body without atmosphere, wherever the path goes: deorbit burn if needed, coast, braking planned
    // every frame by simulating it (LandingMath), then an upright descent to the ground.
    internal class LandingPilot : Controller
    {
        private enum Mode { Start, Deorbit, Coast, Brake, TouchDown }

        private const double PlanThrust = 0.9;    // share of full thrust the braking is timed for
        private const double MinTwr = 1.2;        // full thrust over surface gravity
        private const double HandOverSpeed = 10;  // m/s surface speed where braking turns into touching down
        private const double MaxTiltDeg = 20;     // lean while coming straight down
        private const double DriftTiltDeg = 45;   // lean while stopping the sideways drift
        private const double DriftSpeed = 1;      // m/s sideways that counts as drifting
        private const double DriftFloor = 30;     // m above ground under which the descent no longer waits for the drift
        private const double AimDeg = 30;         // no braking thrust while pointing further off than this
        private const double GearAt = 500;        // m above ground
        private const double WarpMargin = 30;     // s before braking at 1x, to turn the ship

        private readonly double _touchSpeed;
        private readonly bool _gear;
        private readonly Func<bool> _autoWarp;

        private Mode _mode = Mode.Start;
        private VesselComponent _vessel;
        private Controller _sub;                  // deorbit node creation or execution
        private double _brakeUT = double.NaN;     // when braking is expected to start
        private double _requestedUT = double.NaN, _warpEndUT = double.NaN;
        private bool _gearDone;
        private double _nextLogUT;
        private string _lastTouch = "";

        public LandingPilot(double touchSpeed, bool gear, Func<bool> autoWarp)
        {
            _touchSpeed = touchSpeed;
            _gear = gear;
            _autoWarp = autoWarp;
        }

        // Returns why a landing cannot start, or null.
        public static string Check(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            if (body.hasAtmosphere) return "Only bodies without atmosphere for now";
            if (vessel.LandedOrSplashed) return "Already on the ground";
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            double accel = VesselControl.FullAcceleration(vessel);
            if (accel <= 0) return "No active engine: stage or activate it first";
            double g = body.gravParameter / (body.radius * body.radius);
            if (accel < g * MinTwr) return $"Too little thrust: {accel:N1} m/s² against gravity of {g:N1} m/s²";
            return null;
        }

        public override void Update()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { End("No active vessel"); return; }
            if (_vessel != null && vessel.GlobalId != _vessel.GlobalId) { End("The active vessel changed"); return; }
            _vessel = vessel;

            var body = vessel.mainBody;
            double now = VesselControl.UT;
            var orbit = vessel.Orbit;
            Vector3d r = orbit.GetRelativePositionAtUTZup(now);
            Vector3d v = orbit.GetOrbitalVelocityAtUTZup(now);
            double mu = body.gravParameter;
            double spin = body.rotationPeriod > 0 ? 2 * Math.PI / body.rotationPeriod : 0;
            Vector3d surface = LandingMath.SurfaceVelocity(r, v, spin);
            double altitude = vessel.AltitudeFromTerrain;

            if (_mode != Mode.Start && _mode != Mode.Deorbit)
            {
                if (vessel.LandedOrSplashed)
                {
                    Log($"landed at {surface.magnitude:N1} m/s (just before: {_lastTouch})");
                    End("Landed");
                    return;
                }
                if (_gear && !_gearDone && altitude < GearAt)
                {
                    vessel.SetActionGroup(KSPActionGroup.Gear, true);
                    _gearDone = true;
                }
            }

            switch (_mode)
            {
                case Mode.Start:
                    // The terrain lookup is unproven: compare it with the game's own radar height once.
                    Log($"start: height {altitude:N0} m, own lookup {Height(body, r, 0, spin):N0} m, thrust {VesselControl.FullAcceleration(vessel):N1} m/s²");
                    _mode = orbit.Periapsis > body.radius ? Mode.Deorbit : Mode.Coast;
                    return;

                case Mode.Deorbit:
                    Deorbit(vessel, now);
                    return;

                case Mode.Coast:
                    Coast(vessel, r, v, surface, now, mu, spin);
                    return;

                case Mode.Brake:
                {
                    double full = VesselControl.FullAcceleration(vessel);
                    if (full <= 0) { End("No active engine: stage or check the fuel"); return; }
                    VesselControl.SlowWarp(0, 0);
                    if (surface.magnitude < HandOverSpeed) { Log($"touching down from {altitude:N0} m, {surface.magnitude:N1} m/s"); _mode = Mode.TouchDown; return; }
                    double share = LandingMath.Throttle(r, v, mu, spin, full, (p, t) => Height(body, p, t, spin));
                    double off = Attitude.PointZup(vessel, surface * -1);
                    VesselControl.SetThrottle(off >= 0 && off < AimDeg ? (float)share : 0);
                    Status = $"Braking: {Fmt.Dist(altitude)} up, {surface.magnitude:N0} m/s, throttle {share * 100:N0}%";
                    if (now >= _nextLogUT)
                    {
                        _nextLogUT = now + 5;
                        Log($"braking: height {altitude:N0} m, speed {surface.magnitude:N0} m/s, throttle {share:N2}, nose {off:N0}° off");
                    }
                    return;
                }

                case Mode.TouchDown:
                    TouchDown(vessel, r, surface, mu, altitude);
                    return;
            }
        }

        // Lowers the periapsis below the ground with one node at the apoapsis, so the path comes down.
        private void Deorbit(VesselComponent vessel, double now)
        {
            if (_sub == null)
            {
                double km = -Math.Max(2000, 0.02 * vessel.mainBody.radius) / 1000;
                string error = OrbitMath.Plan(Op.SetPe, vessel.Orbit, now, km, null, out var plan);
                if (error != null) { End(error); return; }
                _sub = new PlanController(vessel, plan);
            }
            _sub.Update();
            Status = "Deorbit: " + _sub.Status;
            if (!_sub.Finished) return;

            if (_sub is PlanController)
            {
                if (NodeTools.Nodes(vessel).Count == 0) { End(Status); return; }
                _sub = new NodeExecutor(1, _autoWarp, false);
                return;
            }
            if (NodeTools.Nodes(vessel).Count > 0) { End(Status); return; } // the executor gave up
            _sub = null;
            _mode = Mode.Coast;
        }

        private void Coast(VesselComponent vessel, Vector3d r, Vector3d v, Vector3d surface, double now, double mu, double spin)
        {
            var body = vessel.mainBody;
            double accel = VesselControl.FullAcceleration(vessel) * PlanThrust;
            if (accel <= 0) { End("No active engine: stage or check the fuel"); return; }
            VesselControl.SetThrottle(0);

            if (LandingMath.Clearance(r, v, mu, spin, accel, (p, t) => Height(body, p, t, spin)) <= LandingMath.Gate)
            {
                Log($"braking starts at {vessel.AltitudeFromTerrain:N0} m, {surface.magnitude:N0} m/s");
                VesselControl.StopWarp();
                _mode = Mode.Brake;
                return;
            }

            // The prediction only times the warp; the check above is what starts the braking.
            if (double.IsNaN(_brakeUT) || now > _brakeUT + 2)
            {
                _brakeUT = PredictBrake(vessel, now, mu, spin, accel);
                Log($"braking expected in {_brakeUT - now:N0} s");
            }
            double wait = _brakeUT - now;
            Attitude.PointZup(vessel, surface * -1);
            Warp(now, wait);
            Status = $"Coasting: braking in {Fmt.Time(Math.Max(0, wait))}";
        }

        // The first time along the orbit at which braking has to start.
        private static double PredictBrake(VesselComponent vessel, double now, double mu, double spin, double accel)
        {
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            double period = orbit.eccentricity < 1 ? orbit.period : 20000;
            double step = Math.Max(2, period / 400);

            bool Due(double at) => LandingMath.Clearance(orbit.GetRelativePositionAtUTZup(at), orbit.GetOrbitalVelocityAtUTZup(at),
                mu, spin, accel, (p, t) => Height(body, p, at - now + t, spin)) <= LandingMath.Gate;

            double low = now;
            while (low < now + period && !Due(low + step)) low += step;
            double high = low + step;
            while (high - low > 1)
            {
                double mid = (low + high) / 2;
                if (Due(mid)) high = mid;
                else low = mid;
            }
            return low;
        }

        private void Warp(double now, double wait)
        {
            if (_autoWarp())
            {
                if (_requestedUT != _brakeUT && wait > WarpMargin + 15)
                {
                    _requestedUT = _brakeUT;
                    _warpEndUT = _brakeUT - WarpMargin;
                    VesselControl.WarpTo(_warpEndUT);
                    return;
                }
            }
            else if (now < _warpEndUT)
            {
                VesselControl.StopWarp();
                _warpEndUT = double.NaN;
                return;
            }

            if (now < _warpEndUT) return; // the game's own warp-to slows itself down
            VesselControl.SlowWarp(wait, WarpMargin);
        }

        // First stops the sideways drift while barely descending, then comes straight down, slower near the ground.
        private void TouchDown(VesselComponent vessel, Vector3d r, Vector3d surface, double mu, double altitude)
        {
            double full = VesselControl.FullAcceleration(vessel);
            if (full <= 0) { End("No active engine: stage or check the fuel"); return; }

            Vector3d up = r.normalized;
            double g = mu / (r.magnitude * r.magnitude);
            double falling = -Vector3d.Dot(surface, up);
            Vector3d sideways = surface + up * falling;
            bool drifting = sideways.magnitude > DriftSpeed && altitude > DriftFloor;

            // No faster than half the spare thrust can stop in the height left.
            double wanted = Math.Min(Math.Min(20, altitude / 8), Math.Sqrt(Math.Max(0, full - g) * Math.Max(0, altitude)));
            wanted = drifting ? Math.Min(wanted, 1) : Math.Max(_touchSpeed, wanted);
            double vertical = Math.Max((drifting ? 0.6 : 0.2) * g, g + (falling - wanted));
            Vector3d push = sideways * -0.5;
            double limit = vertical * Math.Tan((drifting ? DriftTiltDeg : MaxTiltDeg) * Math.PI / 180);
            if (push.magnitude > limit) push = push.normalized * limit;
            Vector3d thrust = up * vertical + push;

            double off = Attitude.PointZup(vessel, thrust);
            VesselControl.SetThrottle(off >= 0 && off < AimDeg ? (float)Math.Min(1, thrust.magnitude / full) : 0);
            VesselControl.SlowWarp(0, 0);
            Status = drifting
                ? $"Stopping drift: {Fmt.Dist(altitude)}, {sideways.magnitude:N1} m/s sideways"
                : $"Touching down: {Fmt.Dist(altitude)}, {falling:N1} m/s";
            _lastTouch = $"falling {falling:N1} m/s, sideways {sideways.magnitude:N1} m/s";
            if (VesselControl.UT >= _nextLogUT)
            {
                _nextLogUT = VesselControl.UT + 3;
                Log($"descent: height {altitude:N0} m, {_lastTouch}");
            }
        }

        // Height above the terrain at a position `seconds` from now. The position is turned back with the body's
        // rotation, because the terrain can only be looked up as it lies now.
        private static double Height(CelestialBodyComponent body, Vector3d r, double seconds, double spin)
        {
            double angle = -spin * seconds, cos = Math.Cos(angle), sin = Math.Sin(angle);
            double x = r.x * cos - r.y * sin, y = r.x * sin + r.y * cos;
            // Zup to the game's Y-up frame (as K2-D2 does): swap Y and Z.
            var position = new Position(body.SimulationObject.transform.celestialFrame, new Vector3d(x, r.z, y));
            body.GetAltitudeFromTerrain(position, out double height, out double _);
            return height;
        }

        private void End(string status)
        {
            VesselControl.SetThrottle(0);
            var vessel = VesselControl.Vessel();
            if (vessel != null) VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
            Status = status;
            Finished = true;
        }

        public override void Stop()
        {
            Log("stopped by the user");
            _sub?.Stop();
            VesselControl.StopWarp();
            End("Aborted");
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST landing " + text);
    }
}
