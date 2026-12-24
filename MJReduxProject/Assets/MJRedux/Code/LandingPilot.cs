using System;
using System.Collections;
using KSP.Sim;
using KSP.Sim.impl;

namespace MJRedux
{
    // Lands on a body without atmosphere. With a target: plane change if the orbit does not pass over it, deorbit at
    // the moment that comes down closest, a correction burn, then braking, a sideways move and an upright descent.
    // Without one it comes down wherever the path goes. Braking is planned every frame by simulating it (LandingMath).
    internal class LandingPilot : Controller
    {
        private enum Mode { Start, Aim, Node, Correct, Coast, Brake, TouchDown }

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

        private const double PlaneMiss = 3000;    // m of miss before a plane change is worth it
        private const double MoveRange = 3000;    // m from the target the final sideways move covers
        private const double HoverHeight = 200;   // m above ground while moving over
        private const double MoveSpeed = 12;      // m/s at most while moving over
        private const double LookAhead = 400;     // m of ground checked in the direction of travel
        private const double LateCorrection = 300; // s before braking for the second correction
        private const double BrakeTiltDeg = 10;   // sideways steering while braking
        private const double MaxCorrection = 60;  // m/s
        private const int SearchOrbits = 3;       // how far ahead the deorbit moment is looked for
        private const int SearchSteps = 36;       // moments tried per orbit

        private readonly double _touchSpeed;
        private readonly bool _gear;
        private readonly Func<bool> _autoWarp;
        private readonly bool _aimed;             // there is a target
        private readonly double _latitude, _longitude;

        private Mode _mode = Mode.Start;
        private VesselComponent _vessel;
        private Controller _sub;                  // node creation or execution
        private Mode _afterNode;
        private IEnumerator _aim;
        private bool _planeChanged;
        private Vector3d _burn;                   // correction delta-v still to give
        private int _corrections;
        private bool _correctionDone;             // the current correction has been worked out
        private double _lastUT;
        private double _brakeUT = double.NaN;     // when braking is expected to start
        private double _requestedUT = double.NaN, _warpEndUT = double.NaN;
        private bool _gearDone;
        private double _nextLogUT;
        private string _lastTouch = "";
        private double _full, _fullUT;            // the last thrust reading that was not zero

        public LandingPilot(double touchSpeed, bool gear, Func<bool> autoWarp, bool aimed, double latitude, double longitude)
        {
            _touchSpeed = touchSpeed;
            _gear = gear;
            _autoWarp = autoWarp;
            _aimed = aimed;
            _latitude = latitude;
            _longitude = longitude;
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
            double spin = Spin(body);
            Vector3d surface = LandingMath.SurfaceVelocity(r, v, spin);
            double altitude = vessel.AltitudeFromTerrain;

            if (_mode >= Mode.Coast)
            {
                if (vessel.LandedOrSplashed)
                {
                    string miss = _aimed ? $", {Fmt.Dist(LandingMath.GroundDistance(r, Target(body, spin)))} from the target" : "";
                    Log($"landed at {surface.magnitude:N1} m/s (just before: {_lastTouch}){miss}");
                    End("Landed" + miss);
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
                    Start(vessel, r, orbit, spin, altitude);
                    return;

                case Mode.Aim:
                    VesselControl.SetThrottle(0);
                    if (_aim == null) _aim = Aim(vessel);
                    if (!_aim.MoveNext()) _aim = null;
                    return;

                case Mode.Node:
                    Node(vessel);
                    return;

                case Mode.Correct:
                    Correct(vessel, r, v, now, mu, spin);
                    return;

                case Mode.Coast:
                    Coast(vessel, r, v, surface, now, mu, spin);
                    return;

                case Mode.Brake:
                    Brake(vessel, r, v, surface, now, mu, spin, altitude);
                    return;

                case Mode.TouchDown:
                    TouchDown(vessel, r, surface, mu, spin, altitude);
                    return;
            }
        }

        private void Start(VesselComponent vessel, Vector3d r, IKeplerPatch orbit, double spin, double altitude)
        {
            var body = vessel.mainBody;
            // The terrain lookup is checked against the game's own radar height once.
            Log($"start: height {altitude:N0} m, own lookup {Height(body, r, 0, spin):N0} m, thrust {VesselControl.FullAcceleration(vessel):N1} m/s²");

            if (_aimed)
            {
                // The same conversion used for the target must put the ship where it is, or the target would be elsewhere.
                double off = LandingMath.GroundDistance(SurfacePoint(body, vessel.Latitude, vessel.Longitude), r);
                Log($"target {_latitude:N4}, {_longitude:N4}; own position check off by {off:N0} m");
                if (off > 2000) { End($"Cannot place the target correctly ({Fmt.Dist(off)} off): clear it to land anywhere"); return; }
            }

            if (orbit.Periapsis <= body.radius) { _mode = _aimed ? Mode.Correct : Mode.Coast; return; }
            if (_aimed) { _mode = Mode.Aim; return; }

            double km = -Depth(body) / 1000;
            string error = OrbitMath.Plan(Op.SetPe, orbit, VesselControl.UT, km, null, out var plan);
            if (error != null) { End(error); return; }
            Fly(vessel, plan, Mode.Coast);
        }

        // Looks for the deorbit moment that lands closest, a few tries per frame. Turns the orbit first if none is close.
        private IEnumerator Aim(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            if (orbit.eccentricity >= 1) { End("This orbit is not closed"); yield break; }

            double start = VesselControl.UT, mu = body.gravParameter, spin = Spin(body), period = orbit.period;
            double accel = VesselControl.FullAcceleration(vessel) * PlanThrust;
            Vector3d target = Target(body, spin);
            double periapsis = target.magnitude - Depth(body);
            Func<Vector3d, double, double> height = (p, t) => Height(body, p, t - (VesselControl.UT - start), spin);

            Vector3d DeorbitBurn(double offset)
            {
                Vector3d at = orbit.GetRelativePositionAtUTZup(start + offset), velocity = orbit.GetOrbitalVelocityAtUTZup(start + offset);
                double speed = Math.Sqrt(mu * (2 / at.magnitude - 2 / (at.magnitude + periapsis)));
                return velocity.normalized * speed - velocity;
            }

            double Miss(double offset) =>
                LandingMath.Touch(orbit.GetRelativePositionAtUTZup(start + offset),
                    orbit.GetOrbitalVelocityAtUTZup(start + offset) + DeorbitBurn(offset),
                    offset, mu, spin, accel, height, out var point)
                    ? LandingMath.GroundDistance(point, target) : double.PositiveInfinity;

            double step = period / SearchSteps, best = 0, bestMiss = double.PositiveInfinity, bestScore = double.PositiveInfinity;
            for (int i = 0; i < SearchOrbits * SearchSteps; i++)
            {
                double offset = 120 + i * step, miss = Miss(offset);
                // Waiting another orbit has to be worth about 3 km.
                double score = miss + PlaneMiss * offset / period;
                if (score < bestScore) { bestScore = score; best = offset; bestMiss = miss; }
                Status = $"Aiming: {i * 100 / (SearchOrbits * SearchSteps)}%";
                if (i % 2 == 1) yield return null;
            }
            for (double half = step / 2; half > 0.5; half /= 2)
            {
                foreach (double offset in new[] { best - half, best + half })
                {
                    double miss = offset > 60 ? Miss(offset) : double.PositiveInfinity;
                    if (miss < bestMiss) { bestMiss = miss; best = offset; }
                }
                yield return null;
            }
            Log($"deorbit search: miss {bestMiss:N0} m, burn in {best - (VesselControl.UT - start):N0} s");

            if (bestMiss > PlaneMiss && !_planeChanged)
            {
                double turnAt = 0, cheapest = double.PositiveInfinity;
                Vector3d turn = target;
                for (int i = 0; i < 72; i++)
                {
                    double offset = 120 + i * period / 72;
                    Vector3d dv = LandingMath.PlaneBurn(orbit.GetRelativePositionAtUTZup(start + offset),
                        orbit.GetOrbitalVelocityAtUTZup(start + offset), offset, mu, spin, target);
                    if (dv.magnitude < cheapest) { cheapest = dv.magnitude; turnAt = offset; turn = dv; }
                }
                Log($"plane change of {cheapest:N1} m/s in {turnAt:N0} s");
                _planeChanged = true;
                var node = OrbitMath.Make(start + turnAt, orbit.GetRelativePositionAtUTZup(start + turnAt),
                    orbit.GetOrbitalVelocityAtUTZup(start + turnAt), turn, $"Plane change to the target: {cheapest:N1} m/s");
                node.Body = orbit.referenceBody;
                Fly(vessel, node, Mode.Aim);
                yield break;
            }

            if (double.IsInfinity(bestMiss)) { End("No deorbit burn comes down"); yield break; }
            var burn = OrbitMath.Make(start + best, orbit.GetRelativePositionAtUTZup(start + best),
                orbit.GetOrbitalVelocityAtUTZup(start + best), DeorbitBurn(best), "Deorbit onto the target");
            burn.Body = orbit.referenceBody;
            Fly(vessel, burn, Mode.Correct);
        }

        private void Fly(VesselComponent vessel, PlannedBurn plan, Mode after)
        {
            _sub = new PlanController(vessel, plan);
            _afterNode = after;
            _mode = Mode.Node;
        }

        // Creates the planned node, then flies it.
        private void Node(VesselComponent vessel)
        {
            _sub.Update();
            Status = _sub.Status;
            if (!_sub.Finished) return;

            if (_sub is PlanController)
            {
                if (NodeTools.Nodes(vessel).Count == 0) { End(Status); return; }
                _sub = new NodeExecutor(1, _autoWarp, false);
                return;
            }
            if (NodeTools.Nodes(vessel).Count > 0) { End(Status); return; } // the executor gave up
            _sub = null;
            _mode = _afterNode;
        }

        // A small burn without a node that moves the landing point onto the target, worked out again once if needed.
        private void Correct(VesselComponent vessel, Vector3d r, Vector3d v, double now, double mu, double spin)
        {
            var body = vessel.mainBody;
            double full = Thrust(vessel);
            if (full <= 0) { End("No active engine: stage or check the fuel"); return; }

            if (_burn.magnitude < 0.1)
            {
                VesselControl.SetThrottle(0);
                if (_correctionDone) { _mode = Mode.Coast; return; }
                _correctionDone = true;
                _corrections++;
                double miss = LandingMath.Correction(r, v, mu, spin, full * PlanThrust,
                    (p, t) => Height(body, p, t, spin), Target(body, spin), out var dv);
                Log($"correction {_corrections}: {dv.magnitude:N1} m/s leaves a miss of {miss:N0} m");
                if (dv.magnitude < 0.2 || dv.magnitude > MaxCorrection) { _mode = Mode.Coast; return; }
                _burn = dv;
                _lastUT = now;
                return;
            }

            VesselControl.SlowWarp(0, 0);
            double off = Attitude.PointZup(vessel, _burn);
            double throttle = off >= 0 && off < 5 ? Math.Max(0.02, Math.Min(1, _burn.magnitude / full)) : 0;
            VesselControl.SetThrottle((float)throttle);
            double given = full * throttle * (now - _lastUT);
            _lastUT = now;
            _burn = given >= _burn.magnitude ? _burn * 0 : _burn - _burn.normalized * given;
            Status = $"Correcting course: {_burn.magnitude:N1} m/s";
        }

        private void Coast(VesselComponent vessel, Vector3d r, Vector3d v, Vector3d surface, double now, double mu, double spin)
        {
            var body = vessel.mainBody;
            double accel = Thrust(vessel) * PlanThrust;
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
            // Correct once more near the end: by then the earlier errors have grown large enough to measure.
            if (_aimed && _corrections == 1 && wait < LateCorrection && wait > 60)
            {
                VesselControl.StopWarp();
                _correctionDone = false;
                _brakeUT = _warpEndUT = double.NaN;
                _mode = Mode.Correct;
                return;
            }
            Attitude.PointZup(vessel, surface * -1);
            Warp(now, wait);
            Status = $"Coasting: braking in {Fmt.Time(Math.Max(0, wait))}";
        }

        private void Brake(VesselComponent vessel, Vector3d r, Vector3d v, Vector3d surface, double now, double mu,
            double spin, double altitude)
        {
            var body = vessel.mainBody;
            double full = Thrust(vessel);
            if (full <= 0) { End("No active engine: stage or check the fuel"); return; }
            VesselControl.SlowWarp(0, 0);
            if (surface.magnitude < HandOverSpeed)
            {
                Log($"touching down from {altitude:N0} m, {surface.magnitude:N1} m/s");
                _mode = Mode.TouchDown;
                return;
            }

            Func<Vector3d, double, double> height = (p, t) => Height(body, p, t, spin);
            double share = LandingMath.Throttle(r, v, mu, spin, full, height);
            Vector3d thrust = surface.normalized * (-share * full);

            if (_aimed)
            {
                // Lean a little to take out the part of the miss that is off to the side.
                LandingMath.Brake(r, v, mu, spin, share * full, height, out var end, out double seconds);
                Vector3d side = Vector3d.Cross(r.normalized, surface.normalized).normalized;
                double error = Vector3d.Dot(LandingMath.Turn(Target(body, spin), spin * seconds) - end, side);
                double left = Math.Max(5, seconds);
                double most = share * full * Math.Tan(BrakeTiltDeg * Math.PI / 180);
                thrust += side * Math.Max(-most, Math.Min(most, 2 * error / (left * left)));
            }

            double off = Attitude.PointZup(vessel, thrust);
            VesselControl.SetThrottle(off >= 0 && off < AimDeg ? (float)Math.Min(1, thrust.magnitude / full) : 0);
            Status = $"Braking: {Fmt.Dist(altitude)} up, {surface.magnitude:N0} m/s, throttle {share * 100:N0}%";
            if (now >= _nextLogUT)
            {
                _nextLogUT = now + 5;
                string distance = _aimed ? $", target {LandingMath.GroundDistance(r, Target(body, spin)):N0} m away" : "";
                Log($"braking: height {altitude:N0} m, speed {surface.magnitude:N0} m/s, throttle {share:N2}, nose {off:N0}° off{distance}");
            }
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
            // With a second correction still to come, warping stops early enough for it.
            double margin = _aimed && _corrections == 1 ? LateCorrection - 20 : WarpMargin;
            if (_autoWarp())
            {
                if (_requestedUT != _brakeUT && wait > margin + 15)
                {
                    _requestedUT = _brakeUT;
                    _warpEndUT = _brakeUT - margin;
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
            VesselControl.SlowWarp(wait, margin);
        }

        // First stops the sideways drift (flying over to the target, if it is close enough) while barely descending,
        // then comes straight down, slower near the ground.
        private void TouchDown(VesselComponent vessel, Vector3d r, Vector3d surface, double mu, double spin, double altitude)
        {
            double full = Thrust(vessel);
            if (full <= 0) { End("No active engine: stage or check the fuel"); return; }

            Vector3d up = r.normalized;
            double g = mu / (r.magnitude * r.magnitude);
            double falling = -Vector3d.Dot(surface, up);
            Vector3d sideways = surface + up * falling;

            // The sideways speed wanted: toward the target, slower as it gets near.
            Vector3d wantedSideways = up * 0;
            double distance = 0;
            if (_aimed)
            {
                Vector3d to = Target(vessel.mainBody, spin) - r;
                to -= up * Vector3d.Dot(to, up);
                distance = to.magnitude;
                if (distance > MoveRange) distance = 0; // too far: land here
                else if (distance > 1) wantedSideways = to.normalized * Math.Min(MoveSpeed, distance * 0.15);
            }

            // The radar only sees straight down: look along the way for ground that rises.
            double clear = altitude;
            if (distance > 10)
            {
                Vector3d ahead = wantedSideways.normalized;
                for (double d = 50; d <= Math.Min(LookAhead, distance); d += 50)
                    clear = Math.Min(clear, Height(vessel.mainBody, r + ahead * d, 0, spin));
                if (clear < HoverHeight / 2) wantedSideways = up * 0; // stop and climb first
            }

            Vector3d slip = sideways - wantedSideways;
            bool moving = distance > 10 && altitude > DriftFloor;
            bool drifting = moving || (slip.magnitude > DriftSpeed && altitude > DriftFloor);

            // No faster than half the spare thrust can stop in the height left.
            double wanted = Math.Min(Math.Min(20, altitude / 8), Math.Sqrt(Math.Max(0, full - g) * Math.Max(0, altitude)));
            if (moving) wanted = Math.Max(-15, Math.Min(10, (clear - HoverHeight) / 8));
            else wanted = drifting ? Math.Min(wanted, 1) : Math.Max(_touchSpeed, wanted);
            double vertical = Math.Max((drifting ? 0.6 : 0.2) * g, g + (falling - wanted));
            Vector3d push = slip * -0.5;
            double limit = vertical * Math.Tan((drifting ? DriftTiltDeg : MaxTiltDeg) * Math.PI / 180);
            if (push.magnitude > limit) push = push.normalized * limit;
            Vector3d thrust = up * vertical + push;

            double off = Attitude.PointZup(vessel, thrust);
            double throttle = off >= 0 && off < AimDeg ? Math.Min(1, thrust.magnitude / full) : 0;
            VesselControl.SetThrottle((float)throttle);
            VesselControl.SlowWarp(0, 0);
            Status = moving ? $"Moving over: {Fmt.Dist(distance)} to go, {Fmt.Dist(altitude)} up"
                : drifting ? $"Stopping drift: {Fmt.Dist(altitude)}, {sideways.magnitude:N1} m/s sideways"
                : $"Touching down: {Fmt.Dist(altitude)}, {falling:N1} m/s";
            _lastTouch = $"falling {falling:N1} m/s, sideways {sideways.magnitude:N1} m/s";
            if (VesselControl.UT >= _nextLogUT)
            {
                _nextLogUT = VesselControl.UT + 3;
                Log($"descent: height {altitude:N0} m (ahead {clear:N0} m), {_lastTouch}, target {distance:N0} m away, throttle {throttle:N2}, nose {off:N0}° off");
            }
        }

        // The game's engine list can read empty for a moment. Giving up then would leave the ship falling with the
        // engine off, so zero only counts after it has lasted a few seconds.
        private double Thrust(VesselComponent vessel)
        {
            double full = VesselControl.FullAcceleration(vessel);
            if (full > 0) { _full = full; _fullUT = VesselControl.UT; return full; }
            if (VesselControl.UT - _fullUT > 3) return 0;
            Log($"thrust read as zero at {vessel.AltitudeFromTerrain:N0} m, using the last value");
            return _full;
        }

        private static double Spin(CelestialBodyComponent body) =>
            body.rotationPeriod > 0 ? 2 * Math.PI / body.rotationPeriod : 0;

        // How far below the ground the deorbit burn puts the periapsis.
        private static double Depth(CelestialBodyComponent body) => Math.Max(2000, 0.02 * body.radius);

        // A latitude and longitude at sea level as a position in the orbit's Zup frame, as the body lies now.
        private static Vector3d SurfacePoint(CelestialBodyComponent body, double latitude, double longitude)
        {
            var position = new Position(body.transform.bodyFrame, body.GetRelSurfacePosition(latitude, longitude, 0));
            Vector3d local = body.SimulationObject.transform.celestialFrame.ToLocalPosition(position);
            return new Vector3d(local.x, local.z, local.y);
        }

        // The target on the ground, as the body lies now.
        private Vector3d Target(CelestialBodyComponent body, double spin)
        {
            Vector3d sea = SurfacePoint(body, _latitude, _longitude);
            return sea.normalized * (sea.magnitude - Height(body, sea, 0, spin));
        }

        // Height above the terrain at a position `seconds` from now. The position is turned back with the body's
        // rotation, because the terrain can only be looked up as it lies now.
        private static double Height(CelestialBodyComponent body, Vector3d r, double seconds, double spin)
        {
            Vector3d p = LandingMath.Turn(r, -spin * seconds);
            // Zup to the game's Y-up frame (as K2-D2 does): swap Y and Z.
            var position = new Position(body.SimulationObject.transform.celestialFrame, new Vector3d(p.x, p.z, p.y));
            body.GetAltitudeFromTerrain(position, out double height, out double _);
            return height;
        }

        private void End(string status)
        {
            Log($"ended at {_vessel?.AltitudeFromTerrain:N0} m: {status}"); // a silent end left a crash unexplained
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
