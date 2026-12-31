using System;
using System.Collections;
using System.Collections.Generic;
using KSP.Modules;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UnityEngine;

namespace Hamilton
{
    // Lands on a body with atmosphere under parachutes. Drag is not modelled: the game's own impact prediction is
    // read and the burns are adjusted until it sits on the target. The mod arms parachutes but never stages.
    internal class AtmoLandingPilot : Controller
    {
        public override bool MayDeploy => false; // open panels would not survive the air or the touchdown

        private enum Mode { Start, Aim, Node, Trim, Coast, Entry }

        private const double AimDepth = 0.3;      // periapsis of the deorbit, as a share of the atmosphere's depth
        private const double FallingDepth = 0.6;  // a periapsis under this share is already coming down
        private const double PlaneMiss = 5000;    // m to the side before a plane change is worth it
        private const double AlongGood = 1000;    // m of miss along the path that counts as on target
        private const double MaxTrim = 40;        // m/s
        private const double PredictionWait = 20; // real seconds to wait for the game's prediction
        private const double ArmBelow = 2500;     // m above ground where chutes are armed even if not yet "safe"
        private const double SlowBelow = 3000;    // m above ground where physics warp ends
        private const double SafeFall = 8;        // m/s under parachutes that needs no engine
        private const double LeanRange = 1000;    // m from the target the chutes are steered over
        private const double LeanFloor = 150;     // m above ground under which steering only stops the drift
        private const double GearAt = 500;
        private const double AimDeg = 30;

        private readonly double _touchSpeed;
        private readonly bool _gear;
        private readonly Func<bool> _autoWarp;
        private readonly bool _aimed;
        private readonly double _latitude, _longitude;
        private readonly Descent _descent;

        private Mode _mode = Mode.Start;
        private VesselComponent _vessel;
        private Controller _sub;                  // node creation or execution
        private Mode _afterNode;
        private IEnumerator _routine;
        private ManeuverNodeData _node;           // the node being aimed
        private bool _planeChanged, _gearDone, _warping, _braking;
        private double _entryUT = double.NaN, _warpEndUT = double.NaN;
        private double _nextLogUT;
        private Impact? _predicted;               // the first impact predicted for the path being flown
        private ImpactAnswer _answer;
        private Impact _impact;

        public AtmoLandingPilot(double touchSpeed, bool gear, Func<bool> autoWarp, bool aimed, double latitude, double longitude)
        {
            _touchSpeed = touchSpeed;
            _gear = gear;
            _autoWarp = autoWarp;
            _aimed = aimed;
            _latitude = latitude;
            _longitude = longitude;
            _descent = new Descent(touchSpeed, Log);
        }

        // Returns why a landing cannot start, or null.
        public static string Check(VesselComponent vessel, bool aimed)
        {
            var body = vessel.mainBody;
            if (vessel.LandedOrSplashed) return "Already on the ground";
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            if (Chutes(vessel).Count == 0) return "No usable parachute: an atmosphere landing needs one";
            bool orbiting = vessel.Orbit.Periapsis > body.radius + FallingDepth * body.atmosphereDepth;
            if (orbiting && VesselControl.FullAcceleration(vessel) <= 0) return "No active engine to deorbit with: stage or activate it first";
            return aimed ? ImpactReader.SettingsProblem() : null;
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
            double spin = Ground.Spin(body);
            Vector3d surface = LandingMath.SurfaceVelocity(r, v, spin);
            double altitude = vessel.AltitudeFromTerrain;

            if (_mode >= Mode.Coast)
            {
                if (vessel.LandedOrSplashed) { Landed(body, r, surface); return; }
                if (_gear && !_gearDone && altitude < GearAt && vessel.AltitudeFromSeaLevel < body.atmosphereDepth)
                {
                    vessel.SetActionGroup(KSPActionGroup.Gear, true);
                    _gearDone = true;
                }
            }

            switch (_mode)
            {
                case Mode.Start:
                    Start(vessel);
                    return;

                case Mode.Aim:
                case Mode.Trim:
                    VesselControl.SetThrottle(0);
                    if (_routine == null) _routine = _mode == Mode.Aim ? Aim(vessel) : Trim(vessel);
                    if (!_routine.MoveNext()) _routine = null;
                    return;

                case Mode.Node:
                    Node(vessel);
                    return;

                case Mode.Coast:
                    Coast(vessel, surface, now);
                    return;

                case Mode.Entry:
                    Entry(vessel, r, surface, body.gravParameter, spin, altitude);
                    return;
            }
        }

        private void Start(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            if (_aimed)
            {
                double off = LandingMath.GroundDistance(Ground.SeaPoint(body, vessel.Latitude, vessel.Longitude),
                    orbit.GetRelativePositionAtUTZup(VesselControl.UT));
                Log($"target {_latitude:N4}, {_longitude:N4}; own position check off by {off:N0} m");
                if (off > 2000) { End($"Cannot place the target correctly ({Fmt.Dist(off)} off): clear it to land anywhere"); return; }
            }

            if (orbit.Periapsis < body.radius + FallingDepth * body.atmosphereDepth) { _mode = _aimed ? Mode.Trim : Mode.Coast; return; }
            if (_aimed) { _mode = Mode.Aim; return; }

            string error = OrbitMath.Plan(Op.SetPe, orbit, VesselControl.UT, AimDepth * body.atmosphereDepth / 1000, null, out var plan);
            if (error != null) { End(error); return; }
            Fly(vessel, plan, Mode.Coast);
        }

        // Makes the deorbit node and moves its time until the predicted impact is on the target.
        private IEnumerator Aim(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            if (orbit.eccentricity >= 1) { End("This orbit is not closed"); yield break; }

            double mu = body.gravParameter, spin = Ground.Spin(body), period = orbit.period;
            double periapsis = body.radius + AimDepth * body.atmosphereDepth;

            // Node coordinates: z is prograde.
            Vector3d Burn(double ut)
            {
                double radius = orbit.GetRelativePositionAtUTZup(ut).magnitude;
                double speed = Math.Sqrt(mu * (2 / radius - 2 / (radius + periapsis)));
                return new Vector3d(0, 0, speed - orbit.GetOrbitalVelocityAtUTZup(ut).magnitude);
            }

            double at = VesselControl.UT + 120;
            string failure = null;
            _node = null;
            NodeTools.Create(vessel, at, Burn(at), n => _node = n, e => failure = e);
            while (_node == null && failure == null) yield return null;
            if (failure != null) { End(failure); yield break; }

            double along = 0, side = 0, lastAlong = double.NaN, lastMove = 0;
            bool found = false;
            for (int tries = 0; tries < 25; tries++)
            {
                double changed = VesselControl.UT;
                Status = $"Aiming the deorbit, try {tries + 1}";
                var wait = Predict(vessel, changed);
                while (wait.MoveNext()) yield return null;
                ImpactAnswer answer = _answer;
                Impact impact = _impact;

                if (answer == ImpactAnswer.NoImpact && periapsis > body.radius)
                {
                    periapsis -= 0.15 * body.atmosphereDepth;
                    Log($"no impact predicted: periapsis lowered to {(periapsis - body.radius) / 1000:N1} km");
                    NodeTools.Move(vessel, _node, at, Burn(at));
                    continue;
                }
                if (answer != ImpactAnswer.Impact) { Drop(vessel); End($"No landing prediction from the game ({answer})"); yield break; }

                Miss(body, impact, out double angle, out side);
                // The first move only ever delays the burn: the target is somewhere ahead.
                if (!found && angle < 0) angle += 2 * Math.PI;
                found = true;
                along = angle * body.radius;
                Log($"deorbit try {tries + 1}: burn in {at - VesselControl.UT:N0} s, miss {along:N0} m along, {side:N0} m aside");
                if (Math.Abs(along) < AlongGood) break;

                // How fast the impact moves along the ground when the burn is delayed.
                Vector3d h = Vector3d.Cross(orbit.GetRelativePositionAtUTZup(at), orbit.GetOrbitalVelocityAtUTZup(at)).normalized;
                double rate = 2 * Math.PI / period - spin * h.z;
                double perRadian = 1 / rate;
                if (!double.IsNaN(lastAlong) && Math.Abs(lastAlong - along) > 1)
                {
                    double measured = lastMove / ((lastAlong - along) / body.radius);
                    if (measured > perRadian / 2 && measured < perRadian * 2) perRadian = measured;
                }
                double next = at + angle * perRadian;
                if (next < VesselControl.UT + 60) next += 2 * Math.PI / rate;
                lastMove = next - at;
                lastAlong = along;
                at = next;
                NodeTools.Move(vessel, _node, at, Burn(at));
            }

            if (Math.Abs(side) > PlaneMiss && !_planeChanged)
            {
                Drop(vessel);
                _planeChanged = true;
                Vector3d target = Ground.Point(body, _latitude, _longitude);
                Fly(vessel, LandingPilot.PlanePlan(orbit, VesselControl.UT, period, mu, spin, target), Mode.Aim);
                yield break;
            }

            _node = null;
            _sub = new NodeExecutor(1, _autoWarp, false);
            _afterNode = Mode.Trim;
            _mode = Mode.Node;
        }

        // One small node above the atmosphere (prograde and normal) for what the deorbit burn left over.
        private IEnumerator Trim(VesselComponent vessel)
        {
            var body = vessel.mainBody;
            double at = VesselControl.UT + 60;
            if (!_aimed || VesselControl.FullAcceleration(vessel) <= 0 || EntryUT(vessel) < at + 90) { _mode = Mode.Coast; yield break; }

            string failure = null;
            _node = null;
            var burn = new Vector3d(0, 0, -0.1); // a node without any burn has no duration
            NodeTools.Create(vessel, at, burn, n => _node = n, e => failure = e);
            while (_node == null && failure == null) yield return null;
            if (failure != null) { Log("correction node failed: " + failure); _mode = Mode.Coast; yield break; }

            // Newton's method on (along, aside) by (prograde, normal), measured on the prediction itself.
            var probes = new[] { new Vector3d(0, 0, 0), new Vector3d(0, 0, 1), new Vector3d(0, 1, 0) };
            var along = new double[3];
            var side = new double[3];
            Vector3d best = burn;
            double bestMiss = double.PositiveInfinity, firstMiss = double.PositiveInfinity;
            for (int step = 0; step < 4; step++)
            {
                for (int k = 0; k < 3; k++)
                {
                    double changed = VesselControl.UT;
                    NodeTools.Move(vessel, _node, at, burn + probes[k]);
                    Status = $"Aiming the correction, step {step + 1}";
                    var wait = Predict(vessel, changed);
                    while (wait.MoveNext()) yield return null;
                    if (_answer != ImpactAnswer.Impact) { Log($"correction dropped: prediction {_answer}"); Drop(vessel); _mode = Mode.Coast; yield break; }
                    Miss(body, _impact, out double angle, out side[k]);
                    along[k] = angle * body.radius;

                    if (k > 0) continue;
                    double miss = Math.Sqrt(along[0] * along[0] + side[0] * side[0]);
                    Log($"correction step {step + 1}: miss {miss:N0} m with {burn.magnitude:N1} m/s");
                    if (step == 0) firstMiss = miss;
                    if (miss < bestMiss) { bestMiss = miss; best = burn; }
                    if (miss < AlongGood) break;
                }
                if (bestMiss < AlongGood) break;

                double a = along[1] - along[0], b = along[2] - along[0], c = side[1] - side[0], d = side[2] - side[0];
                double det = a * d - b * c;
                if (Math.Abs(det) < 1) break;
                var change = new Vector3d(0, (c * along[0] - a * side[0]) / det, (b * side[0] - d * along[0]) / det);
                burn += change;
                if (burn.magnitude > MaxTrim) burn = burn.normalized * MaxTrim;
            }

            if (best.magnitude < 0.3 || bestMiss > firstMiss - 100) { Drop(vessel); _mode = Mode.Coast; yield break; }
            NodeTools.Move(vessel, _node, at, best);
            for (int i = 0; i < 5; i++) yield return null;
            _node = null;
            _sub = new NodeExecutor(1, _autoWarp, false);
            _afterNode = Mode.Coast;
            _mode = Mode.Node;
        }

        // Waits for the game to predict the path after the changed node, leaving the answer in _answer and _impact.
        private IEnumerator Predict(VesselComponent vessel, double changed)
        {
            _answer = ImpactAnswer.Waiting;
            float from = Time.realtimeSinceStartup;
            while (Time.realtimeSinceStartup - from < PredictionWait)
            {
                yield return null;
                float waited = Time.realtimeSinceStartup - from;
                if (waited < 1) continue; // the old result is still there at first
                _answer = ImpactReader.Read(vessel, true, out _impact);
                // Without a newer solve after a few seconds, the node did not change enough to need one.
                if (_answer == ImpactAnswer.Impact && _impact.SnapshotUT < changed && waited < 4) _answer = ImpactAnswer.Waiting;
                if (_answer != ImpactAnswer.Waiting) yield break;
            }
        }

        // How far the predicted impact is from the target: the angle still to go along the orbit, and metres to the side.
        private void Miss(CelestialBodyComponent body, Impact impact, out double angle, out double side)
        {
            double now = VesselControl.UT;
            var orbit = _vessel.Orbit;
            // Both points are on the ground as it lies now; by the time of the impact the body has turned.
            double turn = Ground.Spin(body) * (impact.UT - now);
            Vector3d hit = LandingMath.Turn(Ground.SeaPoint(body, impact.Latitude, impact.Longitude), turn).normalized;
            Vector3d target = LandingMath.Turn(Ground.SeaPoint(body, _latitude, _longitude), turn).normalized;
            Vector3d h = Vector3d.Cross(orbit.GetRelativePositionAtUTZup(now), orbit.GetOrbitalVelocityAtUTZup(now)).normalized;
            angle = Math.Atan2(Vector3d.Dot(Vector3d.Cross(hit, target), h), Vector3d.Dot(hit, target));
            side = (Math.Asin(Vector3d.Dot(target, h)) - Math.Asin(Vector3d.Dot(hit, h))) * body.radius;
        }

        private void Fly(VesselComponent vessel, PlannedBurn plan, Mode after)
        {
            _sub = new PlanController(vessel, plan);
            _afterNode = after;
            _mode = Mode.Node;
        }

        // Creates the planned node if that is still to do, then flies it.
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

        // When the path being flown first dips into the atmosphere, or now if it is in it.
        private static double EntryUT(VesselComponent vessel)
        {
            var orbit = vessel.Orbit;
            double edge = vessel.mainBody.radius + vessel.mainBody.atmosphereDepth;
            double now = VesselControl.UT;
            double end = now + (orbit.eccentricity < 1 ? orbit.period : 20000);
            double step = Math.Max(2, (end - now) / 400);
            bool Inside(double at) => orbit.GetRelativePositionAtUTZup(at).magnitude < edge;

            double low = now;
            if (Inside(low)) return now;
            while (low < end && !Inside(low + step)) low += step;
            double high = low + step;
            while (high - low > 1)
            {
                double mid = (low + high) / 2;
                if (Inside(mid)) high = mid;
                else low = mid;
            }
            return low;
        }

        private void Coast(VesselComponent vessel, Vector3d surface, double now)
        {
            VesselControl.SetThrottle(0);
            if (vessel.AltitudeFromSeaLevel < vessel.mainBody.atmosphereDepth)
            {
                VesselControl.StopWarp();
                Log($"entry at {surface.magnitude:N0} m/s");
                _mode = Mode.Entry;
                return;
            }

            Attitude.PointZup(vessel, surface * -1);
            if (double.IsNaN(_entryUT)) _entryUT = EntryUT(vessel);
            double wait = _entryUT - now;
            if (_autoWarp() && double.IsNaN(_warpEndUT) && wait > 75)
            {
                _warpEndUT = _entryUT - 45;
                VesselControl.WarpTo(_warpEndUT);
            }
            else if (!_autoWarp() && now < _warpEndUT) { VesselControl.StopWarp(); _warpEndUT = double.NaN; }
            Status = $"Coasting: atmosphere in {Fmt.Time(Math.Max(0, wait))}. Separate now what should not land";
        }

        // Down through the atmosphere: nose against the airflow, parachutes armed, engine only if still needed.
        private void Entry(VesselComponent vessel, Vector3d r, Vector3d surface, double mu, double spin, double altitude)
        {
            var body = vessel.mainBody;
            Vector3d up = r.normalized;
            double g = mu / (r.magnitude * r.magnitude);
            double falling = -Vector3d.Dot(surface, up);
            double full = _descent.Thrust(vessel);

            bool open = false;
            foreach (var chute in Chutes(vessel))
            {
                var state = chute.deployState.GetValue();
                if (state == Data_Parachute.DeploymentStates.SEMIDEPLOYED || state == Data_Parachute.DeploymentStates.DEPLOYED) open = true;
                // Arming is enough: the game opens the chute when it is safe to.
                else if (state == Data_Parachute.DeploymentStates.STOWED && falling > 0
                    && (altitude < ArmBelow || chute.deploymentSafetyState.GetValue() == Data_Parachute.DeploymentSafeStates.SAFE))
                {
                    chute.armedToggle.SetValue(true);
                    Log($"parachute armed at {altitude:N0} m, {surface.magnitude:N0} m/s");
                }
            }

            Watch(vessel, altitude);
            Warp(altitude > SlowBelow && !_braking);

            Vector3d? target = _aimed ? Ground.Point(body, _latitude, _longitude) : (Vector3d?)null;

            // Only near the ground: higher up the air still does the braking, and a weak engine would spend its fuel.
            if (!_braking && full > g * 1.1 && falling > SafeFall && altitude < Math.Min(SlowBelow, falling * falling / (full - g) + 50))
            {
                Log($"engine braking from {altitude:N0} m, falling {falling:N0} m/s, chutes {(open ? "open" : "closed")}");
                _braking = true;
            }
            if (_braking && full > 0)
            {
                // Under chutes the craft stays where it is; without them the descent may fly over to the target.
                Status = _descent.Update(vessel, r, surface, mu, spin, altitude, full, open ? null : target, open);
                return;
            }

            Vector3d sideways = surface + up * falling;
            _descent.Last = $"falling {falling:N1} m/s, sideways {sideways.magnitude:N1} m/s";
            if (open && full > 0 && target.HasValue && Lean(vessel, r, sideways, target.Value, g, full, altitude)) return;

            VesselControl.SetThrottle(0);
            if (open) VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
            else Attitude.PointZup(vessel, surface * -1);
            Status = open ? $"Under parachute: {Fmt.Dist(altitude)} up, falling {falling:N1} m/s"
                : $"Entry: {Fmt.Dist(altitude)} up, {surface.magnitude:N0} m/s";
        }

        // Pushes the hanging craft toward the target, and stops that drift again before the ground.
        private bool Lean(VesselComponent vessel, Vector3d r, Vector3d sideways, Vector3d target, double g, double full, double altitude)
        {
            Vector3d up = r.normalized;
            Vector3d to = target - r;
            to -= up * Vector3d.Dot(to, up);
            double distance = to.magnitude;
            bool steering = distance < LeanRange && distance > 30 && altitude > LeanFloor;
            Vector3d wanted = steering ? to.normalized * Math.Min(12, distance * 0.15) : up * 0;
            Vector3d error = wanted - sideways;
            if (altitude < 10 || error.magnitude < (steering ? 1 : 3)) return false;

            Vector3d push = error * 0.5;
            if (push.magnitude > 0.4 * g) push = push.normalized * (0.4 * g);
            Vector3d thrust = push + up * (push.magnitude * 0.6);
            double off = Attitude.PointZup(vessel, thrust);
            VesselControl.SetThrottle(off >= 0 && off < AimDeg ? (float)Math.Min(1, thrust.magnitude / full) : 0);
            Status = $"Steering: {Fmt.Dist(distance)} to go, {Fmt.Dist(altitude)} up";
            return true;
        }

        // Keeps the last prediction of the flown path, to compare with where the craft really comes down.
        private void Watch(VesselComponent vessel, double altitude)
        {
            if (VesselControl.UT < _nextLogUT) return;
            _nextLogUT = VesselControl.UT + 10;
            var answer = ImpactReader.Read(vessel, false, out var impact);
            if (answer != ImpactAnswer.Impact) { Log($"entry: height {altitude:N0} m, prediction {answer}"); return; }
            if (!_predicted.HasValue) _predicted = impact;
            string miss = _aimed ? $", {Apart(vessel.mainBody, impact, _latitude, _longitude):N0} m from the target" : "";
            Log($"entry: height {altitude:N0} m, predicted {impact.Latitude:N4}, {impact.Longitude:N4}{miss}");
        }

        private static double Apart(CelestialBodyComponent body, Impact impact, double latitude, double longitude) =>
            LandingMath.GroundDistance(Ground.SeaPoint(body, impact.Latitude, impact.Longitude), Ground.SeaPoint(body, latitude, longitude));

        private void Landed(CelestialBodyComponent body, Vector3d r, Vector3d surface)
        {
            string miss = _aimed ? $", {Fmt.Dist(LandingMath.GroundDistance(r, Ground.Point(body, _latitude, _longitude)))} from the target" : "";
            if (_predicted.HasValue)
                Log($"first entry prediction was {LandingMath.GroundDistance(Ground.SeaPoint(body, _predicted.Value.Latitude, _predicted.Value.Longitude), r):N0} m from the landing point");
            Log($"landed at {surface.magnitude:N1} m/s (just before: {_descent.Last}){miss}");
            End("Landed" + miss);
        }

        // Up to 4x physics warp on the way down.
        private void Warp(bool wanted)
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

        // The parachutes that are not used up.
        private static List<Data_Parachute> Chutes(VesselComponent vessel)
        {
            var list = new List<Data_Parachute>();
            var parts = vessel.SimulationObject?.PartOwner?.Parts;
            if (parts == null) return list;
            foreach (var part in parts)
                if (part.TryGetModuleData<PartComponentModule_Parachute, Data_Parachute>(out var data)
                    && data.deployState.GetValue() != Data_Parachute.DeploymentStates.CUT)
                    list.Add(data);
            return list;
        }

        private void Drop(VesselComponent vessel)
        {
            if (_node != null) NodeTools.Remove(vessel, _node);
            _node = null;
        }

        private void End(string status)
        {
            Log($"ended at {_vessel?.AltitudeFromTerrain:N0} m: {status}");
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
            Drop(_vessel);
            VesselControl.StopWarp();
            End("Aborted");
        }

        private static void Log(string text) => HamiltonPlugin.Log.LogInfo("Hamilton landing atmo " + text);
    }
}
