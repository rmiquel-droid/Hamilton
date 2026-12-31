using System;
using System.Collections;
using KSP.Game;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;

namespace Hamilton
{
    // Transfers that leave a sphere of influence: planet to planet, or from a moon back to its planet.
    // "Plan" only creates the departure node. "Execute" flies it all: departure, corrections, arrival. Every step looks at
    // where the ship is, so pressing Execute again after an abort or a reload carries on from there.
    internal class TransferPilot : Controller
    {
        private const int FramesPerTry = 4;          // the game recalculates the predicted path in a later frame
        private const int Iterations = 30;
        private const double LongCoast = 10 * 21600; // s to arrival above which a second correction is worth it
        private const double LeastBurn = 0.05;       // m/s below which a correction is not flown

        private readonly VesselComponent _vessel;
        private readonly CelestialBodyComponent _destination;
        private readonly double _periapsis;          // wanted radius at the destination, m
        private readonly bool _retrograde, _circularize, _execute;
        private readonly Func<bool> _autoWarp;

        public override bool MayDeploy => _execute;

        private IEnumerator _routine;
        private Controller _sub;
        private ManeuverNodeData _node;              // a node this pilot made and has not handed to the executor
        private double _arrival = double.NaN;        // expected time at the destination
        private double[] _error;                     // left over after the last aiming
        private Vector3d _burn;

        public TransferPilot(VesselComponent vessel, CelestialBodyComponent destination, double periapsisAltitude,
            bool retrograde, bool circularize, bool execute, Func<bool> autoWarp)
        {
            _vessel = vessel;
            _destination = destination;
            _periapsis = destination.radius + periapsisAltitude;
            _retrograde = retrograde;
            _circularize = circularize;
            _execute = execute;
            _autoWarp = autoWarp;
        }

        public override string[] Stages => new[] { "Depart", "Cruise", "Arrive" };

        public static bool AtMoon(CelestialBodyComponent body) => !body.IsStar && !body.referenceBody.IsStar;

        // Where the vessel would go with this target, or why it cannot.
        public static string Destination(VesselComponent vessel, out CelestialBodyComponent destination)
        {
            destination = null;
            var body = vessel.mainBody;
            var target = vessel.TargetObject;
            var wanted = target != null && target.IsCelestialBody ? target.CelestialBody : null;
            if (target != null && wanted == null) return "Select a planet as the target";

            if (AtMoon(body))
            {
                if (wanted != null && wanted.bodyName != body.referenceBody.bodyName)
                    return $"Return to {body.referenceBody.bodyName} first";
                destination = body.referenceBody;
                return null;
            }
            if (wanted == null) return "Select the target planet on the map";
            if (wanted.IsStar) return "The star is not a transfer target";
            if (!wanted.referenceBody.IsStar)
                return wanted.referenceBody.bodyName == body.bodyName
                    ? "That is a moon of this planet: use the Hohmann transfer" : "Target the planet, not its moon";
            destination = wanted;
            return null;
        }

        // Returns why this cannot start, or null.
        public static string Check(VesselComponent vessel, CelestialBodyComponent destination, double periapsisAltitude,
            bool circularize, bool execute)
        {
            var body = vessel.mainBody;
            var orbit = vessel.Orbit;
            if (vessel.LandedOrSplashed) return "Get into orbit first";
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            double air = destination.hasAtmosphere ? destination.atmosphereDepth : 0;
            if (execute && circularize && periapsisAltitude < air)
                return $"That periapsis is inside the atmosphere: use at least {air / 1000 + 1:N0} km or do not circularize";

            bool departing = !body.IsStar && body.bodyName != destination.bodyName && orbit.PatchEndTransition != PatchTransitionType.Escape;
            if (!departing) return execute ? null : "The departure is already behind you";
            double low = body.radius + (body.hasAtmosphere ? body.atmosphereDepth : 0);
            if (orbit.eccentricity >= 1 || orbit.Periapsis < low) return "Get into a closed orbit above the atmosphere first";
            int patches = PersistentProfileManager.ConicPatchLimit, needed = AtMoon(body) ? 2 : 3;
            if (patches < needed) return $"Raise the conic patch limit in the game settings to at least {needed}";
            return null;
        }

        public override void Update()
        {
            var active = VesselControl.Vessel();
            if (active == null || active.GlobalId != _vessel.GlobalId) { Stop(); Status = "The active vessel changed"; Finished = true; return; }
            if (_routine == null) _routine = Run();
            if (!_routine.MoveNext()) Finished = true;
        }

        private string Here => _vessel.mainBody.bodyName;

        private IEnumerator Run()
        {
            var body = _vessel.mainBody;
            string goal = _destination.bodyName;
            Log($"start at {body.bodyName} to {goal}, periapsis {(_periapsis - _destination.radius) / 1000:N0} km, execute {_execute}; "
                + $"tilt here {body.transform.CelestialTilt}, there {_destination.transform.CelestialTilt}");

            // ----- departure -----

            if (!body.IsStar && body.bodyName != goal && _vessel.Orbit.PatchEndTransition != PatchTransitionType.Escape)
            {
                var departure = Departure();
                while (departure.MoveNext()) yield return null;
                if (_node == null) yield break;
                if (!_execute) { _node = null; yield break; }
                var fly = Fly();
                while (fly.MoveNext()) yield return null;
                if (NodeTools.Nodes(_vessel).Count > 0) yield break;
            }

            // ----- out of the sphere of influence, past any moon on the way -----

            StageIndex = 1;

            var parent = AtMoon(body) ? _destination : _destination.referenceBody;
            while (Here != goal && Here != parent.bodyName)
            {
                var transition = _vessel.Orbit.PatchEndTransition;
                if (transition != PatchTransitionType.Escape && transition != PatchTransitionType.Encounter)
                {
                    Status = $"The path does not leave {Here}";
                    Log(Status);
                    yield break;
                }
                // The game can switch later than predicted; a time already past must still wait a frame.
                var wait = Wait(Math.Max(_vessel.Orbit.EndUT, VesselControl.UT) + 60, $"Leaving {Here} in ", _autoWarp);
                while (wait.MoveNext()) yield return null;
            }

            // ----- corrections on the way (planets) -----

            if (Here != goal)
            {
                // No correction once inside, or when its burn would fall past the entry.
                for (int i = 0; i < 2 && Here != goal && !EntryWithin(900); i++)
                {
                    var correct = Correct();
                    while (correct.MoveNext()) yield return null;
                    if (NodeTools.Nodes(_vessel).Count > 0) yield break; // the executor gave up
                    double left = _arrival - VesselControl.UT;
                    if (i == 1 || !(left > LongCoast)) break;
                    var half = Wait(VesselControl.UT + left / 2, "Second correction in ", _autoWarp);
                    while (half.MoveNext()) yield return null;
                }

                if (Here != goal)
                {
                    if (_vessel.Orbit.PatchEndTransition != PatchTransitionType.Encounter)
                    {
                        Status = $"No encounter with {goal}: {Status}";
                        Log(Status);
                        yield break;
                    }
                    var arrive = Arrive(goal, _vessel.Orbit.EndUT, $"Arriving at {goal} in ", _autoWarp);
                    while (arrive.MoveNext()) yield return null;
                    if (Here != goal) { Status = $"{goal} was not reached"; Log(Status); yield break; }
                }
            }

            // ----- arrival -----

            StageIndex = 2;

            var trim = Trim();
            while (trim.MoveNext()) yield return null;
            if (NodeTools.Nodes(_vessel).Count > 0) yield break;

            string summary = $"At {goal}: periapsis {(_vessel.Orbit.Periapsis - _destination.radius) / 1000:N1} km";
            if (!_circularize) { Status = summary; Log(Status); yield break; }

            // Planned close to the periapsis: a node made hours ahead has come out minutes early.
            if (_vessel.Orbit.TimeToPe > 900)
            {
                var near = Wait(VesselControl.UT + _vessel.Orbit.TimeToPe - 900, "Periapsis in ", _autoWarp);
                while (near.MoveNext()) yield return null;
            }
            VesselControl.StopWarp();
            string problem = OrbitMath.CircularizeAtPeriapsis(_vessel.Orbit, VesselControl.UT, out var circle);
            if (problem != null) { Status = summary + ". " + problem; Log(Status); yield break; }
            var planner = new PlanController(_vessel, circle);
            _sub = planner;
            while (Step()) yield return null;
            if (NodeTools.Nodes(_vessel).Count == 0) yield break;
            if (!planner.Exact) { Status += ". Not flown: check the node in Plan"; Log(Status); yield break; }
            var capture = Fly();
            while (capture.MoveNext()) yield return null;
            if (NodeTools.Nodes(_vessel).Count == 0) { Status = $"Done: orbiting {goal}"; Log(Status); }
        }

        private bool EntryWithin(double seconds) =>
            _vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter && _vessel.Orbit.EndUT - VesselControl.UT < seconds;

        // ----- the departure node -----

        private IEnumerator Departure()
        {
            var body = _vessel.mainBody;
            bool fromMoon = AtMoon(body);
            var orbit = _vessel.Orbit;
            double period = orbit.period;
            if (!Solve(fromMoon, out var ejection, out var problem)) { Status = problem; yield break; }

            // A node made months ahead drifts off, so wait until close and work it out again.
            while (_execute && ejection.UT - VesselControl.UT > 3 * period)
            {
                var wait = Wait(ejection.UT - 2 * period, "Departure window in ", _autoWarp);
                while (wait.MoveNext()) yield return null;
                if (!Solve(fromMoon, out ejection, out problem)) { Status = problem; yield break; }
            }

            var plan = OrbitMath.Make(ejection.UT, ejection.R, ejection.V, ejection.Dv, "");
            var make = Create(plan.UT, plan.Burn);
            while (make.MoveNext()) yield return null;
            if (_node == null) yield break;

            var settle = NodeFit.Settle(_vessel, _node, plan.UT);
            while (settle.MoveNext()) yield return null;
            double burn = _node.BurnDuration;
            if (burn > period / 3)
            {
                Drop();
                Status = $"The departure burn takes {Fmt.Time(burn)}, over a third of the orbit: more thrust or a higher orbit is needed";
                Log(Status);
                yield break;
            }

            var aim = Aim(fromMoon ? Residual.Periapsis : Residual.Point, 0.2, "Aiming the departure");
            while (aim.MoveNext()) yield return null;

            double needed = _node.BurnVector.magnitude, has = _vessel.VesselDeltaV?.TotalDeltaVVac ?? 0;
            Status = $"Departure in {Fmt.Time(_node.Time - VesselControl.UT)}: {needed:N0} m/s. {Describe()}";
            if (burn > period / 6) Status += ". Long burn: expect a larger correction";
            if (has > 0 && has < needed) Status += $". Only {has:N0} m/s of delta-v on board";
            Log(Status);
        }

        private bool Solve(bool fromMoon, out TransferMath.Ejection ejection, out string problem)
        {
            ejection = default;
            problem = null;
            var body = _vessel.mainBody;
            var parking = StateOf(_vessel.Orbit);
            var own = StateOf(body.Orbit);
            double now = VesselControl.UT, mu = body.gravParameter, period = _vessel.Orbit.period;
            double lowest = body.radius + (body.hasAtmosphere ? body.atmosphereDepth : 5000);
            double around;
            Vector3d excess;
            TransferMath.Shortfall shortfall;

            if (fromMoon)
            {
                double muPlanet = _destination.gravParameter;
                own(now, out var r0, out var v0);
                Vector3d normal = Vector3d.Cross(r0, v0).normalized;
                excess = TransferMath.ReturnVelocity(r0, normal, muPlanet, _periapsis) - v0;
                around = now + 60 + period / 2;
                shortfall = (r, v, exit) =>
                {
                    own(exit, out var at, out var moving);
                    return TransferMath.ReturnVelocity(at + r, normal, muPlanet, _periapsis) - (moving + v);
                };
            }
            else
            {
                var destination = StateOf(_destination.Orbit);
                double muSun = body.referenceBody.gravParameter;
                if (!TransferMath.FindWindow(own, destination, muSun, now, mu, _vessel.Orbit.Periapsis,
                        _destination.gravParameter, _periapsis, out var window))
                {
                    problem = "No transfer window found";
                    return false;
                }
                _arrival = window.Departure + window.Flight;
                double arrival = _arrival;
                destination(arrival, out var there, out _);
                excess = window.Excess;
                around = window.Departure;
                shortfall = (r, v, exit) =>
                {
                    own(exit, out var at, out var moving);
                    Vector3d from = at + r;
                    if (!TransferMath.Lambert(from, there, arrival - exit, muSun, Vector3d.Cross(at, moving), out var need, out _))
                        return new Vector3d(0, 0, 0);
                    return need - (moving + v);
                };
                Log($"window: leave in {Fmt.Time(window.Departure - now)}, {window.Flight / 21600:N0} days under way, about {window.Cost:N0} m/s in all");
            }

            if (!TransferMath.FindEjection(parking, mu, body.sphereOfInfluence, lowest, around, period, now + 60,
                    excess, shortfall, out ejection))
            {
                problem = "No departure burn found from this orbit";
                return false;
            }
            Log($"departure: in {Fmt.Time(ejection.UT - now)}, {ejection.Dv.magnitude:N1} m/s");
            return true;
        }

        // ----- corrections -----

        private IEnumerator Correct()
        {
            EstimateArrival();
            double lead = Math.Max(120, Math.Min(600, (_arrival - VesselControl.UT) * 0.01));
            var make = Create(VesselControl.UT + lead, new Vector3d(0, 0, 0.1));
            while (make.MoveNext()) yield return null;
            if (_node == null) yield break;

            var aim = Aim(Residual.Point, 0.05, "Aiming the correction");
            while (aim.MoveNext()) yield return null;
            var fly = FlyIfNeeded("correction");
            while (fly.MoveNext()) yield return null;
        }

        // Just inside the destination's sphere only the periapsis height is put right: it takes very little there.
        private IEnumerator Trim()
        {
            var orbit = _vessel.Orbit;
            double now = VesselControl.UT;
            // On the way out of the destination a periapsis height means nothing any more.
            if (orbit.eccentricity >= 1 && Vector3d.Dot(orbit.GetRelativePositionAtUTZup(now), orbit.GetOrbitalVelocityAtUTZup(now)) > 0) yield break;
            var make = Create(VesselControl.UT + 120, new Vector3d(0, 0, 0.1));
            while (make.MoveNext()) yield return null;
            if (_node == null) yield break;

            var aim = Aim(Residual.Periapsis, 0.1, "Aiming the periapsis");
            while (aim.MoveNext()) yield return null;
            var fly = FlyIfNeeded("trim");
            while (fly.MoveNext()) yield return null;
        }

        private IEnumerator FlyIfNeeded(string name)
        {
            Log($"{name}: {_burn.magnitude:N2} m/s. {Describe()}");
            if (_error == null || _burn.magnitude < LeastBurn) { Drop(); yield break; }
            _node = null;
            var fly = Fly();
            while (fly.MoveNext()) yield return null;
        }

        private IEnumerator Create(double ut, Vector3d burn)
        {
            string failure = null;
            _node = null;
            _burn = burn;
            NodeTools.Create(_vessel, ut, burn, n => _node = n, e => failure = e);
            while (_node == null && failure == null) yield return null;
            if (failure != null) { Status = failure; Log("node failed: " + failure); }
        }

        private IEnumerator Fly()
        {
            _node = null;
            _sub = new NodeExecutor(1, _autoWarp, false);
            while (Step()) yield return null;
            _sub = null;
        }

        private bool Step()
        {
            _sub.Update();
            Status = _sub.Status;
            return !_sub.Finished;
        }

        // ----- aiming on the game's prediction -----

        private enum Residual { Point, Periapsis }

        // Changes the node's three axes until the predicted arrival is right (damped least squares, as in NodeFit).
        private IEnumerator Aim(Residual kind, double probe, string label)
        {
            for (int i = 0; i < FramesPerTry; i++) yield return null;
            double tolerance = Math.Max(1000, 0.005 * (_periapsis - _destination.radius));
            Vector3d burn = _node.BurnVector;
            _error = Error(kind);
            double damping = 1e-4;
            int tries = 0;

            for (; _error != null && tries < Iterations && Length(_error) > tolerance && damping < 1e6; tries++)
            {
                Status = $"{label} ({tries + 1}): {Describe()}";
                var slope = new double[3][];
                for (int k = 0; k < 3; k++)
                {
                    var step = new Vector3d(k == 0 ? probe : 0, k == 1 ? probe : 0, k == 2 ? probe : 0);
                    NodeTools.Move(_vessel, _node, _node.Time, burn + step);
                    for (int i = 0; i < FramesPerTry; i++) yield return null;
                    var probed = Error(kind);
                    if (probed == null || probed.Length != _error.Length) break;
                    slope[k] = new double[_error.Length];
                    for (int j = 0; j < _error.Length; j++) slope[k][j] = (probed[j] - _error[j]) / probe;
                }
                if (slope[0] == null || slope[1] == null || slope[2] == null) break;

                Vector3d change = TransferMath.Step(slope, _error, damping);
                double limit = 0.1 * burn.magnitude + 20;
                if (change.magnitude > limit) change = change * (limit / change.magnitude);
                NodeTools.Move(_vessel, _node, _node.Time, burn + change);
                for (int i = 0; i < FramesPerTry; i++) yield return null;
                var tried = Error(kind);
                if (tried != null && Length(tried) < Length(_error)) { burn += change; _error = tried; damping /= 4; }
                else damping *= 20;
            }

            NodeTools.Move(_vessel, _node, _node.Time, burn);
            for (int i = 0; i < FramesPerTry; i++) yield return null;
            _burn = burn;
            _error = Error(kind);
            Log($"aim {(_error != null && Length(_error) <= tolerance ? "PASS" : "FAIL")}: {Describe()}, {tries} steps, burn x{burn.x:N2} y{burn.y:N2} z{burn.z:N2}");
        }

        private static double Length(double[] e)
        {
            double sum = 0;
            foreach (var x in e) sum += x * x;
            return Math.Sqrt(sum);
        }

        // The predicted patch around a body after the node, or null.
        private PatchedConicsOrbit Predicted(string bodyName)
        {
            var list = _vessel.Orbiter?.ManeuverPlanSolver?.PatchedConicsList;
            if (list == null) return null;
            foreach (object item in list)
                if (item is PatchedConicsOrbit patch && patch.ActivePatch && patch.EndUT > _node.Time
                    && patch.referenceBody.bodyName == bodyName)
                    return patch;
            return null;
        }

        // How far the predicted arrival is from the wanted one, in metres: the periapsis height, or the point aimed at.
        private double[] Error(Residual kind)
        {
            double mu = _destination.gravParameter;
            var there = Predicted(_destination.bodyName);
            if (there != null)
            {
                double at = Math.Max(there.StartUT, _node.Time + Math.Max(0, _node.BurnDuration)) + 1;
                Vector3d r = there.GetRelativePositionAtUTZup(at), v = there.GetOrbitalVelocityAtUTZup(at);
                if (kind == Residual.Periapsis) return new[] { TransferMath.Periapsis(r, v, mu) - _periapsis };
                if (!TransferMath.AimPoint(r, v, mu, _periapsis, _retrograde, out var got, out var wanted)) return null;
                Vector3d off = got - wanted;
                return new[] { off.x, off.y, off.z };
            }
            if (kind == Residual.Periapsis) return null;

            // No encounter yet: bring the closest approach to where the encounter should be.
            var coast = Predicted(_destination.referenceBody.bodyName);
            if (coast == null) return null;
            if (!Closest(coast, Math.Max(coast.StartUT, _node.Time), out Vector3d miss, out Vector3d closing)) return null;
            Vector3d gap = miss - TransferMath.WantedAim(closing, mu, _periapsis, _retrograde);
            return new[] { gap.x, gap.y, gap.z };
        }

        // Where an orbit round the star comes closest to the destination, around the expected arrival.
        private bool Closest(IKeplerPatch orbit, double earliest, out Vector3d miss, out Vector3d closing)
        {
            var target = _destination.Orbit;
            double left = Math.Max(21600, _arrival - earliest);
            TransferMath.Smallest(Math.Max(earliest, _arrival - 0.3 * left), _arrival + 0.3 * left, 200,
                t => (orbit.GetRelativePositionAtUTZup(t) - target.GetRelativePositionAtUTZup(t)).magnitude, out double when);
            miss = orbit.GetRelativePositionAtUTZup(when) - target.GetRelativePositionAtUTZup(when);
            closing = orbit.GetOrbitalVelocityAtUTZup(when) - target.GetOrbitalVelocityAtUTZup(when);
            return closing.magnitude > 1;
        }

        // The arrival time is forgotten after a reload: take the closest approach of the path being flown.
        private void EstimateArrival()
        {
            var orbit = _vessel.Orbit;
            var target = _destination.Orbit;
            double now = VesselControl.UT, mu = _destination.referenceBody.gravParameter;
            double a = (orbit.GetRelativePositionAtUTZup(now).magnitude + (target.Apoapsis + target.Periapsis) / 2) / 2;
            double half = Math.PI * Math.Sqrt(a * a * a / mu);
            double to = double.IsNaN(_arrival) ? now + 1.5 * half : _arrival + 0.2 * (_arrival - now);
            double from = double.IsNaN(_arrival) ? now + 0.05 * half : Math.Max(now, _arrival - 0.2 * (_arrival - now));
            TransferMath.Smallest(from, to, 1000,
                t => (orbit.GetRelativePositionAtUTZup(t) - target.GetRelativePositionAtUTZup(t)).magnitude, out _arrival);
        }

        private string Describe()
        {
            double radius = _destination.radius;
            var there = _node == null ? null : Predicted(_destination.bodyName);
            if (there != null)
                return $"{_destination.bodyName} periapsis {(there.Periapsis - radius) / 1000:N1} km, i {there.inclination:N1}°";
            var coast = _node == null ? null : Predicted(_destination.referenceBody.bodyName);
            if (coast != null && !double.IsNaN(_arrival) && Closest(coast, _node.Time, out var miss, out _))
                return $"no encounter yet, passes {miss.magnitude / 1000:N0} km from {_destination.bodyName}";
            return "no predicted arrival";
        }

        private static TransferMath.State StateOf(IKeplerPatch orbit) => (double ut, out Vector3d r, out Vector3d v) =>
        {
            r = orbit.GetRelativePositionAtUTZup(ut);
            v = orbit.GetOrbitalVelocityAtUTZup(ut);
        };

        private void Drop()
        {
            if (_node != null) NodeTools.Remove(_vessel, _node);
            _node = null;
        }

        public override void Stop()
        {
            Log("stopped");
            _sub?.Stop();
            Drop();
            VesselControl.StopWarp();
            VesselControl.SetThrottle(0);
        }

        private static void Log(string text) => HamiltonPlugin.Log.LogInfo("Hamilton transfer " + text);
    }
}
