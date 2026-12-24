using System;
using System.Collections;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;

namespace MJRedux
{
    // Hohmann transfer to the selected moon or vessel. A closed-form departure is only the first guess:
    // the node's time and prograde delta-v are then adjusted until the game's own predicted trajectory
    // arrives at the wanted distance. Runs as a controller, one step per frame.
    internal class HohmannPlanner : Controller
    {
        private const int MaxTries = 150;
        private const int FramesPerTry = 4;    // the game recalculates the predicted path in a later frame
        private const double NoEncounter = 1e12;

        private readonly VesselComponent _vessel;
        private readonly double _moonAlt;      // wanted periapsis altitude at a moon, m
        private readonly double _approach;     // wanted closest approach to a vessel, m
        private readonly bool _retrograde;
        private readonly bool _circularize;
        private readonly bool _correct;       // fix the course of a transfer already under way

        private IEnumerator _routine;

        private CelestialBodyComponent _moon;  // null when the target is a vessel
        private IKeplerPatch _target;
        private ManeuverNodeData _node;
        private double _transferTime;

        private double _error;                 // result of the last Score
        private string _result = "";
        private double _arrivalUT;             // moon: periapsis time. Vessel: closest approach time.
        private PatchedConicsOrbit _moonPatch;
        private double _best;                  // result of the last Refine
        private int _tries;
        private Vector3d _burn;

        public HohmannPlanner(VesselComponent vessel, double moonAlt, double approach, bool retrograde, bool circularize, bool correct = false)
        {
            _vessel = vessel;
            _moonAlt = moonAlt;
            _approach = approach;
            _retrograde = retrograde;
            _circularize = circularize;
            _correct = correct;
        }

        public override void Update()
        {
            if (_routine == null) _routine = Run();
            var active = VesselControl.Vessel();
            if (active == null || active.GlobalId != _vessel.GlobalId) { Status = "The active vessel changed"; Finished = true; return; }
            if (!_routine.MoveNext()) Finished = true;
        }

        private IEnumerator Run()
        {
            var target = _vessel.TargetObject;
            if (target == null) { Status = "Select a target first"; yield break; }
            if (target.IsCelestialBody) { _moon = target.CelestialBody; _target = _moon?.Orbit; }
            else if (target.IsVessel) _target = target.Vessel?.Orbit;
            else if (target.IsPart) _target = target.Part?.PartOwner?.SimulationObject?.Vessel?.Orbit;

            IKeplerPatch orbit = _vessel.Orbit;
            if (_target == null || orbit == null) { Status = "The target has no orbit"; yield break; }
            if (_target.referenceBody.bodyName != orbit.referenceBody.bodyName)
            {
                Status = "The target orbits a different body (needs an ejection burn, not supported yet)";
                yield break;
            }
            if (orbit.eccentricity >= 1 || _target.eccentricity >= 1) { Status = "Both orbits must be closed"; yield break; }
            if (NodeTools.Nodes(_vessel).Count > 0) { Status = "Clear the existing nodes first"; yield break; }

            if (_correct)
            {
                var correction = Correct(orbit);
                while (correction.MoveNext()) yield return null;
                yield break;
            }

            // First guess: wait for the time when a half ellipse from here ends where the target will be.
            double mu = orbit.referenceBody.gravParameter;
            if (!FindDeparture(orbit, mu, out double departUT)) { Status = "No transfer window found"; yield break; }

            Vector3d r = orbit.GetRelativePositionAtUTZup(departUT);
            Vector3d v = orbit.GetOrbitalVelocityAtUTZup(departUT);
            double r2 = _target.GetRelativePositionAtUTZup(departUT + _transferTime).magnitude;
            double dv = Math.Sqrt(mu * (2 / r.magnitude - 2 / (r.magnitude + r2))) - v.magnitude;

            Vector3d normalA = Vector3d.Cross(r, v).normalized;
            Vector3d normalB = Vector3d.Cross(_target.GetRelativePositionAtUTZup(departUT), _target.GetOrbitalVelocityAtUTZup(departUT)).normalized;
            double relativeInclination = Vector3d.Angle(normalA, normalB);

            Log($"guess: in {departUT - VesselControl.UT:N0} s, {dv:N2} m/s, transfer {_transferTime:N0} s, relative inclination {relativeInclination:N2}°");
            Status = "Creating the transfer node...";

            string failure = null;
            NodeTools.Create(_vessel, departUT, new Vector3d(0, 0, dv), n => _node = n, e => failure = e);
            while (_node == null && failure == null) yield return null;
            if (failure != null) { Status = failure; yield break; }

            // Refine: try a step in delta-v or time, keep it when the prediction gets closer, else halve the steps.
            double tolerance = Tolerance();
            var refine = Refine(_node, new Vector3d(0, 0, dv), () => { Score(); return _error; },
                Math.Max(2, Math.Abs(dv) * 0.01), orbit.period / 60, tolerance, VesselControl.UT + OrbitMath.MinLead);
            while (refine.MoveNext()) yield return null;
            Log($"done {(_error <= tolerance ? "PASS" : "FAIL")}: {_result}, {_tries} tries, {_burn.z:N2} m/s");

            string summary = (_error <= tolerance ? "Transfer: " : "Best found: ") + _result;
            if (relativeInclination > 1) summary += $". Planes differ by {relativeInclination:N1}°: match planes first for a better result";

            if (_circularize)
            {
                if (_error >= NoEncounter) summary += ". No arrival node without an encounter";
                else if (_moon != null && _moonPatch.Periapsis <= _moon.radius) summary += ". No arrival node: the periapsis is below the surface";
                else if (_moon != null)
                {
                    ArrivalWatch.Arm(_vessel, _moon.bodyName);
                    summary += $". The circularize node is created when you reach {_moon.bodyName}";
                    Log("arrival node waits for the moon");
                }
                else
                {
                    var plan = ArrivalBurn();
                    ManeuverNodeData second = null;
                    NodeTools.Create(_vessel, plan.UT, plan.Burn, n => second = n, e => failure = e);
                    while (second == null && failure == null) yield return null;
                    summary += failure != null ? ". Arrival node failed: " + failure : ". " + plan.Text;
                    Log($"arrival node: {plan.Text}, {(plan.UT - _node.Time):N0} s after the transfer node, x{plan.Burn.x:N1} y{plan.Burn.y:N1} z{plan.Burn.z:N1}, {failure ?? "created"}");

                    if (second != null)
                    {
                        var result = new string[1];
                        var fit = NodeFit.Run(_vessel, second, plan, result);
                        Status = "Adjusting the arrival node...";
                        while (fit.MoveNext()) yield return null;
                        summary += ". " + result[0];
                    }
                }
            }
            Status = summary;
        }

        // A small burn soon, on all three axes, that brings the predicted path back to the wanted arrival. A real
        // burn never lands exactly on its node, and the miss grows with the length of the transfer.
        private IEnumerator Correct(IKeplerPatch orbit)
        {
            double now = VesselControl.UT;
            Minimum(now + 60, now + orbit.period, 720,
                t => (orbit.GetRelativePositionAtUTZup(t) - _target.GetRelativePositionAtUTZup(t)).magnitude, out double arrival);
            double ut = now + Math.Max(90, Math.Min(600, (arrival - now) * 0.1));
            _transferTime = arrival - ut;

            string failure = null;
            var start = new Vector3d(0, 0, 0.01);
            Status = "Creating the correction node...";
            NodeTools.Create(_vessel, ut, start, n => _node = n, e => failure = e);
            while (_node == null && failure == null) yield return null;
            if (failure != null) { Status = failure; yield break; }

            double tolerance = Tolerance();
            var refine = Refine(_node, start, () => { Score(); return _error; }, 2, 0, tolerance, ut, true);
            while (refine.MoveNext()) yield return null;
            Log($"correction {(_error <= tolerance ? "PASS" : "FAIL")}: {_result}, {_tries} tries, x{_burn.x:N2} y{_burn.y:N2} z{_burn.z:N2} m/s");

            if (_burn.magnitude < 0.05)
            {
                NodeTools.Remove(_vessel, _node);
                Status = "No correction needed: " + _result;
            }
            else Status = $"Correction of {_burn.magnitude:N2} m/s: {_result}";
        }

        private double Tolerance() => _moon != null ? Math.Max(1000, 0.005 * _moonAlt) : Math.Max(10, 0.05 * _approach);

        // Tries steps in delta-v and time (prograde only, or all three axes). A step that brings the score
        // down is kept; when none does, the steps are halved.
        private IEnumerator Refine(ManeuverNodeData node, Vector3d burn, Func<double> score,
            double stepDv, double stepT, double tolerance, double earliestUT, bool allAxes = false)
        {
            double bestUT = node.Time;
            _burn = burn;
            for (int i = 0; i < FramesPerTry; i++) yield return null;
            _best = score();
            _tries = 1;

            while (_tries < MaxTries && _best > tolerance && stepDv > 0.001)
            {
                bool improved = false;
                for (int k = 0; k < (allAxes ? 8 : 4) && !improved; k++)
                {
                    double ut = bestUT + (k == 2 ? stepT : k == 3 ? -stepT : 0);
                    var next = new Vector3d(
                        _burn.x + (k == 4 ? stepDv : k == 5 ? -stepDv : 0),
                        _burn.y + (k == 6 ? stepDv : k == 7 ? -stepDv : 0),
                        _burn.z + (k == 0 ? stepDv : k == 1 ? -stepDv : 0));
                    if (ut < earliestUT || (stepT == 0 && (k == 2 || k == 3))) continue;

                    NodeTools.Move(_vessel, node, ut, next);
                    for (int i = 0; i < FramesPerTry; i++) yield return null;
                    double error = score();
                    _tries++;
                    Status = $"Refining ({_tries}): {_result}";

                    if (error < _best) { _best = error; bestUT = ut; _burn = next; improved = true; }
                }
                if (!improved) { stepDv /= 2; stepT /= 2; }
            }

            NodeTools.Move(_vessel, node, bestUT, _burn);
            for (int i = 0; i < FramesPerTry; i++) yield return null;
            score();
        }

        // The angle still missing between the transfer's far end and the target, in radians.
        private double PhaseError(IKeplerPatch orbit, double mu, double ut)
        {
            Vector3d r = orbit.GetRelativePositionAtUTZup(ut);
            Vector3d normal = Vector3d.Cross(r, orbit.GetOrbitalVelocityAtUTZup(ut)).normalized;
            double r1 = r.magnitude;

            _transferTime = Math.PI * Math.Sqrt(Math.Pow((r1 + (_target.Apoapsis + _target.Periapsis) / 2) / 2, 3) / mu);
            for (int i = 0; i < 5; i++)
            {
                double r2 = _target.GetRelativePositionAtUTZup(ut + _transferTime).magnitude;
                _transferTime = Math.PI * Math.Sqrt(Math.Pow((r1 + r2) / 2, 3) / mu);
            }

            Vector3d arrive = _target.GetRelativePositionAtUTZup(ut + _transferTime);
            arrive -= normal * Vector3d.Dot(arrive, normal);
            Vector3d opposite = r * -1.0;
            return Math.Atan2(Vector3d.Dot(Vector3d.Cross(opposite, arrive), normal), Vector3d.Dot(opposite, arrive));
        }

        private bool FindDeparture(IKeplerPatch orbit, double mu, out double departUT)
        {
            departUT = 0;
            double p1 = orbit.period, p2 = _target.period;
            double beat = Math.Abs(1 / p1 - 1 / p2);
            if (beat < 1e-12) return false;

            double span = 1.3 / beat;
            int steps = (int)Math.Min(5000, Math.Max(400, span / Math.Min(p1, p2) * 36));
            double start = VesselControl.UT + 60, step = span / steps;

            double previous = PhaseError(orbit, mu, start);
            for (int i = 1; i <= steps; i++)
            {
                double t = start + i * step;
                double current = PhaseError(orbit, mu, t);
                // A sign change near zero is a window; one near ±180° is only the angle wrapping around.
                if (Math.Sign(current) != Math.Sign(previous) && Math.Abs(current) < Math.PI / 2 && Math.Abs(previous) < Math.PI / 2)
                {
                    double low = t - step, high = t;
                    for (int j = 0; j < 40; j++)
                    {
                        double mid = (low + high) / 2;
                        if (Math.Sign(PhaseError(orbit, mu, mid)) == Math.Sign(previous)) low = mid;
                        else high = mid;
                    }
                    departUT = (low + high) / 2;
                    PhaseError(orbit, mu, departUT); // leaves the matching transfer time behind
                    return true;
                }
                previous = current;
            }
            return false;
        }

        // Reads the predicted path after the node and sets _error, _result and _arrivalUT.
        private void Score()
        {
            if (_moon != null)
            {
                _moonPatch = MoonPatch();
                if (_moonPatch != null)
                {
                    bool backwards = _moonPatch.inclination > 90;
                    double signed = _moonPatch.Periapsis * (backwards ? -1 : 1);
                    double wanted = (_moon.radius + _moonAlt) * (_retrograde ? -1 : 1);
                    _error = Math.Abs(signed - wanted);
                    // The correction burn can also turn the arrival toward the equator; each degree counts as 2 km.
                    double tilt = _retrograde ? 180 - _moonPatch.inclination : _moonPatch.inclination;
                    if (_correct) _error = Math.Sqrt(_error * _error + tilt * tilt * 2000 * 2000);
                    _result = $"Pe {(_moonPatch.Periapsis - _moon.radius) / 1000:N1} km, {(backwards ? "retrograde" : "prograde")}, i {_moonPatch.inclination:N1}°";
                    return;
                }
            }

            double distance = ClosestApproach(out _arrivalUT);
            if (_moon != null)
            {
                _error = NoEncounter + distance;
                _result = $"no encounter yet, passes {distance / 1000:N0} km from the moon";
            }
            else
            {
                _error = distance >= double.MaxValue / 2 ? NoEncounter * 2 : Math.Abs(distance - _approach);
                _result = $"closest approach {Fmt.Dist(distance)}";
            }
        }

        private PatchedConicsOrbit MoonPatch()
        {
            var list = _vessel.Orbiter?.ManeuverPlanSolver?.PatchedConicsList;
            if (list == null) return null;
            foreach (object item in list)
                if (item is PatchedConicsOrbit patch && patch.ActivePatch && patch.EndUT > _node.Time
                    && patch.referenceBody.bodyName == _moon.bodyName)
                    return patch;
            return null;
        }

        private double ClosestApproach(out double bestUT)
        {
            double arrival = _node.Time + _transferTime;
            double from = Math.Max(_node.Time + 1, arrival - _transferTime / 2);
            return Minimum(from, arrival + _transferTime / 2, 120, t =>
            {
                var patch = NodeTools.PatchAfter(_vessel, t);
                if (patch == null || patch.referenceBody.bodyName != _target.referenceBody.bodyName) return double.MaxValue;
                return (patch.GetRelativePositionAtUTZup(t) - _target.GetRelativePositionAtUTZup(t)).magnitude;
            }, out bestUT);
        }

        // Smallest value of a function of time: coarse samples, then a golden section search around the best one.
        internal static double Minimum(double from, double to, int samples, Func<double, double> value, out double bestT)
        {
            double step = (to - from) / samples, best = double.MaxValue;
            bestT = from;
            for (int i = 0; i <= samples; i++)
            {
                double t = from + i * step, x = value(t);
                if (x < best) { best = x; bestT = t; }
            }

            double low = Math.Max(from, bestT - step), high = Math.Min(to, bestT + step);
            const double ratio = 0.6180339887498949;
            for (int i = 0; i < 40; i++)
            {
                double a = high - (high - low) * ratio, b = low + (high - low) * ratio;
                if (value(a) < value(b)) high = b;
                else low = a;
            }
            double refined = (low + high) / 2, refinedValue = value(refined);
            if (refinedValue < best) { best = refinedValue; bestT = refined; }
            return best;
        }

        // The second node for a vessel target: match its velocity at the closest approach.
        private PlannedBurn ArrivalBurn()
        {
            var patch = NodeTools.PatchAfter(_vessel, _arrivalUT);
            Vector3d r = patch.GetRelativePositionAtUTZup(_arrivalUT);
            Vector3d v = patch.GetOrbitalVelocityAtUTZup(_arrivalUT);
            Vector3d dv = _target.GetOrbitalVelocityAtUTZup(_arrivalUT) - v;
            var plan = OrbitMath.Make(_arrivalUT, r, v, dv, $"Match velocity: {dv.magnitude:N1} m/s");
            plan.Body = patch.referenceBody;
            plan.NoFit = true;
            return plan;
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST hohmann " + text);
    }
}
