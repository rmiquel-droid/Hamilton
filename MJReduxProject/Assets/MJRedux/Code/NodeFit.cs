using System;
using System.Collections;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UnityEngine;

namespace MJRedux
{
    // The formulas assume an instant burn. A real burn takes time, so after a node is created it is centred on the
    // planned moment and its delta-v is adjusted until the game's predicted orbit matches the one the formula wanted.
    // Only the prediction is compared, so it does not matter how the game orients the node's axes.
    internal static class NodeFit
    {
        private const int FramesPerTry = 4;     // the game recalculates the predicted path in a later frame
        private const int Iterations = 10;
        private const double Good = 0.002;      // about 0.1° of plane, or 0.2% of size and eccentricity
        private const double Probe = 2;         // m/s used to measure what each axis does

        // result[0] receives a text describing how close the node got.
        public static IEnumerator Run(VesselComponent vessel, ManeuverNodeData node, PlannedBurn plan, string[] result, bool retry = true)
        {
            double mu = plan.Body.gravParameter;
            var wanted = Elements(plan.R, plan.V, mu);

            for (int i = 0; i < FramesPerTry; i++) yield return null;
            var settle = Settle(vessel, node, plan.UT);
            while (settle.MoveNext()) yield return null;
            LogCentre(node, plan);
            if (plan.NoFit) { result[0] = "burn " + node.BurnVector.magnitude.ToString("N1") + " m/s"; yield break; }

            Vector3d planned = node.BurnVector;
            Vector3d burn = planned;
            var error = Residual(vessel, node, plan, wanted, mu);
            if (error == null) { result[0] = "could not read the predicted orbit"; yield break; }
            double damping = 1e-6;

            for (int n = 0; n < Iterations && Largest(error) > Good; n++)
            {
                var slope = new double[3][];
                for (int k = 0; k < 3; k++)
                {
                    var step = new Vector3d(k == 0 ? Probe : 0, k == 1 ? Probe : 0, k == 2 ? Probe : 0);
                    NodeTools.Move(vessel, node, node.Time, burn + step);
                    for (int i = 0; i < FramesPerTry; i++) yield return null;
                    var probed = Residual(vessel, node, plan, wanted, mu);
                    if (probed == null) break;
                    slope[k] = new double[error.Length];
                    for (int j = 0; j < error.Length; j++) slope[k][j] = (probed[j] - error[j]) / Probe;
                }
                if (slope[0] == null || slope[1] == null || slope[2] == null) break;

                Vector3d change = Step(slope, error, damping);
                double limit = 0.3 * burn.magnitude + 50;
                if (change.magnitude > limit) change = change * (limit / change.magnitude);

                NodeTools.Move(vessel, node, node.Time, burn + change);
                for (int i = 0; i < FramesPerTry; i++) yield return null;
                var tried = Residual(vessel, node, plan, wanted, mu);
                if (tried != null && Sum(tried) < Sum(error)) { burn += change; error = tried; damping /= 4; }
                else damping *= 30;
            }

            NodeTools.Move(vessel, node, node.Time, burn);
            for (int i = 0; i < FramesPerTry; i++) yield return null;

            if (retry && Largest(error) > 5 * Good)
            {
                NodeTools.Move(vessel, node, node.Time, planned);
                for (int i = 0; i < FramesPerTry; i++) yield return null;
                var again = Run(vessel, node, plan, result, false);
                while (again.MoveNext()) yield return null;
                yield break;
            }

            double plane = Math.Sqrt(error[4] * error[4] + error[5] * error[5] + error[6] * error[6]) * 180 / Math.PI;
            bool pass = Largest(error) <= 5 * Good;
            result[0] = $"{(pass ? "" : "not exact: ")}{Describe(vessel, node, plan)}, plane error {plane:N2}°";
            MJReduxPlugin.Log.LogInfo($"MJRedux TEST fit {(pass ? "PASS" : "FAIL")}: {result[0]}, burn x{burn.x:N1} y{burn.y:N1} z{burn.z:N1}");
        }

        private static void LogCentre(ManeuverNodeData node, PlannedBurn plan) => MJReduxPlugin.Log.LogInfo(
            $"MJRedux TEST fit centre: node {node.Time - plan.UT:N1} s from the planned moment, burn {node.BurnDuration:N1} s, "
            + $"planned in {plan.UT - VesselControl.UT:N0} s, {node.BurnVector.magnitude:N1} m/s");

        // Centres a new node. Right after a throttled burn the game still works out burn times from that low thrust
        // (up to 20 times too long, seen at Duna), so rest at zero throttle and have it work the time out again.
        internal static IEnumerator Settle(VesselComponent vessel, ManeuverNodeData node, double ut)
        {
            for (int pass = 0; pass < 5; pass++)
            {
                VesselControl.SetThrottle(0);
                float until = Time.realtimeSinceStartup + 0.5f;
                while (Time.realtimeSinceStartup < until) yield return null;

                double before = node.Time;
                NodeTools.Move(vessel, node, node.Time, node.BurnVector); // no change, but the game recomputes the node
                for (int i = 0; i < FramesPerTry; i++) yield return null;
                Centre(vessel, node, ut);
                for (int i = 0; i < FramesPerTry; i++) yield return null;
                if (pass > 0 && Math.Abs(node.Time - before) < 0.5) yield break;
            }
        }

        // A node's time is when the burn starts, so start half a burn early.
        private static void Centre(VesselComponent vessel, ManeuverNodeData node, double ut)
        {
            double start = ut - Math.Max(0, node.BurnDuration) / 2;
            double earliest = VesselControl.UT + 1;
            foreach (var other in NodeTools.Nodes(vessel))
                if (other.NodeID != node.NodeID && other.Time < node.Time)
                    earliest = Math.Max(earliest, other.Time + Math.Max(0, other.BurnDuration) + 1);
            NodeTools.Move(vessel, node, Math.Max(start, earliest), node.BurnVector);
        }

        private static PatchedConicsOrbit After(VesselComponent vessel, ManeuverNodeData node, PlannedBurn plan, out double ut)
        {
            ut = node.Time + Math.Max(0, node.BurnDuration) + 5;
            var patch = NodeTools.PatchAfter(vessel, ut) as PatchedConicsOrbit;
            return patch != null && patch.referenceBody.bodyName == plan.Body.bodyName ? patch : null;
        }

        private struct Shape
        {
            public double A;
            public Vector3d E, H;   // eccentricity vector and orbit normal
        }

        private static Shape Elements(Vector3d r, Vector3d v, double mu)
        {
            Vector3d h = Vector3d.Cross(r, v);
            return new Shape
            {
                A = 1 / (2 / r.magnitude - v.sqrMagnitude / mu),
                E = Vector3d.Cross(v, h) * (1 / mu) - r.normalized,
                H = h.normalized
            };
        }

        private static double[] Residual(VesselComponent vessel, ManeuverNodeData node, PlannedBurn plan, Shape wanted, double mu)
        {
            var patch = After(vessel, node, plan, out double ut);
            if (patch == null) return null;
            var got = Elements(patch.GetRelativePositionAtUTZup(ut), patch.GetOrbitalVelocityAtUTZup(ut), mu);
            Vector3d e = got.E - wanted.E, h = got.H - wanted.H;
            return new[] { (got.A - wanted.A) / Math.Abs(wanted.A), e.x, e.y, e.z, h.x, h.y, h.z };
        }

        private static string Describe(VesselComponent vessel, ManeuverNodeData node, PlannedBurn plan)
        {
            var patch = After(vessel, node, plan, out _);
            if (patch == null) return "no orbit after the burn";
            double radius = plan.Body.radius;
            return $"orbit {(patch.Periapsis - radius) / 1000:N1} x {(patch.Apoapsis - radius) / 1000:N1} km";
        }

        // One damped least-squares step: solve (JtJ + damping) d = -Jt error.
        private static Vector3d Step(double[][] slope, double[] error, double damping)
        {
            var m = new double[3, 4];
            for (int a = 0; a < 3; a++)
            {
                for (int b = 0; b < 3; b++)
                    for (int j = 0; j < error.Length; j++) m[a, b] += slope[a][j] * slope[b][j];
                for (int j = 0; j < error.Length; j++) m[a, 3] -= slope[a][j] * error[j];
                m[a, a] += damping;
            }
            for (int p = 0; p < 3; p++)
                for (int row = p + 1; row < 3; row++)
                {
                    double f = m[row, p] / m[p, p];
                    for (int c = p; c < 4; c++) m[row, c] -= f * m[p, c];
                }
            double z = m[2, 3] / m[2, 2];
            double y = (m[1, 3] - m[1, 2] * z) / m[1, 1];
            double x = (m[0, 3] - m[0, 1] * y - m[0, 2] * z) / m[0, 0];
            return new Vector3d(x, y, z);
        }

        private static double Sum(double[] e)
        {
            double s = 0;
            foreach (var x in e) s += x * x;
            return s;
        }

        private static double Largest(double[] e)
        {
            double s = 0;
            foreach (var x in e) s = Math.Max(s, Math.Abs(x));
            return s;
        }
    }

    // Creates the node for a planned burn and then fits it.
    internal class PlanController : Controller
    {
        private readonly VesselComponent _vessel;
        private readonly PlannedBurn _plan;
        private IEnumerator _routine;

        public PlanController(VesselComponent vessel, PlannedBurn plan)
        {
            _vessel = vessel;
            _plan = plan;
        }

        // False when the predicted orbit does not match the wanted one: such a node should not be flown unseen.
        public bool Exact { get; private set; }

        public override void Update()
        {
            if (_routine == null) _routine = Run();
            if (!_routine.MoveNext()) Finished = true;
        }

        private IEnumerator Run()
        {
            ManeuverNodeData node = null;
            string failure = null;
            Status = "Creating node...";
            NodeTools.Create(_vessel, _plan.UT, _plan.Burn, n => node = n, e => failure = e);
            while (node == null && failure == null) yield return null;
            if (failure != null) { Status = failure; yield break; }

            Status = _plan.Text + ". Adjusting...";
            var result = new string[1];
            var fit = NodeFit.Run(_vessel, node, _plan, result);
            while (fit.MoveNext()) yield return null;
            Status = _plan.Text + ". " + result[0];
            Exact = !result[0].StartsWith("not exact") && !result[0].StartsWith("could not");
        }
    }
}
