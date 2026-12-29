using System;
using KSP.Sim;
using KSP.Sim.impl;

namespace MJRedux
{
    // One planned burn, ready to become a node.
    internal class PlannedBurn
    {
        public double UT;
        public Vector3d R, V;               // state right after an instant burn: the orbit NodeFit aims for
        public CelestialBodyComponent Body;

        // Node coordinates: x radial out, y normal, z prograde (m/s).
        public Vector3d Burn;

        public string Text;
        public bool NoFit;   // only centre the node: fitting the whole orbit goes wrong for velocity matching (110 km miss)

        // Plane changes only: the plane before and the wanted plane (unit normals). Used to check the sign of the normal axis.
        public bool HasPlane;
        public Vector3d PlaneBefore;
        public Vector3d PlaneWanted;
    }

    internal enum Op
    {
        CircularizeAp,
        CircularizePe,
        SetPe,
        SetAp,
        InclinationAN,
        InclinationDN,
        MatchPlanesAN,
        MatchPlanesDN
    }

    // Burn calculations for the basic maneuvers. Everything works from the orbit's position and velocity at the burn time
    // (the body-relative "Zup" frame), so it needs no special cases for the orbit's shape or the burn point.
    internal static class OrbitMath
    {
        // +1 or -1. If the game's normal axis points the other way, the planner finds out after the first plane change and flips this.
        public static double NormalSign = 1;

        // A burn is never planned sooner than this many seconds from the start time.
        public const double MinLead = 15;

        private const double PoleToleranceDeg = 0.5;

        // Returns an error text, or null when plan is filled in.
        public static string Plan(Op op, IKeplerPatch orbit, double startUT, double value, IKeplerPatch target, out PlannedBurn plan)
        {
            // An arriving (open) orbit can still be circularized at its periapsis.
            if (op == Op.CircularizePe && orbit != null && orbit.eccentricity >= 1)
                return CircularizeAtPeriapsis(orbit, startUT, out plan);

            string error = PlanOp(op, orbit, startUT, value, target, out plan);
            if (error == null) plan.Body = orbit.referenceBody;
            return error;
        }

        // Circularizes at the periapsis, found by searching the path, so it works for open orbits too.
        public static string CircularizeAtPeriapsis(IKeplerPatch orbit, double startUT, out PlannedBurn plan)
        {
            plan = null;
            if (orbit == null) return "No orbit";

            double from = startUT + MinLead;
            // A closed orbit has one periapsis per period; an open path is searched to where it ends.
            double to = orbit.eccentricity < 1 ? from + orbit.period
                : orbit.EndUT > from ? Math.Min(orbit.EndUT, from + 2e7) : from + 200000;
            Func<double, double> radius = t => orbit.GetRelativePositionAtUTZup(t).magnitude;
            HohmannPlanner.Minimum(from, to, 2000, radius, out double ut);
            // The search of an open path can end short of the periapsis, so also look around the game's own time for it.
            double toPe = orbit.TimeToPe;
            if (orbit.eccentricity >= 1 && toPe > MinLead)
            {
                HohmannPlanner.Minimum(Math.Max(from, startUT + toPe - 900), startUT + toPe + 900, 200, radius, out double near);
                if (radius(near) < radius(ut)) ut = near;
            }
            MJReduxPlugin.Log.LogInfo($"MJRedux TEST periapsis: in {ut - startUT:N0} s (game {toPe:N0} s, path ends {orbit.EndUT - startUT:N0} s, "
                + $"{orbit.PatchEndTransition}), radius {radius(ut) / 1000:N1} km, periapsis {orbit.Periapsis / 1000:N1} km");
            if (ut < from + 1) return "The periapsis has already passed";
            // A burn anywhere else would leave a bad orbit.
            if (radius(ut) > orbit.Periapsis * 1.01) return "Could not find the periapsis on the path";

            State(orbit, ut, out var r, out var v);
            Vector3d dv = v.normalized * Math.Sqrt(orbit.referenceBody.gravParameter / r.magnitude) - v;
            plan = Make(ut, r, v, dv, $"Circularize at Pe: {dv.magnitude:N1} m/s");
            plan.Body = orbit.referenceBody;
            return null;
        }

        // Match planes at whichever node comes first.
        public static string MatchPlanesEarliest(IKeplerPatch orbit, double startUT, IKeplerPatch target, out PlannedBurn plan)
        {
            string error = Plan(Op.MatchPlanesAN, orbit, startUT, 0, target, out plan);
            string other = Plan(Op.MatchPlanesDN, orbit, startUT, 0, target, out var descending);
            if (other == null && (error != null || descending.UT < plan.UT)) { plan = descending; error = null; }
            return error;
        }


        // Cancels the velocity difference to the target where the two come closest within the next orbit.
        public static string MatchVelocity(IKeplerPatch orbit, double startUT, IKeplerPatch target, out PlannedBurn plan)
        {
            plan = null;
            if (orbit == null) return "No orbit";
            if (target.referenceBody.bodyName != orbit.referenceBody.bodyName) return "The target orbits a different body";

            double from = startUT + MinLead, step = orbit.period / 720;
            Func<double, double> distance = t => (orbit.GetRelativePositionAtUTZup(t) - target.GetRelativePositionAtUTZup(t)).magnitude;
            double best = double.MaxValue, ut = from;
            for (int i = 0; i <= 720; i++)
            {
                double x = distance(from + i * step);
                if (x < best) { best = x; ut = from + i * step; }
            }
            for (double s = step / 2; s > 0.01; s /= 2)
            {
                if (ut - s >= from && distance(ut - s) < distance(ut)) ut -= s;
                else if (distance(ut + s) < distance(ut)) ut += s;
            }

            State(orbit, ut, out var r, out var v);
            Vector3d dv = target.GetOrbitalVelocityAtUTZup(ut) - v;
            plan = Make(ut, r, v, dv, $"Match velocity at {Fmt.Dist(distance(ut))}: {dv.magnitude:N1} m/s");
            plan.Body = orbit.referenceBody;
            plan.NoFit = true;
            return null;
        }

        private static string PlanOp(Op op, IKeplerPatch orbit, double startUT, double value, IKeplerPatch target, out PlannedBurn plan)
        {
            plan = null;
            if (orbit == null) return "No orbit";
            if (orbit.eccentricity >= 1 || orbit.period <= 0) return "This orbit is not closed";

            double t0 = startUT + MinLead;
            double mu = orbit.referenceBody.gravParameter;
            double bodyRadius = orbit.referenceBody.radius;

            switch (op)
            {
                case Op.CircularizeAp:
                case Op.CircularizePe:
                {
                    bool atAp = op == Op.CircularizeAp;
                    double ut = FindExtreme(orbit, t0, atAp);
                    State(orbit, ut, out var r, out var v);
                    Vector3d dv = v.normalized * Math.Sqrt(mu / r.magnitude) - v;
                    plan = Make(ut, r, v, dv, $"Circularize at {(atAp ? "Ap" : "Pe")}: {dv.magnitude:N1} m/s");
                    return null;
                }

                case Op.SetPe:
                case Op.SetAp:
                {
                    bool setPe = op == Op.SetPe;
                    double ut = FindExtreme(orbit, t0, setPe); // Pe is set by burning at Ap, and the other way round
                    State(orbit, ut, out var r, out var v);
                    double rBurn = r.magnitude;
                    double rOther = bodyRadius + value * 1000;
                    if (rOther <= 0) return "That altitude is not possible";


                    double a = (rBurn + rOther) / 2;
                    double speed = Math.Sqrt(mu * (2 / rBurn - 1 / a));
                    Vector3d dv = v.normalized * speed - v;
                    string note = rOther < bodyRadius ? " (below the surface)" : "";
                    // Crossing the burn point is allowed: Ap and Pe simply swap names.
                    if (setPe && rOther > rBurn) note += " (above the burn point, so it becomes the Ap)";
                    if (!setPe && rOther < rBurn) note += " (below the burn point, so it becomes the Pe)";
                    plan = Make(ut, r, v, dv, $"Set {(setPe ? "Pe" : "Ap")} to {value:N1} km{note}: {dv.magnitude:N1} m/s");
                    return null;
                }

                case Op.InclinationAN:
                case Op.InclinationDN:
                {
                    string poleError = PoleCheck(orbit, t0);
                    if (poleError != null) return poleError;

                    Vector3d pole = new Vector3d(0, 0, 1);
                    State(orbit, t0, out var r0, out var v0);
                    Vector3d planeBefore = Vector3d.Cross(r0, v0).normalized;

                    bool ascending = op == Op.InclinationAN;
                    if (!FindCrossing(orbit, t0, pole, ascending, out double ut)) return "This orbit never crosses the equator";
                    State(orbit, ut, out var r, out var v);

                    // The wanted plane shares the line of nodes (the burn point) with the current plane.
                    Vector3d line = r.normalized;
                    Vector3d side = Vector3d.Cross(line, pole).normalized;
                    double s = Vector3d.Dot(planeBefore, side) >= 0 ? 1 : -1;
                    double x = value * Math.PI / 180;
                    Vector3d planeWanted = pole * Math.Cos(x) + side * (s * Math.Sin(x));

                    string error = PlaneBurn(ut, r, v, planeBefore, planeWanted, $"Set inclination to {value:N2}° at {(ascending ? "AN" : "DN")}", out plan);
                    return error;
                }

                case Op.MatchPlanesAN:
                case Op.MatchPlanesDN:
                {
                    if (target == null) return "Select a target first";
                    if (target.referenceBody.bodyName != orbit.referenceBody.bodyName) return "The target orbits a different body";

                    State(orbit, t0, out var r0, out var v0);
                    Vector3d planeBefore = Vector3d.Cross(r0, v0).normalized;
                    State(target, t0, out var rt, out var vt);
                    Vector3d planeWanted = Vector3d.Cross(rt, vt).normalized;

                    bool ascending = op == Op.MatchPlanesAN;
                    if (!FindCrossing(orbit, t0, planeWanted, ascending, out double ut)) return "The orbits are in the same plane";
                    State(orbit, ut, out var r, out var v);

                    return PlaneBurn(ut, r, v, planeBefore, planeWanted, $"Match planes at {(ascending ? "AN" : "DN")}", out plan);
                }
            }

            return "Unknown operation";
        }

        // Turns the velocity at the burn point so that the orbit plane changes from planeBefore to planeWanted.
        // The burn point lies on the line where the planes meet, so the rotation axis is the position vector.
        private static string PlaneBurn(double ut, Vector3d r, Vector3d v, Vector3d planeBefore, Vector3d planeWanted, string name, out PlannedBurn plan)
        {
            plan = null;
            Vector3d axis = r.normalized;
            double angle = Math.Atan2(Vector3d.Dot(axis, Vector3d.Cross(planeBefore, planeWanted)), Vector3d.Dot(planeBefore, planeWanted));
            if (Math.Abs(angle) < 1e-4) return "The orbit is already in that plane";

            // Rodrigues rotation of the velocity about the axis.
            double c = Math.Cos(angle), s = Math.Sin(angle);
            Vector3d rotated = v * c + Vector3d.Cross(axis, v) * s + axis * (Vector3d.Dot(axis, v) * (1 - c));
            Vector3d dv = rotated - v;

            plan = Make(ut, r, v, dv, $"{name}: {dv.magnitude:N1} m/s");
            plan.HasPlane = true;
            plan.PlaneBefore = planeBefore;
            plan.PlaneWanted = planeWanted;
            return null;
        }

        // A world-frame delta-v at the burn point, converted to node coordinates (radial, normal, prograde).
        internal static PlannedBurn Make(double ut, Vector3d r, Vector3d v, Vector3d dv, string text)
        {
            Vector3d prograde = v.normalized;
            Vector3d normal = Vector3d.Cross(r, v).normalized;
            Vector3d radial = Vector3d.Cross(prograde, normal);
            return new PlannedBurn
            {
                R = r,
                V = v + dv,
                UT = ut,
                Burn = new Vector3d(Vector3d.Dot(dv, radial), NormalSign * Vector3d.Dot(dv, normal), Vector3d.Dot(dv, prograde)),
                Text = text
            };
        }

        // Checks that the frame's Z axis is the body's pole by comparing our inclination with the game's.
        private static string PoleCheck(IKeplerPatch orbit, double ut)
        {
            State(orbit, ut, out var r, out var v);
            Vector3d normal = Vector3d.Cross(r, v).normalized;
            double ours = Math.Acos(Math.Max(-1, Math.Min(1, normal.z))) * 180 / Math.PI;
            if (Math.Abs(ours - orbit.inclination) > PoleToleranceDeg)
                return $"Frame check failed: inclination {ours:N2}° here, {orbit.inclination:N2}° in the game";
            return null;
        }

        private static void State(IKeplerPatch orbit, double ut, out Vector3d r, out Vector3d v)
        {
            r = orbit.GetRelativePositionAtUTZup(ut);
            v = orbit.GetOrbitalVelocityAtUTZup(ut);
        }

        // The time of the next apoapsis (max) or periapsis (min) at or after startUT, found by sampling one period.
        public static double FindExtreme(IKeplerPatch orbit, double startUT, bool max)
        {
            double period = orbit.period;
            const int samples = 240;

            double Value(double t)
            {
                double radius = orbit.GetRelativePositionAtUTZup(t).magnitude;
                return max ? -radius : radius; // always minimize
            }

            int best = 0;
            double bestValue = double.MaxValue;
            for (int i = 0; i < samples; i++)
            {
                double value = Value(startUT + period * i / samples);
                if (value < bestValue) { bestValue = value; best = i; }
            }

            // Golden-section search between the neighbours of the best sample.
            double lo = startUT + period * (best - 1) / samples;
            double hi = startUT + period * (best + 1) / samples;
            const double phi = 0.6180339887498949;
            double x1 = hi - phi * (hi - lo), x2 = lo + phi * (hi - lo);
            double f1 = Value(x1), f2 = Value(x2);
            for (int i = 0; i < 60; i++)
            {
                if (f1 < f2) { hi = x2; x2 = x1; f2 = f1; x1 = hi - phi * (hi - lo); f1 = Value(x1); }
                else { lo = x1; x1 = x2; f1 = f2; x2 = lo + phi * (hi - lo); f2 = Value(x2); }
            }

            double ut = (lo + hi) / 2;
            if (ut < startUT) ut += period;
            return ut;
        }

        // The time of the next crossing of the plane through the body's centre with the given normal, at or after startUT.
        // ascending: crossing from below the plane (negative side) to above it.
        public static bool FindCrossing(IKeplerPatch orbit, double startUT, Vector3d planeNormal, bool ascending, out double ut)
        {
            ut = 0;
            double period = orbit.period;
            const int samples = 360;

            double Side(double t) => Vector3d.Dot(orbit.GetRelativePositionAtUTZup(t), planeNormal);

            double prevT = startUT;
            double prevSide = Side(prevT);
            for (int i = 1; i <= samples; i++)
            {
                double t = startUT + period * i / samples;
                double side = Side(t);
                bool crossed = ascending ? (prevSide < 0 && side >= 0) : (prevSide > 0 && side <= 0);
                if (crossed)
                {
                    double lo = prevT, hi = t;
                    bool loNegative = prevSide < 0;
                    for (int k = 0; k < 50; k++)
                    {
                        double mid = (lo + hi) / 2;
                        if ((Side(mid) < 0) == loNegative) lo = mid; else hi = mid;
                    }
                    ut = (lo + hi) / 2;
                    return true;
                }
                prevT = t;
                prevSide = side;
            }
            return false;
        }
    }
}
