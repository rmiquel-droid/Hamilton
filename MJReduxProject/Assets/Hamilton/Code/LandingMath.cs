using System;

namespace Hamilton
{
    // "What happens if the engine brakes from here on?" and where that puts the ship. Plain math with no game
    // objects, so it can be run outside Unity. Body-centred, non-rotating frame with Z along the pole.
    // A height function takes a position and the seconds from now, and returns the height above the terrain.
    internal static class LandingMath
    {
        public const double Gate = 200; // m above the ground where the braking is meant to end

        // Velocity relative to the turning ground.
        public static Vector3d SurfaceVelocity(Vector3d r, Vector3d v, double spin) =>
            v - Vector3d.Cross(new Vector3d(0, 0, spin), r);

        // Turns a position about the pole; a positive angle goes the way the body turns.
        public static Vector3d Turn(Vector3d p, double angle)
        {
            double cos = Math.Cos(angle), sin = Math.Sin(angle);
            return new Vector3d(p.x * cos - p.y * sin, p.x * sin + p.y * cos, p.z);
        }

        // Metres along the ground between two directions from the body centre, at the distance of the second.
        public static double GroundDistance(Vector3d a, Vector3d b) =>
            Math.Atan2(Vector3d.Cross(a, b).magnitude, Vector3d.Dot(a, b)) * b.magnitude;

        // Lowest height above the ground on the way to a standstill, thrusting against the surface velocity
        // with a constant acceleration.
        public static double Clearance(Vector3d r, Vector3d v, double mu, double spin, double accel,
            Func<Vector3d, double, double> height) => Brake(r, v, mu, spin, accel, height, out _, out _);

        // The same, also giving where and after how long the standstill is reached.
        public static double Brake(Vector3d r, Vector3d v, double mu, double spin, double accel,
            Func<Vector3d, double, double> height, out Vector3d end, out double seconds)
        {
            double t = 0, lowest = height(r, 0);
            for (int i = 1; i <= 2000; i++)
            {
                double speed = SurfaceVelocity(r, v, spin).magnitude;
                double g = mu / (r.magnitude * r.magnitude);
                double dt = Math.Max(0.05, Math.Min(1, speed / Math.Max(accel, 0.1) / 100));
                if (speed <= (accel + g) * dt) break;

                // midpoint step
                Vector3d rm = r + v * (dt / 2);
                Vector3d vm = v + Acceleration(r, v, mu, spin, accel) * (dt / 2);
                r += vm * dt;
                v += Acceleration(rm, vm, mu, spin, accel) * dt;
                t += dt;

                // Terrain lookups cost something: every fifth step is close enough.
                if (i % 5 != 0) continue;
                lowest = Math.Min(lowest, height(r, t));
                if (lowest < -500) break;
            }
            end = r;
            seconds = t;
            return Math.Min(lowest, height(r, t));
        }

        // The smallest share of full thrust that still keeps the path above the gate, or 1 if none does.
        public static double Throttle(Vector3d r, Vector3d v, double mu, double spin, double fullAccel,
            Func<Vector3d, double, double> height)
        {
            double low = 0, high = 1;
            for (int i = 0; i < 10; i++)
            {
                double mid = (low + high) / 2;
                if (Clearance(r, v, mu, spin, mid * fullAccel, height) >= Gate) high = mid;
                else low = mid;
            }
            return high;
        }

        // Moves a state forward with the engine off (fourth order Runge-Kutta).
        public static void Coast(ref Vector3d r, ref Vector3d v, double mu, double duration)
        {
            while (duration > 1e-9)
            {
                double radius = r.magnitude;
                double dt = Math.Min(duration, 0.01 * Math.Sqrt(radius * radius * radius / mu));
                Vector3d a1 = Gravity(r, mu);
                Vector3d v2 = v + a1 * (dt / 2), a2 = Gravity(r + v * (dt / 2), mu);
                Vector3d v3 = v + a2 * (dt / 2), a3 = Gravity(r + v2 * (dt / 2), mu);
                Vector3d v4 = v + a3 * dt, a4 = Gravity(r + v3 * dt, mu);
                r += (v + v2 * 2 + v3 * 2 + v4) * (dt / 6);
                v += (a1 + a2 * 2 + a3 * 2 + a4) * (dt / 6);
                duration -= dt;
            }
        }

        // Where the ship stops if it coasts from this state and brakes when due, as a position on the body as it
        // lies now. `start` is how many seconds from now the state is. False if the path does not come down.
        public static bool Touch(Vector3d r, Vector3d v, double start, double mu, double spin, double accel,
            Func<Vector3d, double, double> height, out Vector3d point, double step = 20)
        {
            Vector3d end = r;
            double seconds = 0;

            bool Due(Vector3d at, Vector3d velocity, double when)
            {
                // Far above anything the braking could need: skip the simulation.
                double g = mu / (at.magnitude * at.magnitude);
                double s = SurfaceVelocity(at, velocity, spin).magnitude;
                if (height(at, when) > 3000 + Gate + s * s / (2 * Math.Max(0.1, accel - g))) return false;
                return Brake(at, velocity, mu, spin, accel, (p, x) => height(p, when + x), out end, out seconds) <= Gate;
            }

            double t = start;
            point = r;
            if (!Due(r, v, t))
            {
                while (true)
                {
                    if (t - start > 20000) return false;
                    Vector3d nr = r, nv = v;
                    Coast(ref nr, ref nv, mu, step);
                    if (Due(nr, nv, t + step)) break;
                    r = nr; v = nv; t += step;
                }
                for (double half = step / 2; half > 0.3; half /= 2)
                {
                    Vector3d nr = r, nv = v;
                    Coast(ref nr, ref nv, mu, half);
                    if (!Due(nr, nv, t + half)) { r = nr; v = nv; t += half; }
                }
                Coast(ref r, ref v, mu, 0.3);
                t += 0.3;
                Due(r, v, t); // leaves the stop from the chosen moment in end and seconds
            }
            point = Turn(end, -spin * (t + seconds));
            return true;
        }

        // The small burn (along and across the motion) that moves the stop point onto the target. Returns the miss
        // left over in metres, or infinity if the path does not come down.
        public static double Correction(Vector3d r, Vector3d v, double mu, double spin, double accel,
            Func<Vector3d, double, double> height, Vector3d target, out Vector3d dv)
        {
            Vector3d prograde = v.normalized;
            Vector3d normal = Vector3d.Cross(r, v).normalized;
            Vector3d up = target.normalized;
            Vector3d a1 = Vector3d.Cross(up, new Vector3d(0, 0, 1)).normalized;
            Vector3d a2 = Vector3d.Cross(up, a1);

            bool Miss(double p, double n, out double x, out double y, out double metres)
            {
                x = y = 0;
                metres = double.PositiveInfinity;
                if (!Touch(r, v + prograde * p + normal * n, 0, mu, spin, accel, height, out var point, 3)) return false;
                Vector3d off = point.normalized * target.magnitude - target;
                x = Vector3d.Dot(off, a1);
                y = Vector3d.Dot(off, a2);
                metres = GroundDistance(point, target);
                return true;
            }

            dv = prograde * 0;
            double dp = 0, dn = 0;
            if (!Miss(0, 0, out double ex, out double ey, out double best)) return best;
            double bestP = 0, bestN = 0;
            for (int i = 0; i < 5 && best > 100; i++)
            {
                const double probe = 0.5;
                if (!Miss(dp + probe, dn, out double px, out double py, out _)) break;
                if (!Miss(dp, dn + probe, out double qx, out double qy, out _)) break;
                double j11 = (px - ex) / probe, j21 = (py - ey) / probe, j12 = (qx - ex) / probe, j22 = (qy - ey) / probe;
                double det = j11 * j22 - j12 * j21;
                if (Math.Abs(det) < 1e-6) break;
                double stepP = -(j22 * ex - j12 * ey) / det, stepN = -(j11 * ey - j21 * ex) / det;
                double scale = Math.Min(1, 20 / Math.Max(1e-9, Math.Sqrt(stepP * stepP + stepN * stepN)));
                dp += stepP * scale;
                dn += stepN * scale;
                if (!Miss(dp, dn, out ex, out ey, out double metres)) break;
                if (metres < best) { best = metres; bestP = dp; bestN = dn; }
            }
            dv = prograde * bestP + normal * bestN;
            return best;
        }

        // The burn, made `burn` seconds from now at position r, that turns the orbit plane so it passes over the
        // target one orbit later, when the body has turned further. target is a position as the body lies now.
        public static Vector3d PlaneBurn(Vector3d r, Vector3d v, double burn, double mu, double spin, Vector3d target)
        {
            double rate = Math.Sqrt(mu / Math.Pow(r.magnitude, 3));
            Vector3d up = r.normalized;
            Vector3d old = Vector3d.Cross(r, v).normalized;
            Vector3d normal = old;
            double arrival = burn + 2 * Math.PI / rate;
            for (int i = 0; i < 5; i++)
            {
                Vector3d there = Turn(target, spin * arrival).normalized;
                Vector3d n = Vector3d.Cross(up, there);
                if (n.magnitude < 0.05) break; // the target is straight ahead or behind: the plane is left as it is
                normal = n.normalized;
                if (Vector3d.Dot(normal, old) < 0) normal = normal * -1;
                double ahead = Math.Atan2(Vector3d.Dot(Vector3d.Cross(up, there), normal), Vector3d.Dot(up, there));
                if (ahead < 0) ahead += 2 * Math.PI;
                arrival = burn + (2 * Math.PI + ahead) / rate;
            }
            Vector3d vertical = up * Vector3d.Dot(v, up);
            return Vector3d.Cross(normal, up).normalized * (v - vertical).magnitude + vertical - v;
        }

        private static Vector3d Gravity(Vector3d r, double mu)
        {
            double radius = r.magnitude;
            return r * (-mu / (radius * radius * radius));
        }

        private static Vector3d Acceleration(Vector3d r, Vector3d v, double mu, double spin, double accel)
        {
            Vector3d a = Gravity(r, mu);
            Vector3d surface = SurfaceVelocity(r, v, spin);
            if (surface.magnitude > 1e-6) a -= surface.normalized * accel;
            return a;
        }
    }
}
