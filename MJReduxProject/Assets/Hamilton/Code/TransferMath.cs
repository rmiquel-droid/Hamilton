using System;

namespace Hamilton
{
    // Math for leaving one sphere of influence for another: when to go, the burn that leaves, and the aim point
    // at arrival. No game objects, so it can be run outside Unity. All frames are non-rotating with Z along the pole,
    // and all bodies are assumed to share those axes.
    internal static class TransferMath
    {
        // Position and velocity at a time, relative to the body orbited.
        public delegate void State(double ut, out Vector3d r, out Vector3d v);

        // Moves a two-body state by dt seconds, for any conic (universal variables).
        public static void Propagate(Vector3d r0, Vector3d v0, double mu, double dt, out Vector3d r, out Vector3d v)
        {
            double r0m = r0.magnitude, rv = Vector3d.Dot(r0, v0) / Math.Sqrt(mu);
            double alpha = 2 / r0m - Vector3d.Dot(v0, v0) / mu;   // 1 / semi-major axis
            double target = Math.Sqrt(mu) * dt;

            // Time grows steadily with x, so bracket and bisect: slower than Newton but it cannot run away.
            double Time(double x)
            {
                Stumpff(alpha * x * x, out double c, out double s);
                double t = rv * x * x * c + (1 - alpha * r0m) * x * x * x * s + r0m * x;
                return double.IsNaN(t) || double.IsInfinity(t) ? (x > 0 ? double.MaxValue : -double.MaxValue) : t;
            }
            double step = Math.Max(1, Math.Abs(target) / r0m), low = 0, high = 0;
            if (dt > 0) { while (Time(step) < target) step *= 2; high = step; }
            else { while (Time(-step) > target) step *= 2; low = -step; }
            for (int i = 0; i < 100; i++)
            {
                double mid = (low + high) / 2;
                if (Time(mid) < target) low = mid; else high = mid;
            }

            double chi = (low + high) / 2;
            Stumpff(alpha * chi * chi, out double c2, out double c3);
            double f = 1 - chi * chi / r0m * c2;
            double g = dt - chi * chi * chi * c3 / Math.Sqrt(mu);
            r = r0 * f + v0 * g;
            double rm = r.magnitude;
            double fd = Math.Sqrt(mu) / (rm * r0m) * chi * (alpha * chi * chi * c3 - 1);
            double gd = 1 - chi * chi / rm * c2;
            v = r0 * fd + v0 * gd;
        }

        // The velocities that carry r1 to r2 in tof seconds, going the same way round as `normal`, less than once round.
        public static bool Lambert(Vector3d r1, Vector3d r2, double tof, double mu, Vector3d normal,
            out Vector3d v1, out Vector3d v2)
        {
            v1 = v2 = new Vector3d(0, 0, 0);
            double m1 = r1.magnitude, m2 = r2.magnitude;
            double cos = Math.Max(-1, Math.Min(1, Vector3d.Dot(r1, r2) / (m1 * m2)));
            double sin = Math.Sqrt(1 - cos * cos) * (Vector3d.Dot(Vector3d.Cross(r1, r2), normal) < 0 ? -1 : 1);
            if (1 - cos < 1e-9 || Math.Abs(sin) < 1e-6) return false;   // the plane of a half turn is undefined
            double a = sin * Math.Sqrt(m1 * m2 / (1 - cos));

            double low = -4 * Math.PI * Math.PI, high = 4 * Math.PI * Math.PI, y = 0;
            for (int i = 0; i < 80; i++)
            {
                double z = (low + high) / 2;
                Stumpff(z, out double c, out double s);
                y = m1 + m2 + a * (z * s - 1) / Math.Sqrt(c);
                if (y < 0) { low = z; continue; }
                double t = (Math.Pow(y / c, 1.5) * s + a * Math.Sqrt(y)) / Math.Sqrt(mu);
                if (t < tof) low = z; else high = z;
            }
            if (y <= 0) return false;
            double g = a * Math.Sqrt(y / mu);
            v1 = (r2 - r1 * (1 - y / m1)) * (1 / g);
            v2 = (r2 * (1 - y / m2) - r1) * (1 / g);
            return Math.Abs(low) < 4 * Math.PI * Math.PI - 1e-6 && Math.Abs(high) < 4 * Math.PI * Math.PI - 1e-6;
        }

        internal struct Window
        {
            public double Departure, Flight;   // UT of leaving, seconds under way
            public double Cost;                // ejection plus capture, m/s
            public Vector3d Excess;            // velocity wanted relative to the origin on leaving
        }

        // The first departure date that is nearly as cheap as the best one in the coming synodic period.
        public static bool FindWindow(State origin, State destination, double muSun, double now,
            double originMu, double parkRadius, double destinationMu, double arriveRadius, out Window window)
        {
            origin(now, out var r1, out var v1);
            destination(now, out var r2, out var v2);
            double a1 = 1 / (2 / r1.magnitude - Vector3d.Dot(v1, v1) / muSun);
            double a2 = 1 / (2 / r2.magnitude - Vector3d.Dot(v2, v2) / muSun);
            double p1 = 2 * Math.PI * Math.Sqrt(a1 * a1 * a1 / muSun), p2 = 2 * Math.PI * Math.Sqrt(a2 * a2 * a2 / muSun);
            double synodic = 1 / Math.Max(1e-12, Math.Abs(1 / p1 - 1 / p2));
            double hohmann = Math.PI * Math.Sqrt(Math.Pow((a1 + a2) / 2, 3) / muSun);

            double Burn(double excess, double mu, double radius) =>
                Math.Sqrt(excess * excess + 2 * mu / radius) - Math.Sqrt(mu / radius);

            Window Try(double departure, double flight)
            {
                var found = new Window { Departure = departure, Flight = flight, Cost = double.MaxValue };
                origin(departure, out var from, out var moving);
                destination(departure + flight, out var to, out var arriving);
                // Near half a turn the slightest tilt of the target swings the whole transfer plane: keep clear of it.
                if (Vector3d.Dot(from.normalized, to.normalized) < -0.985) return found;   // within 10 degrees
                if (!Lambert(from, to, flight, muSun, Vector3d.Cross(from, moving), out var leave, out var reach)) return found;
                found.Excess = leave - moving;
                found.Cost = Burn(found.Excess.magnitude, originMu, parkRadius)
                    + Burn((reach - arriving).magnitude, destinationMu, arriveRadius);
                return found;
            }

            const int dates = 240, flights = 48;
            double dateStep = synodic * 1.15 / dates, flightStep = hohmann * 0.8 / flights;
            var best = new Window[dates + 1];
            double cheapest = double.MaxValue;
            for (int i = 0; i <= dates; i++)
            {
                best[i].Cost = double.MaxValue;
                for (int j = 0; j <= flights; j++)
                {
                    var tried = Try(now + 600 + i * dateStep, hohmann * 0.6 + j * flightStep);
                    if (tried.Cost < best[i].Cost) best[i] = tried;
                }
                cheapest = Math.Min(cheapest, best[i].Cost);
            }

            window = default;
            if (cheapest == double.MaxValue) return false;
            for (int i = 0; i <= dates; i++)
            {
                bool minimum = (i == 0 || best[i].Cost <= best[i - 1].Cost) && (i == dates || best[i].Cost <= best[i + 1].Cost);
                if (!minimum || best[i].Cost > 1.1 * cheapest) continue;
                window = best[i];
                double d = dateStep, f = flightStep;
                while (d > 60)
                {
                    bool better = false;
                    foreach (var tried in new[] {
                        Try(Math.Max(now + 600, window.Departure + d), window.Flight), Try(Math.Max(now + 600, window.Departure - d), window.Flight),
                        Try(window.Departure, window.Flight + f), Try(window.Departure, window.Flight - f) })
                        if (tried.Cost < window.Cost) { window = tried; better = true; }
                    if (!better) { d /= 2; f /= 2; }
                }
                return true;
            }
            return false;
        }

        // Velocity at r (relative to the body) on the hyperbola that ends up moving with `excess` (Battin).
        public static bool EscapeVelocity(Vector3d r, Vector3d excess, double mu, out Vector3d velocity)
        {
            velocity = excess;
            double radius = r.magnitude, speed = excess.magnitude;
            Vector3d out_ = excess.normalized, up = r.normalized;
            double cos = Vector3d.Dot(out_, up);
            if (1 + cos < 1e-3) return false;
            double d = Math.Sqrt(mu / (radius * (1 + cos)) + speed * speed / 4);
            velocity = out_ * (d + speed / 2) + up * (d - speed / 2);
            return true;
        }

        internal struct Ejection
        {
            public double UT;           // of an instant burn
            public Vector3d R, V, Dv;   // state before the burn, and the burn
            public double ExitUT;       // when the sphere of influence is left
            public Vector3d Excess;     // the aim that gives the wanted velocity at the exit
        }

        // Change needed in the aim: wanted minus actual velocity relative to the body, at the sphere of influence exit.
        public delegate Vector3d Shortfall(Vector3d r, Vector3d v, double exitUT);

        // The cheapest burn from the parking orbit around `around` that leaves as wanted. The aim starts as `excess` and
        // is corrected for what the body's own gravity and the sphere's size do to it.
        public static bool FindEjection(State parking, double mu, double sphere, double lowest, double around, double span,
            double earliest, Vector3d excess, Shortfall shortfall, out Ejection ejection)
        {
            ejection = default;
            for (int pass = 0; pass < 12; pass++)
            {
                double Cost(double t)
                {
                    parking(t, out var r, out var v);
                    if (!EscapeVelocity(r, excess, mu, out var wanted)) return 1e12;
                    // Heading down first would hit the air or the ground.
                    if (Vector3d.Dot(r, wanted) < 0 && Periapsis(r, wanted, mu) < lowest) return 1e12;
                    return (wanted - v).magnitude;
                }

                double from = Math.Max(earliest, around - span / 2);
                double best = Smallest(from, from + span, 180, Cost, out double ut);
                if (best >= 1e11) return false;

                parking(ut, out var at, out var moving);
                EscapeVelocity(at, excess, mu, out var burnt);
                double exit = TimeToRadius(at, burnt, mu, sphere);
                if (exit <= 0) return false;
                Propagate(at, burnt, mu, exit, out var exitR, out var exitV);
                ejection = new Ejection { UT = ut, R = at, V = moving, Dv = burnt - moving, ExitUT = ut + exit, Excess = excess };

                Vector3d change = shortfall(exitR, exitV, ut + exit);
                if (change.magnitude < 0.02) return true;
                excess += change;
            }
            return true;
        }

        public static double Periapsis(Vector3d r, Vector3d v, double mu)
        {
            Vector3d h = Vector3d.Cross(r, v);
            double p = Vector3d.Dot(h, h) / mu;
            return p / (1 + Eccentricity(r, v, mu).magnitude);
        }

        private static Vector3d Eccentricity(Vector3d r, Vector3d v, double mu) =>
            Vector3d.Cross(v, Vector3d.Cross(r, v)) * (1 / mu) - r.normalized;

        // Where a state on a hyperbola would pass the body without its gravity, measured in the plane across the incoming
        // direction, and where that point must be to get periapsis radius `periapsis`.
        public static bool AimPoint(Vector3d r, Vector3d v, double mu, double periapsis, bool retrograde,
            out Vector3d got, out Vector3d wanted)
        {
            got = wanted = r;
            double energy = Vector3d.Dot(v, v) - 2 * mu / r.magnitude;
            Vector3d h = Vector3d.Cross(r, v), e = Eccentricity(r, v, mu);
            double ecc = e.magnitude;
            if (energy <= 0 || ecc <= 1) return false;
            double speed = Math.Sqrt(energy);
            Vector3d p = e.normalized, q = Vector3d.Cross(h.normalized, p);
            Vector3d incoming = (p + q * Math.Sqrt(ecc * ecc - 1)) * (1 / ecc);
            got = Vector3d.Cross(incoming, h.normalized) * (h.magnitude / speed);
            wanted = WantedAim(incoming * speed, mu, periapsis, retrograde);
            return true;
        }

        // The same target point for an approach velocity: prograde passes so that the orbit turns with the pole.
        public static Vector3d WantedAim(Vector3d approach, double mu, double periapsis, bool retrograde)
        {
            double speed = approach.magnitude;
            double size = periapsis * Math.Sqrt(1 + 2 * mu / (periapsis * speed * speed));
            Vector3d side = Vector3d.Cross(approach.normalized, new Vector3d(0, 0, 1)).normalized;
            return side * (retrograde ? -size : size);
        }

        // Velocity, relative to the planet, at distance r from it that falls to periapsis radius `periapsis`: the top
        // of the ellipse, going round in the moon's direction.
        public static Vector3d ReturnVelocity(Vector3d r, Vector3d moonNormal, double mu, double periapsis)
        {
            double radius = r.magnitude;
            double speed = Math.Sqrt(2 * mu * periapsis / (radius * (radius + periapsis)));
            return Vector3d.Cross(moonNormal, r).normalized * speed;
        }

        // Seconds until an outgoing path is `radius` from the body, or -1.
        public static double TimeToRadius(Vector3d r, Vector3d v, double mu, double radius)
        {
            double high = 60;
            Vector3d at, moving;
            for (int i = 0; ; i++)
            {
                if (i > 30) return -1;
                Propagate(r, v, mu, high, out at, out moving);
                if (at.magnitude >= radius) break;
                high *= 2;
            }
            double low = 0;
            while (high - low > 0.5)
            {
                double mid = (low + high) / 2;
                Propagate(r, v, mu, mid, out at, out moving);
                if (at.magnitude >= radius) high = mid; else low = mid;
            }
            return high;
        }

        // Smallest value of a function: even samples, then a golden section search around the best one.
        public static double Smallest(double from, double to, int samples, Func<double, double> value, out double where)
        {
            double step = (to - from) / samples, best = double.MaxValue;
            where = from;
            for (int i = 0; i <= samples; i++)
            {
                double x = value(from + i * step);
                if (x < best) { best = x; where = from + i * step; }
            }
            double low = Math.Max(from, where - step), high = Math.Min(to, where + step);
            const double ratio = 0.6180339887498949;
            for (int i = 0; i < 40; i++)
            {
                double a = high - (high - low) * ratio, b = low + (high - low) * ratio;
                if (value(a) < value(b)) high = b; else low = a;
            }
            double refined = value((low + high) / 2);
            if (refined < best) { best = refined; where = (low + high) / 2; }
            return best;
        }

        // One damped least-squares step for three unknowns. The damping follows the size of the slopes, so it also
        // works with a single error value, where the plain equations are singular.
        public static Vector3d Step(double[][] slope, double[] error, double damping)
        {
            var m = new double[3, 4];
            for (int a = 0; a < 3; a++)
                for (int j = 0; j < error.Length; j++)
                {
                    for (int b = 0; b < 3; b++) m[a, b] += slope[a][j] * slope[b][j];
                    m[a, 3] -= slope[a][j] * error[j];
                }
            double trace = m[0, 0] + m[1, 1] + m[2, 2];
            if (trace <= 0) return new Vector3d(0, 0, 0);
            for (int a = 0; a < 3; a++) m[a, a] += damping * trace;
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

        private static void Stumpff(double z, out double c, out double s)
        {
            if (z > 1e-6)
            {
                double q = Math.Sqrt(z);
                c = (1 - Math.Cos(q)) / z;
                s = (q - Math.Sin(q)) / (q * q * q);
            }
            else if (z < -1e-6)
            {
                double q = Math.Sqrt(-z);
                c = (Math.Cosh(q) - 1) / -z;
                s = (Math.Sinh(q) - q) / (q * q * q);
            }
            else
            {
                c = 0.5 - z / 24;
                s = 1.0 / 6 - z / 120;
            }
        }
    }
}
