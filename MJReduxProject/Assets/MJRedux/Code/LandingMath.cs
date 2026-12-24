using System;

namespace MJRedux
{
    // "What happens if the engine brakes from here on?" Plain math with no game objects, so it can be run
    // outside Unity. Body-centred, non-rotating frame with Z along the pole.
    internal static class LandingMath
    {
        public const double Gate = 200; // m above the ground where the braking is meant to end

        // Velocity relative to the turning ground.
        public static Vector3d SurfaceVelocity(Vector3d r, Vector3d v, double spin) =>
            v - Vector3d.Cross(new Vector3d(0, 0, spin), r);

        // Lowest height above the ground on the way to a standstill, thrusting against the surface velocity
        // with a constant acceleration. height(position, seconds from now) is the height above the terrain.
        public static double Clearance(Vector3d r, Vector3d v, double mu, double spin, double accel,
            Func<Vector3d, double, double> height)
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
                if (lowest < -500) return lowest;
            }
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

        private static Vector3d Acceleration(Vector3d r, Vector3d v, double mu, double spin, double accel)
        {
            double radius = r.magnitude;
            Vector3d a = r * (-mu / (radius * radius * radius));
            Vector3d surface = SurfaceVelocity(r, v, spin);
            if (surface.magnitude > 1e-6) a -= surface.normalized * accel;
            return a;
        }
    }
}
