using System;
using KSP.Sim;
using KSP.Sim.impl;

namespace Hamilton
{
    // Positions on a body, in the orbit's Zup frame (Z is the pole).
    internal static class Ground
    {
        public static double Spin(CelestialBodyComponent body) =>
            body.rotationPeriod > 0 ? 2 * Math.PI / body.rotationPeriod : 0;

        // A latitude and longitude at sea level, as the body lies now.
        public static Vector3d SeaPoint(CelestialBodyComponent body, double latitude, double longitude)
        {
            var position = new Position(body.transform.bodyFrame, body.GetRelSurfacePosition(latitude, longitude, 0));
            Vector3d local = body.SimulationObject.transform.celestialFrame.ToLocalPosition(position);
            return new Vector3d(local.x, local.z, local.y);
        }

        // The same, on the terrain.
        public static Vector3d Point(CelestialBodyComponent body, double latitude, double longitude)
        {
            Vector3d sea = SeaPoint(body, latitude, longitude);
            return sea.normalized * (sea.magnitude - Height(body, sea, 0, Spin(body)));
        }

        // Height above the terrain at a position `seconds` from now. The position is turned back with the body's
        // rotation, because the terrain can only be looked up as it lies now.
        public static double Height(CelestialBodyComponent body, Vector3d r, double seconds, double spin)
        {
            Vector3d p = LandingMath.Turn(r, -spin * seconds);
            // Zup to the game's Y-up frame (as K2-D2 does): swap Y and Z.
            var position = new Position(body.SimulationObject.transform.celestialFrame, new Vector3d(p.x, p.z, p.y));
            body.GetAltitudeFromTerrain(position, out double height, out double _);
            return height;
        }
    }

    // The last part of a landing, shared by both landing pilots.
    internal class Descent
    {
        private const double MaxTiltDeg = 20;     // lean while coming straight down
        private const double DriftTiltDeg = 45;   // lean while stopping the sideways drift
        private const double DriftSpeed = 1;      // m/s sideways that counts as drifting
        private const double DriftFloor = 30;     // m above ground under which the descent no longer waits for the drift
        private const double AimDeg = 30;         // no thrust while pointing further off than this
        private const double MoveRange = 3000;    // m from the target the final sideways move covers
        private const double HoverHeight = 200;   // m above ground while moving over
        private const double MoveSpeed = 12;      // m/s at most while moving over
        private const double LookAhead = 400;     // m of ground checked in the direction of travel

        private readonly double _touchSpeed;
        private readonly Action<string> _log;
        private double _nextLogUT;
        private double _full, _fullUT;            // the last thrust reading that was not zero
        public string Last = "";                  // speeds in the last frame, for the landing report

        public Descent(double touchSpeed, Action<string> log)
        {
            _touchSpeed = touchSpeed;
            _log = log;
        }

        // The game's engine list can read empty for a moment. Giving up then would leave the ship falling with the
        // engine off, so zero only counts after it has lasted a few seconds.
        public double Thrust(VesselComponent vessel)
        {
            double full = VesselControl.FullAcceleration(vessel);
            if (full > 0) { _full = full; _fullUT = VesselControl.UT; return full; }
            if (VesselControl.UT - _fullUT > 3) return 0;
            _log($"thrust read as zero at {vessel.AltitudeFromTerrain:N0} m, using the last value");
            return _full;
        }

        // First stops the sideways drift (flying over to the target, if it is close enough) while barely descending,
        // then comes straight down, slower near the ground. With parachutes carrying the craft the engine only adds
        // what is missing, so it has no minimum thrust. Returns the status text.
        public string Update(VesselComponent vessel, Vector3d r, Vector3d surface, double mu, double spin, double altitude,
            double full, Vector3d? target, bool chutes)
        {
            Vector3d up = r.normalized;
            double g = mu / (r.magnitude * r.magnitude);
            double falling = -Vector3d.Dot(surface, up);
            Vector3d sideways = surface + up * falling;

            // The sideways speed wanted: toward the target, slower as it gets near.
            Vector3d wantedSideways = up * 0;
            double distance = 0;
            if (target.HasValue)
            {
                Vector3d to = target.Value - r;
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
                    clear = Math.Min(clear, Ground.Height(vessel.mainBody, r + ahead * d, 0, spin));
                if (clear < HoverHeight / 2) wantedSideways = up * 0; // stop and climb first
            }

            Vector3d slip = sideways - wantedSideways;
            bool moving = distance > 10 && altitude > DriftFloor;
            bool drifting = moving || (!chutes && slip.magnitude > DriftSpeed && altitude > DriftFloor);

            // No faster than half the spare thrust can stop in the height left.
            double wanted = Math.Min(Math.Min(20, altitude / 8), Math.Sqrt(Math.Max(0, full - g) * Math.Max(0, altitude)));
            if (moving) wanted = Math.Max(-15, Math.Min(10, (clear - HoverHeight) / 8));
            else wanted = drifting ? Math.Min(wanted, 1) : Math.Max(_touchSpeed, wanted);
            double vertical = Math.Max((chutes ? 0 : drifting ? 0.6 : 0.2) * g, g + (falling - wanted));
            Vector3d push = slip * -0.5;
            double limit = vertical * Math.Tan((drifting ? DriftTiltDeg : MaxTiltDeg) * Math.PI / 180);
            if (push.magnitude > limit) push = push.normalized * limit;
            Vector3d thrust = up * vertical + push;

            double off = Attitude.PointZup(vessel, vertical > 0 ? thrust : up);
            double throttle = off >= 0 && off < AimDeg ? Math.Min(1, thrust.magnitude / full) : 0;
            VesselControl.SetThrottle((float)throttle);
            VesselControl.SlowWarp(0, 0);
            Last = $"falling {falling:N1} m/s, sideways {sideways.magnitude:N1} m/s";
            if (VesselControl.UT >= _nextLogUT)
            {
                _nextLogUT = VesselControl.UT + 3;
                _log($"descent: height {altitude:N0} m (ahead {clear:N0} m), {Last}, target {distance:N0} m away, throttle {throttle:N2}, nose {off:N0}° off");
            }
            return moving ? $"Moving over: {Fmt.Dist(distance)} to go, {Fmt.Dist(altitude)} up"
                : drifting ? $"Stopping drift: {Fmt.Dist(altitude)}, {sideways.magnitude:N1} m/s sideways"
                : $"Touching down: {Fmt.Dist(altitude)}, {falling:N1} m/s";
        }
    }
}
