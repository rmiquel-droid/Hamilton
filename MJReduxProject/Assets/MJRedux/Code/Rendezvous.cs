using System;
using KSP.Sim;
using KSP.Sim.impl;

namespace MJRedux
{
    // The end of a rendezvous, flown without nodes: a planned velocity match relies on the game's burn-time estimate
    // and missed by tens of kilometres. Waits for the closest approach, then keeps steering toward a wanted relative
    // velocity, measured every frame: toward the target, slower as it gets near, and zero close by. Between burns it
    // predicts when the next one is due, warps up to it, and slows any warp so that the burn is not missed.
    internal class Rendezvous : Controller
    {
        private const double StopAt = 150;      // m from the target where the closing speed becomes zero
        private const double CloseSeconds = 40; // the closing speed covers the distance in about this long
        private const double MaxSpeed = 100;    // m/s closing speed at most
        private const double DoneSpeed = 0.1;   // m/s relative when finished; two orbits 150 m apart drift, so not 0
        private const double AimDeg = 5;        // no thrust while pointing further off than this
        private const double WarpMargin = 20;   // s before a burn at 1x, to turn the ship
        private const double GiveUp = 60;       // s of thrust without the error getting smaller

        private readonly Func<bool> _autoWarp;
        private VesselComponent _vessel;
        private double _brakeUT = double.NaN;
        private double _nextUT = double.NaN;    // when the next burn is expected
        private double _requestedUT = double.NaN, _warpEndUT = double.NaN, _burnEndUT;
        private bool _burning;
        private double _best = double.MaxValue, _bestUT;

        public Rendezvous(Func<bool> autoWarp) => _autoWarp = autoWarp;

        public override void Update()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { End("No active vessel"); return; }
            if (_vessel != null && vessel.GlobalId != _vessel.GlobalId) { End("The active vessel changed"); return; }
            _vessel = vessel;

            var target = TargetPlannerWindow.TargetOrbit(vessel);
            if (target == null || vessel.TargetObject.IsCelestialBody) { End("Select a vessel target first"); return; }
            if (target.referenceBody.bodyName != vessel.Orbit.referenceBody.bodyName) { End("The target orbits a different body"); return; }

            double now = VesselControl.UT;
            var orbit = vessel.Orbit;
            Vector3d change = Change(orbit, target, now, out double distance, out double speed, out double wantedSpeed);
            double accel = NodeExecutor.LastAccel > 0.1 ? NodeExecutor.LastAccel : 5;

            if (double.IsNaN(_brakeUT))
            {
                HohmannPlanner.Minimum(now, now + orbit.period, 720,
                    t => (orbit.GetRelativePositionAtUTZup(t) - target.GetRelativePositionAtUTZup(t)).magnitude, out double closest);
                double braking = (orbit.GetOrbitalVelocityAtUTZup(closest) - target.GetOrbitalVelocityAtUTZup(closest)).magnitude / accel;
                _brakeUT = closest - braking / 2 - 1;
                Log($"closest approach in {closest - now:N0} s, braking starts {_brakeUT - now:N0} s from now");
            }

            double error = change.magnitude;
            if (now < _brakeUT) _nextUT = _brakeUT;
            else
            {
                if (distance <= StopAt * 1.5 && speed < DoneSpeed)
                {
                    Log($"done: {Fmt.Dist(distance)} from the target, {speed:N2} m/s relative");
                    End($"At the target: {Fmt.Dist(distance)} away, {speed:N2} m/s");
                    return;
                }
                // Thrust starts on a clear error and stops once it is nearly gone, so it does not stutter.
                if (!_burning && error > StartError(wantedSpeed)) { _burning = true; _best = error; _bestUT = now; }
                else if (_burning && error < (wantedSpeed > 0 ? 0.2 : DoneSpeed / 2)) { _burning = false; _burnEndUT = now; _nextUT = double.NaN; }
            }

            if (!_burning)
            {
                VesselControl.SetThrottle(0);
                if (double.IsNaN(_nextUT) || (now >= _brakeUT && now > _nextUT + 2))
                {
                    _nextUT = NextBurn(orbit, target, now);
                    Log($"next burn expected in {_nextUT - now:N0} s, {Fmt.Dist(distance)} from the target");
                }
                double wait = _nextUT - now;
                Point(vessel, Change(orbit, target, Math.Max(now, _nextUT), out _, out _, out _));
                Warp(now, wait);
                Status = $"{Fmt.Dist(distance)}, {speed:N1} m/s: next burn in {Fmt.Time(Math.Max(0, wait))}";
                return;
            }

            Warp(now, 0);
            double off = Point(vessel, change);
            bool thrust = off >= 0 && off < AimDeg;
            VesselControl.SetThrottle(thrust ? (float)Math.Max(0.01, Math.Min(1, error / accel)) : 0);

            if (!thrust || error < _best - 0.02) { _best = Math.Min(_best, error); _bestUT = now; }
            else if (now - _bestUT > GiveUp) { End("No progress: stage or check the engine"); return; }

            Status = $"Approach: {Fmt.Dist(distance)}, {speed:N1} m/s";
        }

        // How far the relative velocity at a time is from the wanted one, as a vector.
        private static Vector3d Change(IKeplerPatch own, IKeplerPatch target, double t,
            out double distance, out double speed, out double wantedSpeed)
        {
            Vector3d offset = target.GetRelativePositionAtUTZup(t) - own.GetRelativePositionAtUTZup(t);
            Vector3d velocity = own.GetOrbitalVelocityAtUTZup(t) - target.GetOrbitalVelocityAtUTZup(t);
            distance = offset.magnitude;
            speed = velocity.magnitude;
            wantedSpeed = distance <= StopAt ? 0 : Math.Min(MaxSpeed, distance / CloseSeconds);
            return offset.normalized * wantedSpeed - velocity;
        }

        private static double StartError(double wantedSpeed) => wantedSpeed > 0 ? Math.Max(0.4, wantedSpeed * 0.2) : DoneSpeed;

        // Coasting from now, the first time the error is large enough for a burn.
        private static double NextBurn(IKeplerPatch own, IKeplerPatch target, double now)
        {
            double horizon = now + Math.Min(own.period, 20000);
            double step = Math.Max(2, Math.Min(5, own.period / 1000));
            for (double t = now + step; t < horizon; t += step)
                if (Change(own, target, t, out _, out _, out double wanted).magnitude > StartError(wanted)) return t;
            return horizon;
        }

        // Warps up to the next burn if wanted, and slows any warp (also one set by hand) so the burn is not jumped over.
        private void Warp(double now, double wait)
        {
            if (_autoWarp())
            {
                // Not right after a burn: the game may refuse a warp while the engine is still firing.
                if (_requestedUT != _nextUT && wait > WarpMargin + 15 && now > _burnEndUT + 1)
                {
                    _requestedUT = _nextUT;
                    _warpEndUT = _nextUT - WarpMargin;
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

            if (now < _warpEndUT && wait > 0) return; // the game's own warp-to slows itself down

            var warp = VesselControl.Game?.ViewController?.TimeWarp;
            if (warp == null || warp.CurrentRateIndex <= 0) return;
            double allowed = wait <= WarpMargin ? 1 : Math.Max(1, (wait - WarpMargin) / 3);
            int index = warp.CurrentRateIndex;
            while (index > 0 && warp.GetRate(index) > allowed) index--;
            if (index < warp.CurrentRateIndex) warp.SetRateIndex(index, wait <= WarpMargin);
        }

        // Turns the nose to a direction given in the orbit's Zup frame. Returns the degrees still off, or -1.
        private static double Point(VesselComponent vessel, Vector3d direction)
        {
            double now = VesselControl.UT;
            Vector3d up = vessel.Orbit.GetRelativePositionAtUTZup(now).normalized;
            Vector3d east = Vector3d.Cross(new Vector3d(0, 0, 1), up).normalized;
            Vector3d north = Vector3d.Cross(up, east);
            Vector3d d = direction.normalized;
            return Attitude.PointAt(vessel, Vector3d.Dot(d, east), Vector3d.Dot(d, north), Vector3d.Dot(d, up));
        }

        private void End(string status)
        {
            VesselControl.SetThrottle(0);
            var vessel = VesselControl.Vessel();
            if (vessel != null) VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
            Status = status;
            Finished = true;
        }

        public override void Stop()
        {
            Log("stopped by the user");
            VesselControl.StopWarp();
            End("Aborted");
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST rendezvous " + text);
    }
}
