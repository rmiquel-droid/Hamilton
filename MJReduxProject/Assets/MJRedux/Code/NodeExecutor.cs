using System;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UnityEngine;

namespace MJRedux
{
    // Flies the next maneuver node: points the ship with the game's Maneuver SAS mode, burns at the node time,
    // and cuts the throttle when the remaining delta-v reaches zero. The remaining delta-v is measured the way
    // MechJeb and K2-D2 do it: the game's planned velocity after the burn minus the current velocity.
    internal class NodeExecutor : Controller
    {
        private enum Mode { Pick, Waiting, Burning }

        private const double MinWarpLead = 10;   // seconds before the node that time warp stops, at least
        private const double MaxWarpLead = 120;  // and at most
        private const double AlignedDeg = 1;     // pointing error that counts as aligned, held for AlignHold
        private const double AlignHold = 1;      // seconds
        private const double IgniteDeg = 5;      // never ignite further off than this
        private const double SasRecheck = 2;     // seconds between checks that the SAS mode is still Maneuver
        private const double FullSpeedSeconds = 3; // the end of a burn always runs at 1x
        // Full-throttle acceleration seen in the last burn, for the rendezvous braking time.
        public static double LastAccel { get; private set; }

        private const double FinishDv = 0.1;     // m/s left when the burn counts as done
        private const double FineDv = 0.02;      // the same for a small burn (under SmallBurn)
        private const double SmallBurn = 10;     // m/s
        private const double MinBurnSeconds = 5; // shorter burns use less throttle, so they last about this long
        private const double NoThrustAfter = 3;  // seconds at full throttle without progress before warning

        private int _left;                        // nodes still to fly
        private readonly Func<bool> _autoWarp;   // read every frame, so the checkbox works while the executor runs

        private Mode _mode = Mode.Pick;
        private VesselComponent _vessel;
        private ManeuverNodeData _node;
        private Vector3d _initialDirection;
        private double _offAxis;                 // delta-v left across the burn direction, which this burn cannot remove
        private bool _warpRequested;
        private double _waitStart;              // real time when this node's wait began
        private double _onTargetSince;          // real time since the error stayed small, or NaN
        private double _turnSeconds;            // how long the first alignment took
        private bool _aligned;
        private double _lastSasCheck = double.NegativeInfinity;

        private double _burnStartUT;
        private double _lastUT;
        private double _lastRemaining = double.NaN;
        private double _startRemaining;
        private double _accelFull;               // m/s^2 at full throttle, measured while burning
        private float _throttle;
        private double _maxThrottle = 1;
        private double _finishDv = FinishDv;
        private readonly bool _warpToArrival;    // warp on to the moon afterwards, when the circularize node waits there

        private readonly Staging _staging = new Staging();

        public NodeExecutor(int count, Func<bool> autoWarp, bool warpToArrival = true)
        {
            _warpToArrival = warpToArrival;
            _left = count;
            _autoWarp = autoWarp;
        }

        public override void Update()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { Abort("No active vessel"); return; }
            if (_vessel != null && vessel.GlobalId != _vessel.GlobalId) { Abort("The active vessel changed"); return; }
            _vessel = vessel;

            if (_mode == Mode.Pick)
            {
                var nodes = NodeTools.Nodes(vessel);
                if (nodes.Count == 0) { Status = "No maneuver node"; Finished = true; return; }
                _node = nodes[0];
                _warpRequested = false;
                _aligned = false;
                _turnSeconds = 0;
                _onTargetSince = double.NaN;
                _waitStart = Time.realtimeSinceStartupAsDouble;
                _lastRemaining = double.NaN;
                _accelFull = 0;
                _mode = Mode.Waiting;
                Log($"start: node in {_node.Time - VesselControl.UT:N0} s, planned {_node.BurnVector.magnitude:N2} m/s, burn {_node.BurnDuration:N1} s, auto-warp {_autoWarp()}");
            }

            if (!NodeStillExists(vessel)) { Abort("The node was removed"); return; }

            double now = VesselControl.UT;

            if (_mode == Mode.Waiting)
            {
                KeepSas(vessel);
                VesselControl.SetThrottle(0);

                double wait = _node.Time - now;
                double error = Attitude.ManeuverError(vessel);
                UpdateAlignment(error);

                if (wait > 0)
                {
                    // Turn first, then warp. A ship that was slow to turn gets more time after the warp.
                    double lead = Math.Max(MinWarpLead, Math.Min(MaxWarpLead, _turnSeconds + 5));
                    bool warp = _autoWarp();
                    if (warp && _aligned && !_warpRequested && wait > lead + 5)
                    {
                        VesselControl.WarpTo(_node.Time - lead);
                        _warpRequested = true;
                        Log($"warp requested to {lead:N0} s before the node ({wait:N0} s away, turn took {_turnSeconds:N1} s)");
                    }
                    else if (!warp && _warpRequested)
                    {
                        VesselControl.StopWarp();
                        _warpRequested = false;
                    }
                    // A warp set by hand is slowed too; the game's own warp-to slows itself down.
                    if (!_warpRequested || wait <= lead) VesselControl.SlowWarp(wait, lead);
                    Status = _aligned || error < 0
                        ? $"Ignition in {Fmt.Time(wait)}"
                        : $"Aligning: {error:N0}° off, ignition in {Fmt.Time(wait)}";
                    return;
                }

                VesselControl.StopWarp();
                if (error > IgniteDeg)
                {
                    Status = $"Waiting to align: {error:N0}° off";
                    return;
                }
                _mode = Mode.Burning;
                _burnStartUT = now;
                _lastUT = now;
                CaptureInitialDirection(vessel);
                _maxThrottle = Math.Max(0.05, Math.Min(1, _node.BurnDuration / MinBurnSeconds));
                _finishDv = _node.BurnVector.magnitude < SmallBurn ? FineDv : FinishDv;
                _throttle = 0;
                _startRemaining = Remaining(vessel, out _);

                Log($"ignition {now - _node.Time:N2} s after node time, {_startRemaining:N2} m/s to go, SAS {vessel.Autopilot?.AutopilotMode}, {error:N1}° off");
            }

            Burn(vessel, now);
        }

        private void UpdateAlignment(double error)
        {
            double now = Time.realtimeSinceStartupAsDouble;
            if (error < 0 || error > AlignedDeg)
            {
                _onTargetSince = double.NaN;
                _aligned = error < 0; // unreadable: do not block warping
                return;
            }
            if (double.IsNaN(_onTargetSince)) _onTargetSince = now;
            if (now - _onTargetSince < AlignHold) return;
            _aligned = true;
            if (_turnSeconds <= 0) _turnSeconds = now - _waitStart;
        }

        // Setting the SAS mode every frame made its buttons flicker, so check only now and then (real time, so it works during warp).
        private void KeepSas(VesselComponent vessel)
        {
            if (Time.realtimeSinceStartupAsDouble - _lastSasCheck < SasRecheck) return;
            _lastSasCheck = Time.realtimeSinceStartupAsDouble;
            var autopilot = vessel.Autopilot;
            if (autopilot != null && (!autopilot.Enabled || autopilot.AutopilotMode != AutopilotMode.Maneuver))
                MJReduxPlugin.Log.LogInfo($"MJRedux: SAS was {autopilot.AutopilotMode} (enabled {autopilot.Enabled}), setting Maneuver");
            VesselControl.SetSas(vessel, AutopilotMode.Maneuver);
        }

        private void Burn(VesselComponent vessel, double now)
        {
            double remaining = Remaining(vessel, out bool ok);
            if (!ok) { Abort("Cannot read the planned velocity"); return; }

            KeepSas(vessel);

            // The burn is over when little is left, or when the ship has already overshot.
            bool overshoot = !double.IsNaN(_lastRemaining) && _lastRemaining > 0 && _lastRemaining < 1 && remaining > _lastRemaining;
            if (remaining <= _finishDv || overshoot) { FinishBurn(vessel, remaining); return; }

            // Learn the ship's acceleration at full throttle from how fast the remaining delta-v drops.
            // Physics updates less often than frames, so measure over the time since the value last changed.
            if (double.IsNaN(_lastRemaining) || Math.Abs(remaining - _lastRemaining) > 0.001)
            {
                double dt = now - _lastUT;
                if (dt > 0 && _throttle >= 0.04f && !double.IsNaN(_lastRemaining))
                {
                    double accel = (_lastRemaining - remaining) / dt / _throttle;
                    if (accel > 0) _accelFull = _accelFull <= 0 ? accel : 0.8 * _accelFull + 0.2 * accel;
                }
                _lastUT = now;
                _lastRemaining = remaining;
            }

            EaseWarp(remaining);

            // Full throttle until about one second of burn is left, then throttle down smoothly.
            double want = 1;
            if (_accelFull > 0.01) want = remaining / _accelFull;
            _throttle = (float)Math.Max(0.05, Math.Min(_maxThrottle, want));
            VesselControl.SetThrottle(_throttle);

            // A stage that runs dry is dropped here too; the new engine's acceleration has to be learnt again.
            if (_staging.Update(vessel, now))
            {
                _accelFull = 0;
                _lastRemaining = double.NaN;
                _burnStartUT = _lastUT = now;
                _startRemaining = remaining;
            }

            bool noProgress = now - _burnStartUT > NoThrustAfter
                && (_startRemaining - remaining < 0.05 || now - _lastUT > NoThrustAfter); // never started, or stopped
            Status = noProgress
                ? $"{remaining:N1} m/s left. No thrust: stage or start an engine"
                : $"Burning: {remaining:N1} m/s left";
        }

        // Time warp during a burn is stepped down so that the last seconds run at 1x.
        private void EaseWarp(double remaining)
        {
            var warp = VesselControl.Game?.ViewController?.TimeWarp;
            if (warp == null || warp.CurrentRateIndex <= 0) return;

            double accel = _accelFull > 0.01 ? _accelFull : _startRemaining / Math.Max(_node.BurnDuration, 0.1);
            if (accel <= 0) return;
            double left = remaining / accel;
            double allowed = left <= FullSpeedSeconds ? 1 : 1 + (left - FullSpeedSeconds) / 2;

            int index = warp.CurrentRateIndex;
            while (index > 0 && warp.GetRate(index) > allowed) index--;
            if (index >= warp.CurrentRateIndex) return;
            Log($"warp eased to {warp.GetRate(index):N0}x with {left:N1} s of burn left");
            warp.SetRateIndex(index, left <= FullSpeedSeconds + 2);
        }

        private void FinishBurn(VesselComponent vessel, double remaining)
        {
            VesselControl.SetThrottle(0);
            double elapsed = VesselControl.UT - _burnStartUT;
            bool pass = System.Math.Abs(remaining) < 1.0 && elapsed < 3 * System.Math.Max(_node.BurnDuration / _maxThrottle, 1) + 5;
            if (_accelFull > 0) LastAccel = _accelFull;
            Log($"finish {(pass ? "PASS" : "FAIL")}: {remaining:N2} m/s error, {_offAxis:N2} m/s off-axis, burned {elapsed:N1} s (planned {_node.BurnDuration:N1} s), full-throttle accel {_accelFull:N2} m/s^2");
            LogResult(vessel);
            NodeTools.Remove(vessel, _node);
            VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
            _node = null;

            if (--_left > 0 && NodeTools.Nodes(vessel).Count > 0)
            {
                Status = $"Burn done ({remaining:N2} m/s error). Next node";
                _mode = Mode.Pick;
                return;
            }

            Status = $"Burn complete ({remaining:N2} m/s error, {_offAxis:N1} m/s off-axis)";
            Finished = true;

            // A circularize node is still to come at the moon: warp on to it.
            if (_warpToArrival && ArrivalWatch.Pending && _autoWarp() && vessel.Orbit.PatchEndTransition == PatchTransitionType.Encounter)
                VesselControl.WarpTo(vessel.Orbit.EndUT + 60);
        }

        // The orbit actually reached next to the one the node promised: the real measure of a burn.
        private void LogResult(VesselComponent vessel)
        {
            double radius = vessel.mainBody.radius;
            var got = vessel.Orbit;
            double ut = _node.Time + Math.Max(0, _node.BurnDuration) + 5;
            var planned = NodeTools.PatchAfter(vessel, ut);
            string wanted = planned == null ? "not available"
                : $"{(planned.Periapsis - radius) / 1000:N1} x {(planned.Apoapsis - radius) / 1000:N1} km, i {planned.inclination:N2}°";
            Log($"result: orbit {(got.Periapsis - radius) / 1000:N1} x {(got.Apoapsis - radius) / 1000:N1} km, i {got.inclination:N2}°; planned {wanted}");
        }

        // Remaining delta-v: positive while the ship still has to gain speed along the first direction, negative once past it.
        private double Remaining(VesselComponent vessel, out bool ok)
        {
            ok = false;
            var solver = vessel.Orbiter?.ManeuverPlanSolver;
            if (solver == null) return 0;

            Vector after = solver.GetVelocityAfterFirstManeuver(out double ut);
            Vector3d current = vessel.Orbit.GetOrbitalVelocityAtUTZup(ut);
            Vector3d delta = after.vector - current;
            ok = true;

            // Only the part along the burn direction: it falls steadily to zero and can be throttled down.
            // (The length of the whole difference stops falling early when the ship ends slightly off-axis.)
            Vector3d axis = _initialDirection.normalized;
            double along = Vector3d.Dot(delta, axis);
            _offAxis = (delta - axis * along).magnitude;
            return along;
        }

        private void CaptureInitialDirection(VesselComponent vessel)
        {
            var solver = vessel.Orbiter?.ManeuverPlanSolver;
            if (solver == null) return;
            Vector after = solver.GetVelocityAfterFirstManeuver(out double ut);
            _initialDirection = after.vector - vessel.Orbit.GetOrbitalVelocityAtUTZup(ut);
        }

        private bool NodeStillExists(VesselComponent vessel)
        {
            foreach (var node in NodeTools.Nodes(vessel))
                if (node.NodeID == _node.NodeID) return true;
            return false;
        }

        private void Abort(string reason)
        {
            VesselControl.SetThrottle(0);
            Log("abort: " + reason);
            Status = reason;
            Finished = true;
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST executor " + text);

        public override void Stop()
        {
            Log("stopped by the user");
            VesselControl.SetThrottle(0);
            var vessel = VesselControl.Vessel();
            if (vessel != null) VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
        }
    }
}
