using System.Reflection;
using Object = UnityEngine.Object;
using KSP.Game;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.State;
using UnityEngine;

namespace Hamilton
{
    // The only place that sends commands to the vessel: throttle, SAS mode, time warp.
    internal static class VesselControl
    {
        public static GameInstance Game => GameManager.Instance?.Game;

        public static VesselComponent Vessel() => Game?.ViewController?.GetActiveSimVessel(true);

        public static double UT => Game.UniverseModel.UniverseTime;

        // The orbit of the selected target, or null.
        public static IKeplerPatch TargetOrbit(VesselComponent vessel)
        {
            var target = vessel?.TargetObject;
            if (target == null) return null;
            if (target.IsCelestialBody) return target.CelestialBody?.Orbit;
            if (target.IsVessel) return target.Vessel?.Orbit;
            if (target.IsPart) return target.Part?.PartOwner?.SimulationObject?.Vessel?.Orbit;
            return null;
        }

        // Must be called from Update, not FixedUpdate (K2-D2 note).
        public static void SetThrottle(float throttle)
        {
            var view = Game?.ViewController;
            if (view == null || !view.TryGetActiveVehicle(out var vehicle)) return;
            var vesselVehicle = vehicle as VesselVehicle;
            if (vesselVehicle == null) return;
            vesselVehicle.AtomicSet(new FlightCtrlStateIncremental { mainThrottle = Mathf.Clamp01(throttle) });
            HoldInputThrottle(Mathf.Clamp01(throttle));
        }

        private static FlightInputHandler _input;
        private static readonly FieldInfo InputState =
            typeof(FlightInputHandlerBase).GetField("_flightCtrlState", BindingFlags.NonPublic | BindingFlags.Instance);

        // The game's input handler keeps its own throttle and writes it over the ship's, so change that one too,
        // or the engines stay at the old value after a cutoff.
        private static void HoldInputThrottle(float throttle)
        {
            if (_input == null) _input = Object.FindFirstObjectByType<FlightInputHandler>();
            if (_input == null || InputState == null) return;
            var state = (FlightCtrlState)InputState.GetValue(_input);
            state.mainThrottle = throttle;
            InputState.SetValue(_input, state);
        }

        public static void SetSas(VesselComponent vessel, AutopilotMode mode)
        {
            var autopilot = vessel?.Autopilot;
            if (autopilot == null) return;
            if (autopilot.Enabled && autopilot.AutopilotMode == mode) return;
            autopilot.Enabled = true;
            autopilot.SetMode(mode);
        }

        // Full thrust of the engines that can fire now, divided by the mass (K2-D2's way of reading it).
        public static double FullAcceleration(VesselComponent vessel)
        {
            var engines = vessel?.VesselDeltaV?.EngineInfo;
            if (engines == null) return 0;
            Vector3 thrust = Vector3.zero;
            foreach (var info in engines)
            {
                if (info.Engine == null || info.PartInfo?.PartRef == null) continue;
                // A destroyed engine can stay listed for a frame, and then its getters throw.
                try
                {
                    if (info.Engine.IsOperational)
                        thrust += (Vector3)info.Engine.ThrustDirRelativePartWorldSpace * info.Engine.MaxThrustOutputVac();
                }
                catch (System.NullReferenceException) { }
            }
            return thrust.magnitude / vessel.totalMass;
        }

        // Slows any warp (also one set by hand) so that something due in `wait` seconds is not jumped over:
        // 1x from `margin` seconds before it.
        public static void SlowWarp(double wait, double margin)
        {
            var warp = Game?.ViewController?.TimeWarp;
            if (warp == null || warp.CurrentRateIndex <= 0) return;
            double allowed = wait <= margin ? 1 : System.Math.Max(1, (wait - margin) / 3);
            int index = warp.CurrentRateIndex;
            while (index > 0 && warp.GetRate(index) > allowed) index--;
            if (index < warp.CurrentRateIndex) warp.SetRateIndex(index, wait <= margin);
        }

        public static void StopWarp() => Game?.ViewController?.TimeWarp.StopTimeWarp(true);

        public static void WarpTo(double ut) =>
            Game?.ViewController?.TimeWarp.WarpTo(ut, TimeWarp.DEFAULT_MIN_WARP_TO, TimeWarp.DEFAULT_MAX_WARP_TO);
    }
}
