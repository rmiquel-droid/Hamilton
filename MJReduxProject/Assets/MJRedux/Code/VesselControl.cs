using KSP.Game;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.State;
using UnityEngine;

namespace MJRedux
{
    // The only place that sends commands to the vessel: throttle, SAS mode, time warp.
    internal static class VesselControl
    {
        public static GameInstance Game => GameManager.Instance?.Game;

        public static VesselComponent Vessel() => Game?.ViewController?.GetActiveSimVessel(true);

        public static double UT => Game.UniverseModel.UniverseTime;

        // Must be called from Update, not FixedUpdate (K2-D2 note).
        public static void SetThrottle(float throttle)
        {
            var view = Game?.ViewController;
            if (view == null || !view.TryGetActiveVehicle(out var vehicle)) return;
            var vesselVehicle = vehicle as VesselVehicle;
            if (vesselVehicle == null) return;
            vesselVehicle.AtomicSet(new FlightCtrlStateIncremental { mainThrottle = Mathf.Clamp01(throttle) });
        }

        public static void SetSas(VesselComponent vessel, AutopilotMode mode)
        {
            var autopilot = vessel?.Autopilot;
            if (autopilot == null) return;
            if (autopilot.Enabled && autopilot.AutopilotMode == mode) return;
            autopilot.Enabled = true;
            autopilot.SetMode(mode);
        }

        public static void StopWarp() => Game?.ViewController?.TimeWarp.StopTimeWarp(true);

        public static void WarpTo(double ut) =>
            Game?.ViewController?.TimeWarp.WarpTo(ut, TimeWarp.DEFAULT_MIN_WARP_TO, TimeWarp.DEFAULT_MAX_WARP_TO);
    }
}
