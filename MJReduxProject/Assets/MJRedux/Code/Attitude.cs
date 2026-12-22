using System.Reflection;
using KSP.Sim;
using KSP.Sim.impl;
using UnityEngine;

namespace MJRedux
{
    // Reads of the ship's attitude telemetry.
    internal static class Attitude
    {
        // The telemetry holding the marker direction is private in the game (K2-D2 reads it the same way).
        private static readonly FieldInfo TelemetryField =
            typeof(VesselAutopilot).GetField("_telemetry", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public);

        public static TelemetryComponent Telemetry(VesselComponent vessel) =>
            TelemetryField?.GetValue(vessel.Autopilot) as TelemetryComponent;

        // Degrees between the nose and the maneuver marker, or -1 when it cannot be read.
        public static double ManeuverError(VesselComponent vessel)
        {
            var telemetry = Telemetry(vessel);
            if (telemetry == null || !telemetry.HasManeuver) return -1;
            var view = VesselControl.Game?.ViewController;
            if (view == null || !view.TryGetActiveVehicle(out var vehicle) || !(vehicle is VesselVehicle vesselVehicle)) return -1;

            Vector wanted = telemetry.ManeuverDirection;
            Rotation rotation = Rotation.Reframed(vesselVehicle.VehicleTelemetry.Rotation, wanted.coordinateSystem);
            Vector3d nose = (rotation.localRotation * Vector3.up).normalized;
            return Vector3d.Angle(wanted.vector, nose);
        }
    }
}
