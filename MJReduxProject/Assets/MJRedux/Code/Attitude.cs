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

        // Holds the nose along a direction given by its east, north and up parts. Returns the degrees still off, or -1.
        public static double PointAt(VesselComponent vessel, double east, double north, double up)
        {
            var telemetry = Telemetry(vessel);
            var autopilot = vessel.Autopilot;
            if (telemetry == null || autopilot == null) return -1;
            var vertical = telemetry.HorizonUp;
            Vector3d direction = telemetry.HorizonEast.vector * east + telemetry.HorizonNorth.vector * north + vertical.vector * up;
            var wanted = new Vector(vertical.coordinateSystem, direction);
            if (!autopilot.Enabled) autopilot.Enabled = true;
            autopilot.SAS.lockedMode = false;
            autopilot.SAS.SetTargetOrientation(wanted, false);
            return NoseError(wanted);
        }

        private static double NoseError(Vector wanted)
        {
            var view = VesselControl.Game?.ViewController;
            if (view == null || !view.TryGetActiveVehicle(out var vehicle) || !(vehicle is VesselVehicle vesselVehicle)) return -1;
            Rotation rotation = Rotation.Reframed(vesselVehicle.VehicleTelemetry.Rotation, wanted.coordinateSystem);
            Vector3d nose = (rotation.localRotation * Vector3.up).normalized;
            return Vector3d.Angle(wanted.vector, nose);
        }

        // Degrees between the nose and the maneuver marker, or -1 when it cannot be read.
        public static double ManeuverError(VesselComponent vessel)
        {
            var telemetry = Telemetry(vessel);
            if (telemetry == null || !telemetry.HasManeuver) return -1;
            return NoseError(telemetry.ManeuverDirection);
        }
    }
}
