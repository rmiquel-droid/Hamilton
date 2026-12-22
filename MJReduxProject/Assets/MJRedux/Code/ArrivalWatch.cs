using KSP.Sim.impl;

namespace MJRedux
{
    // "Circularize at arrival" for a moon. The game mispredicts a node planned inside another sphere of influence
    // (the map showed a crash for a correct burn), so the node is only created once the ship is there.
    // Not saved with the game: after a reload, use "Circularize at Pe" by hand.
    internal static class ArrivalWatch
    {
        private static string _bodyName;
        private static IGGuid _vesselId;

        public static bool Pending => _bodyName != null;

        public static void Arm(VesselComponent vessel, string bodyName)
        {
            _vesselId = vessel.GlobalId;
            _bodyName = bodyName;
        }

        public static void Cancel() => _bodyName = null;

        // Called every frame.
        public static void Tick()
        {
            if (_bodyName == null || Runner.Active != null) return;
            var vessel = VesselControl.Vessel();
            if (vessel == null || vessel.GlobalId != _vesselId || vessel.mainBody.bodyName != _bodyName) return;
            if (NodeTools.Nodes(vessel).Count > 0) return;

            _bodyName = null;
            VesselControl.StopWarp();
            string error = OrbitMath.CircularizeAtPeriapsis(vessel.Orbit, VesselControl.UT, out var plan);
            MJReduxPlugin.Log.LogInfo("MJRedux TEST arrival: " + (error ?? plan.Text));
            if (error != null) Runner.Message = error;
            else Runner.Run(new PlanController(vessel, plan));
        }
    }
}
