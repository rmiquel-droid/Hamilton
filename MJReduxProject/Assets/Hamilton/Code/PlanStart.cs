using KSP.Sim;
using KSP.Sim.impl;

namespace Hamilton
{
    // Where a new burn is planned from: the current orbit, or the path after the last node.
    internal static class PlanStart
    {
        public static bool Get(VesselComponent vessel, out IKeplerPatch orbit, out double startUT)
        {
            var nodes = NodeTools.Nodes(vessel);
            startUT = VesselControl.UT;
            orbit = vessel.Orbit;
            if (nodes.Count == 0) return true;
            var last = nodes[nodes.Count - 1];
            startUT = last.Time + System.Math.Max(0, last.BurnDuration) + 1;
            orbit = NodeTools.PatchAfter(vessel, startUT);
            return orbit != null;
        }
    }
}
