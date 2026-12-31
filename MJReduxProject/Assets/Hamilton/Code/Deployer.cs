using KSP.Modules;
using KSP.Sim;
using KSP.Sim.impl;
using UnityEngine;

namespace Hamilton
{
    // Once the ship is in orbit: jettison its fairings and open its solar panels and antennas, all in one go.
    internal static class Deployer
    {
        private const double AirlessClearance = 5000; // m, periapsis height that counts as orbit where there is no air

        // False until it is time (still climbing, or time warp is on: the game refuses these actions then).
        public static bool TryDeploy(VesselComponent vessel)
        {
            if (vessel == null || vessel.LandedOrSplashed || vessel.Situation == VesselSituations.PreLaunch) return false;
            var body = vessel.mainBody;
            double space = body.hasAtmosphere ? body.atmosphereDepth : AirlessClearance;
            if (vessel.Orbit.Periapsis - body.radius < space) return false;
            var warp = KSP.Game.GameManager.Instance.Game.ViewController.TimeWarp;
            if (warp.IsWarping) return false;

            int fairings = 0, opened = 0;
            foreach (var fairing in Object.FindObjectsByType<Module_Fairing>())
            {
                if (!On(fairing.part, vessel)) continue;
                // Engines and heatshields carry shrouds built from the same module; those stay until staged.
                if (fairing.part.Model.TryGetModuleData<PartComponentModule_Fairing, Data_Fairing>(out var data) && data.IsShroud) continue;
                fairing.PerformJettison();
                fairings++;
            }
            foreach (var deployable in Object.FindObjectsByType<Module_Deployable>())
            {
                // Panels and antennas only, not radiators or anything else that unfolds.
                if (!On(deployable.part, vessel)) continue;
                if (!(deployable is Module_SolarPanel) && deployable.GetComponent<Module_DataTransmitter>() == null) continue;
                deployable.DataDeployable.toggleExtend.SetValue(true);
                opened++;
            }
            HamiltonPlugin.Log.LogInfo($"Hamilton deploy: {fairings} fairings, {opened} panels and antennas");
            return true;
        }

        private static bool On(PartBehavior part, VesselComponent vessel) =>
            part != null && part.Model?.PartOwner?.SimulationObject?.GlobalId == vessel.SimulationObject.GlobalId;
    }
}
