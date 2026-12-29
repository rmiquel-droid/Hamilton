// The member lookup follows K2-D2's ReduxImpactPrediction.cs (CC BY-SA 4.0).
using System;
using System.Reflection;
using KSP.Sim;
using KSP.Sim.impl;
using Redux.Simulation.ImpactPrediction;

namespace Hamilton
{
    internal enum ImpactAnswer { Unavailable, Waiting, NoImpact, Impact }

    internal struct Impact
    {
        public double Latitude, Longitude, UT, SnapshotUT;
    }

    // Reads the game's own landing prediction, which includes drag. Nearly all of it is internal, so by reflection.
    internal static class ImpactReader
    {
        private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance | BindingFlags.Static;

        // Returns what the player has to change for the prediction to be usable, or null.
        public static string SettingsProblem()
        {
            if (System() == null) return "The game's impact prediction cannot be read: clear the target";
            var settings = KSP.Game.PersistentProfileManager.Settings;
            if (settings.ImpactPredictionAttitude != ImpactPredictionAttitude.Current
                && settings.ImpactPredictionAttitude != ImpactPredictionAttitude.SAS)
                return "Set Settings > Precise Reentry > Assumed attitude to SAS or Current attitude";
            if (!settings.ShowImpactPredictionInMap || !settings.ShowImpactPredictionInFlight)
                return "Turn the impact prediction on for map and flight view (Settings > Precise Reentry)";
            return null;
        }

        // planned: where the path after the maneuver nodes comes down; otherwise the path being flown.
        public static ImpactAnswer Read(VesselComponent vessel, bool planned, out Impact impact)
        {
            impact = default;
            try
            {
                var system = System();
                var predictor = system == null ? null : Get(system, planned ? "Planned" : "Flown");
                if (predictor == null) return ImpactAnswer.Unavailable;
                var body = Get(predictor, "Body") as CelestialBodyComponent;
                if (body == null || !ReferenceEquals(Get(predictor, "Vessel"), vessel)) return ImpactAnswer.Waiting;

                var result = Get(predictor, "Result");
                if (result == null) return ImpactAnswer.Waiting;
                int status = Convert.ToInt32(Get(result, "Status")); // 0 and 1 working, 2 impact, others none
                if (status <= 1) return ImpactAnswer.Waiting;
                if (status != 2) return ImpactAnswer.NoImpact;

                var p = Get(result, "BodyPosition");
                var local = new Vector3d((double)Get(p, "x"), (double)Get(p, "y"), (double)Get(p, "z"));
                body.GetLatLonAltFromRadius(new Position(body.transform.bodyFrame, local),
                    out impact.Latitude, out impact.Longitude, out _);
                impact.UT = (double)Get(result, "ImpactUniversalTime");
                impact.SnapshotUT = (double)Get(result, "SnapshotUniversalTime");
                return ImpactAnswer.Impact;
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not read the impact prediction: " + e.Message);
                return ImpactAnswer.Unavailable;
            }
        }

        private static object System() =>
            Type.GetType("Redux.Simulation.ImpactPrediction.ImpactPredictionSystem, Ksp2Redux")
                ?.GetField("_running", All)?.GetValue(null);

        // A property or field by name. A missing one throws, which Read reports.
        private static object Get(object target, string name)
        {
            var type = target.GetType();
            var property = type.GetProperty(name, All);
            return property != null ? property.GetValue(target) : type.GetField(name, All).GetValue(target);
        }
    }
}
