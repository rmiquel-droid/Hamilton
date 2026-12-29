using System.Collections.Generic;
using KSP.Sim.impl;
using KSP.Sim.ResourceSystem;

namespace MJRedux
{
    // Fires the next stage when a running engine has run dry, so side boosters drop while the core burns on.
    // The fuel check is adapted from K2-D2's StagingPilot (CC BY-SA 4.0). Modified for MJRedux, 2026-12-22.
    internal class Staging
    {
        private const double StageWait = 1; // seconds between stages

        private readonly HashSet<PartComponent> _spent = new HashSet<PartComponent>();
        private double _nextUT;

        // Fires the first stage when no engine is lit yet (on the pad).
        public void Ignite(VesselComponent vessel, double now)
        {
            if (Count(vessel, out _, out _) > 0) return;
            vessel.ActivateNextStage();
            _nextUT = now + StageWait;
        }

        // Call while thrust is wanted. True when a stage was fired.
        public bool Update(VesselComponent vessel, double now)
        {
            if (!Runner.AutoStage || now < _nextUT) return false;

            int running = Count(vessel, out bool waiting, out var dry);
            // With nothing running, stage only while an unlit engine is left: never fire parachutes on the way up.
            if (dry.Count == 0 && (running > 0 || !waiting)) return false;

            foreach (var engine in dry) _spent.Add(engine);
            MJReduxPlugin.Log.LogInfo($"MJRedux TEST stage at altitude {vessel.AltitudeFromSeaLevel / 1000:N1} km ({dry.Count} dry, {running} running)");
            vessel.ActivateNextStage();
            _nextUT = now + StageWait;
            return true;
        }

        // Lit engines that are not used up yet. waiting: an unlit engine is still on the ship. dry: lit ones out of fuel.
        private int Count(VesselComponent vessel, out bool waiting, out List<PartComponent> dry)
        {
            waiting = false;
            dry = new List<PartComponent>();
            int running = 0;
            var parts = vessel.SimulationObject?.PartOwner?.Parts;
            if (parts == null) return 0;
            foreach (PartComponent part in parts)
            {
                if (part == null || !part.TryGetModule<PartComponentModule_Engine>(out var module) || _spent.Contains(part)) continue;
                if (!module.EngineIgnited) { waiting = true; continue; }
                running++;
                List<ContainedResourceData> fuel = module.GetContainedResourceData();
                if (fuel == null) continue;
                foreach (var tank in fuel)
                    if (tank.CapacityUnits > 0 && (module.IsPropellantStarved || System.Math.Abs(tank.StoredUnits) <= 0))
                    {
                        dry.Add(part);
                        break;
                    }
            }
            return running;
        }
    }
}
