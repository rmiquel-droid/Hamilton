using System.Collections.Generic;
using KSP.Sim.impl;
using KSP.Sim.ResourceSystem;

namespace Hamilton
{
    // Fires the next stage when a running engine has run dry, so side boosters drop while the core burns on.
    // Nothing more is fired until every engine of the last stage fired is lit: some take seconds to light.
    // The fuel check is adapted from K2-D2's StagingPilot (CC BY-SA 4.0). Modified for Hamilton, 2026-12-22.
    internal class Staging
    {
        private const double StageWait = 1; // seconds between stages
        private const double SlowIgnition = 10; // seconds before saying that an engine has not lit

        private readonly HashSet<PartComponent> _spent = new HashSet<PartComponent>();
        private readonly List<PartComponent> _pending = new List<PartComponent>(); // staged, not lit yet
        private double _nextUT;
        private double _firedUT;

        // Fires the first stage when no engine is lit yet (on the pad).
        public void Ignite(VesselComponent vessel, double now)
        {
            if (Count(vessel, out _, out _) > 0) return;
            Fire(vessel, now);
        }

        // Call while thrust is wanted. True when a stage was fired.
        public bool Update(VesselComponent vessel, double now)
        {
            if (Waiting(vessel, now)) return false;
            if (!Runner.AutoStage || now < _nextUT) return false;

            int running = Count(vessel, out bool waiting, out var dry);
            // With nothing running, stage only while an unlit engine is left: never fire parachutes on the way up.
            if (dry.Count == 0 && (running > 0 || !waiting)) return false;

            foreach (var engine in dry) _spent.Add(engine);
            HamiltonPlugin.Log.LogInfo($"Hamilton stage at altitude {vessel.AltitudeFromSeaLevel / 1000:N1} km ({dry.Count} dry, {running} running)");
            Fire(vessel, now);
            return true;
        }

        private void Fire(VesselComponent vessel, double now)
        {
            // Note the engines of the stage about to fire: the highest one not yet active.
            var staging = vessel.SimulationObject?.Staging;
            for (int i = (staging?.StageCount ?? 0) - 1; i >= 0; i--)
            {
                if (staging.AvailableStages[i].IsActive) continue;
                foreach (var part in staging.GetPartsInStage(i))
                    if (part != null && part.TryGetModule<PartComponentModule_Engine>(out _)) _pending.Add(part);
                break;
            }
            vessel.ActivateNextStage();
            _firedUT = now;
            _nextUT = now + StageWait;
        }

        // True while a staged engine that is still on the ship has not lit.
        private bool Waiting(VesselComponent vessel, double now)
        {
            var parts = vessel.SimulationObject?.PartOwner?.Parts;
            _pending.RemoveAll(p => parts == null || !System.Linq.Enumerable.Contains(parts, p)
                || !p.TryGetModule<PartComponentModule_Engine>(out var module) || module.EngineIgnited);
            Runner.StagingNote = _pending.Count > 0 && now - _firedUT > SlowIgnition
                ? "A staged engine has not lit: auto-staging is waiting" : null;
            return _pending.Count > 0;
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
