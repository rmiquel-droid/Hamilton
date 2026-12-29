using System;
using System.Collections;
using System.Collections.Generic;
using System.Linq;
using KSP.Game;
using KSP.Map;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UnityEngine;

namespace Hamilton
{
    // Creating, reading, changing and removing maneuver nodes.
    // The creation path follows K2-D2 (first node) and Flight Plan Redux (nodes after another node).
    internal static class NodeTools
    {
        // The game's maneuver solver breaks on a tenth node (Flight Plan Redux note).
        public const int MaxNodes = 9;

        private static GameInstance Game => GameManager.Instance?.Game;

        // The vessel's nodes, earliest first.
        public static List<ManeuverNodeData> Nodes(VesselComponent vessel)
        {
            var list = vessel == null ? null : Game?.SpaceSimulation?.Maneuvers?.GetNodesForVessel(vessel.GlobalId);
            return list == null ? new List<ManeuverNodeData>() : list.OrderBy(n => n.Time).ToList();
        }

        // The predicted trajectory patch that holds a time, after the planned nodes. Null when there is none.
        public static IKeplerPatch PatchAfter(VesselComponent vessel, double ut)
        {
            var solver = vessel?.Orbiter?.ManeuverPlanSolver;
            var list = solver?.PatchedConicsList;
            if (list == null || list.Count == 0) return null;
            solver.FindPatchContainingUt(ut, list, out IPatchedOrbit patch, out int _);
            return patch as PatchedConicsOrbit;
        }

        // Burn is in node coordinates: x radial out, y normal, z prograde.
        public static void Create(VesselComponent vessel, double ut, Vector3d burn, Action<ManeuverNodeData> done, Action<string> fail)
        {
            Runner.Instance.StartCoroutine(CreateRoutine(vessel, ut, burn, done, fail));
        }

        private static IEnumerator CreateRoutine(VesselComponent vessel, double ut, Vector3d burn, Action<ManeuverNodeData> done, Action<string> fail)
        {
            var maneuvers = Game?.SpaceSimulation?.Maneuvers;
            if (vessel == null || maneuvers == null) { fail("No active vessel"); yield break; }

            var existing = Nodes(vessel);
            if (existing.Count >= MaxNodes) { fail($"Too many nodes (the game allows {MaxNodes})"); yield break; }

            double now = Game.UniverseModel.UniverseTime;
            if (ut < now + 1) ut = now + 1;

            bool onManeuver = existing.Count > 0;
            if (onManeuver && ut < existing[existing.Count - 1].Time + 1) { fail("A new node must come after the last node"); yield break; }

            IKeplerPatch patch = null;
            if (onManeuver)
            {
                patch = PatchAfter(vessel, ut);
                if (patch == null) { fail("The planned path does not reach that time"); yield break; }
            }

            var node = new ManeuverNodeData(vessel.GlobalId, onManeuver, ut);
            bool ok = true;
            try
            {
                node.InitializeTransform();
                if (patch is PatchedConicsOrbit conics) node.SetManeuverState(conics);
                node.BurnVector = burn;
                maneuvers.AddNodeToVessel(node);
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not create the node: " + e);
                // AddNode stores the node before finishing it; do not leave a half-built one behind.
                try { maneuvers.RemoveNodesFromVessel(vessel.GlobalId, new List<ManeuverNodeData> { node }); }
                catch (Exception) { /* it was never added */ }
                ok = false;
            }

            if (!ok) { fail("The game refused the node (see the log)"); yield break; }

            // The game works out the burn duration over the next few physics steps.
            for (int i = 0; i < 20 && node.BurnDuration <= 0; i++) yield return new WaitForFixedUpdate();
            yield return new WaitForFixedUpdate();

            // The predicted path is recalculated in a later frame; wait for it before anything reads it.
            for (int i = 0; i < 3; i++) yield return null;
            for (int i = 0; i < 60 && PatchAfter(vessel, node.Time + 1) == null; i++) yield return null;
            if (PatchAfter(vessel, node.Time + 1) == null)
                HamiltonPlugin.Log.LogWarning($"Hamilton: no predicted path after the node ({vessel.Orbiter?.ManeuverPlanSolver?.PatchedConicsList?.Count ?? -1} patches)");

            RefreshMapGizmo(node);
            done(node);
        }

        public static void Remove(VesselComponent vessel, ManeuverNodeData node)
        {
            if (vessel == null || node == null) return;
            try
            {
                Game.SpaceSimulation.Maneuvers.RemoveNodesFromVessel(vessel.GlobalId, new List<ManeuverNodeData> { node });
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not remove a node: " + e.Message);
            }
        }

        public static void ClearAll(VesselComponent vessel)
        {
            var nodes = Nodes(vessel);
            if (nodes.Count == 0) return;
            try
            {
                Game.SpaceSimulation.Maneuvers.RemoveNodesFromVessel(vessel.GlobalId, nodes);
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not clear the nodes: " + e.Message);
            }
        }

        // Adds to a node's burn, in node coordinates (radial, normal, prograde).
        public static void Nudge(VesselComponent vessel, ManeuverNodeData node, Vector3d change)
        {
            var plan = vessel?.SimulationObject?.ManeuverPlan;
            if (plan == null || node == null) return;
            try
            {
                plan.UpdateChangeOnNode(node, new Vector3((float)change.x, (float)change.y, (float)change.z));
                plan.UpdateNodeDetails(node);
                RefreshMapGizmo(node);
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not change the node: " + e.Message);
            }
        }

        // Sets a node's time and whole burn.
        public static void Move(VesselComponent vessel, ManeuverNodeData node, double ut, Vector3d burn)
        {
            var plan = vessel?.SimulationObject?.ManeuverPlan;
            if (plan == null || node == null) return;
            try
            {
                if (Math.Abs(ut - node.Time) > 0.01) plan.UpdateTimeOnNode(node, ut);
                Vector3d change = burn - node.BurnVector;
                plan.UpdateChangeOnNode(node, new Vector3((float)change.x, (float)change.y, (float)change.z));
                plan.UpdateNodeDetails(node);
                RefreshMapGizmo(node);
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not move the node: " + e.Message);
            }
        }

        // The map view only picks up a node added or changed from code once told to (Flight Plan Redux).
        private static void RefreshMapGizmo(ManeuverNodeData node)
        {
            try
            {
                MapCore mapCore = null;
                if (Game.Map.TryGetMapCore(out mapCore) && mapCore?.map3D?.ManeuverManager != null)
                {
                    mapCore.map3D.ManeuverManager.GetNodeDataForVessels();
                    mapCore.map3D.ManeuverManager.UpdatePositionForGizmo(node.NodeID);
                }
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not refresh the map marker: " + e.Message);
            }
        }
    }
}
