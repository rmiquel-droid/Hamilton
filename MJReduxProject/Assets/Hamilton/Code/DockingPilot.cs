using System;
using System.Reflection;
using KSP.Modules;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.State;
using UnityEngine;

namespace Hamilton
{
    // Docks to a ship nearby: controls from our own port, turns it to face theirs, and moves over on RCS. Gets onto
    // the line in front of their port first, going around their ship if it starts beside or behind it.
    internal class DockingPilot : Controller
    {
        public const double Range = 500;        // m; farther than this is a rendezvous first
        private const double Clear = 30;        // m from their port's axis when going around their ship
        private const double Standoff = 15;     // m in front of their port where the straight approach starts
        private const double AlignDeg = 3;      // no translation while the nose is further off than this
        private const double MaxSpeed = 1;      // m/s while moving into place; faster costs monopropellant
        private const double TouchSpeed = 0.2;  // m/s at contact
        private const double FullThrustError = 0.3; // m/s of velocity error that asks for full RCS
        private const double DeadBand = 0.05;   // m/s of velocity error left alone, to save monopropellant
        private const double GiveUp = 900;      // s of game time

        private VesselComponent _vessel, _target;
        private PartComponent _own, _theirs;
        private bool _rcsBefore;
        private VesselBehavior _hooked;
        private Vector3d _push;
        private double _startUT = double.NaN, _nextLogUT;

        public static string Check(VesselComponent vessel)
        {
            var target = TargetVessel(vessel);
            if (target == null) return "Target a ship or one of its docking ports";
            if (vessel.LandedOrSplashed) return "Already on the ground";
            if (NodeTools.Nodes(vessel).Count > 0) return "Clear the maneuver nodes first";
            string missing = Equipment(vessel);
            if (missing != null) return missing;
            double distance = (vessel.Orbit.GetRelativePositionAtUTZup(VesselControl.UT)
                - target.Orbit.GetRelativePositionAtUTZup(VesselControl.UT)).magnitude;
            if (distance > Range) return $"{Fmt.Dist(distance)} away: use Rendezvous first";
            return null;
        }

        // What the two ships lack to dock, or null. Also asked before a long flight that ends in docking.
        public static string Equipment(VesselComponent vessel)
        {
            var target = TargetVessel(vessel);
            if (target == null) return "Target a ship or one of its docking ports";
            if (Monopropellant(vessel) <= 0) return "No monopropellant for the RCS thrusters";
            var own = FreePort(vessel, null);
            if (own == null) return "This ship has no free docking port";
            return TheirPort(vessel, target, own) == null ? "The target has no free docking port of the same size" : null;
        }

        private static VesselComponent TargetVessel(VesselComponent vessel)
        {
            var target = vessel?.TargetObject;
            if (target == null) return null;
            if (target.IsVessel) return target.Vessel;
            if (target.IsPart) return target.Part?.PartOwner?.SimulationObject?.Vessel;
            return null;
        }

        private static double Monopropellant(VesselComponent vessel)
        {
            var id = VesselControl.Game.ResourceDefinitionDatabase.GetResourceIDFromName("MonoPropellant");
            return vessel.SimulationObject?.PartOwner?.ContainerGroup?.GetResourceStoredUnits(id) ?? 0;
        }

        private static Data_DockingNode Port(PartComponent part) =>
            part != null && part.TryGetModuleData<PartComponentModule_DockingNode, Data_DockingNode>(out var data) ? data : null;

        // The first unused docking port, of the same size as `like` when given.
        private static PartComponent FreePort(VesselComponent vessel, Data_DockingNode like)
        {
            var parts = vessel.SimulationObject?.PartOwner?.Parts;
            if (parts == null) return null;
            foreach (var part in parts)
                if (Fits(Port(part), like)) return part;
            return null;
        }

        private static bool Fits(Data_DockingNode port, Data_DockingNode like)
        {
            if (port == null || port.CurrentState != Data_DockingNode.DockingState.Ready) return false;
            if (like == null) return true;
            foreach (var type in port.NodeTypes)
                if (Array.IndexOf(like.NodeTypes, type) >= 0) return true;
            return false;
        }

        // The targeted port if one is targeted, else any that fits.
        private static PartComponent TheirPort(VesselComponent vessel, VesselComponent target, PartComponent own)
        {
            var picked = vessel.TargetObject.IsPart ? vessel.TargetObject.Part : null;
            if (picked != null && Port(picked) != null) return Fits(Port(picked), Port(own)) ? picked : null;
            return FreePort(target, Port(own));
        }

        public override void Update()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { End("No active vessel"); return; }

            // Docking merges the two ships, so this comes before any check of which ship is which.
            if (_own != null && Port(_own)?.CurrentState == Data_DockingNode.DockingState.Docked) { End("Docked"); return; }

            if (_vessel == null)
            {
                string reason = Check(vessel);
                if (reason != null) { End(reason); return; }
                _vessel = vessel;
                _target = TargetVessel(vessel);
                _own = FreePort(vessel, null);
                _theirs = TheirPort(vessel, _target, _own);
                _rcsBefore = vessel.IsRCSEnabled;
                _startUT = VesselControl.UT;
                VesselControl.StopWarp();
                VesselControl.SetThrottle(0);
                vessel.SetControlOwner(_own);
                _hooked = VesselControl.Game.ViewController.GetBehaviorIfLoaded(vessel);
                if (_hooked == null) { End("The ship is not loaded"); return; }
                _hooked.OnAutopilotUpdate += Write;
                SetRcs(vessel, true);
                Log($"start: {_own.PartName} to {_theirs.PartName} on {_target.DisplayName}");
                return;
            }
            if (vessel.GlobalId != _vessel.GlobalId) { End("The active vessel changed"); return; }
            if (_theirs.PartOwner?.SimulationObject?.Vessel == null) { End("The target is gone"); return; }
            if (Monopropellant(vessel) <= 1e-5) { End("Out of monopropellant"); return; }
            if (VesselControl.UT - _startUT > GiveUp) { End("Docking is taking too long: check for RCS fuel and thrusters"); return; }

            var frame = vessel.ControlTransform.coordinateSystem;
            Vector3d axis = frame.ToLocalVector(_theirs.transform.up).normalized;
            Vector3d offset = frame.ToLocalPosition(_own.transform.Position) - frame.ToLocalPosition(_theirs.transform.Position);
            Vector3d velocity = frame.ToLocalVector(vessel.TargetVelocity);

            double axial = Vector3d.Dot(offset, axis);
            Vector3d side = offset - axis * axial;
            double lateral = side.magnitude;

            // Nose against their port's axis, so the two faces meet.
            var wantedNose = _theirs.transform.up;
            wantedNose.vector = -wantedNose.vector;
            double off = Attitude.PointVector(vessel, wantedNose);

            Vector3d wanted;
            string doing;
            // Behind their port, or beside it at almost the same depth. At contact the two are about 1 m apart.
            if (lateral < Clear && (axial < -1 || (axial < 2 && lateral > 1.5)))
            {
                Vector3d out_ = lateral > 0.1 ? side / lateral : Vector3d.Cross(axis, new Vector3d(1, 0.3, 0.2)).normalized;
                wanted = out_ * MaxSpeed;
                doing = "Backing clear of their ship";
            }
            else if (axial < Standoff * 0.8 && lateral > 1)
            {
                wanted = Capped(axis * (Standoff - axial) * 0.2);
                doing = "Moving in front of their port";
            }
            else if (lateral > Math.Max(0.2, axial * 0.05))
            {
                wanted = Capped(-side * 0.15 + axis * (axial < Standoff ? 0 : (Standoff - axial) * 0.1));
                doing = "Lining up";
            }
            else
            {
                double closing = Math.Max(TouchSpeed, Math.Min(MaxSpeed, axial * 0.07));
                wanted = -axis * closing - side * 0.3;
                doing = "Closing";
            }

            Vector3d command = off >= 0 && off < AlignDeg ? (wanted - velocity) / FullThrustError : Vector3d.zero;
            if ((wanted - velocity).magnitude < DeadBand) command = Vector3d.zero;
            Translate(command);
            Status = $"{doing}: {axial:N1} m out, {lateral:N1} m aside";
            if (VesselControl.UT >= _nextLogUT)
            {
                _nextLogUT = VesselControl.UT + 5;
                Log($"{doing}: axial {axial:N1} lateral {lateral:N1} speed {velocity.magnitude:N2} off {off:N0}°");
            }
        }

        private static Vector3d Capped(Vector3d v) => v.magnitude > MaxSpeed ? v.normalized * MaxSpeed : v;

        // `local` is in the control frame of our port (y along the nose); -1 to 1 on each axis.
        private void Translate(Vector3d local) => _push = local;

        // The game clears the sideways input every frame, so it has to be written in this hook, which runs just
        // before the thrusters read it. The signs were measured in flight.
        private void Write(ref FlightCtrlState state, float deltaTime)
        {
            state.X = Mathf.Clamp((float)_push.x, -1, 1);
            state.Y = Mathf.Clamp((float)-_push.z, -1, 1);
            state.Z = Mathf.Clamp((float)_push.y, -1, 1);
        }

        // The setter is not public in the game.
        private static void SetRcs(VesselComponent vessel, bool on) =>
            typeof(VesselComponent).GetMethod("SetRCSEnabled", BindingFlags.Instance | BindingFlags.NonPublic | BindingFlags.Public)
                ?.Invoke(vessel, new object[] { on });

        private void End(string status)
        {
            Log("ended: " + status);
            if (_hooked != null) _hooked.OnAutopilotUpdate -= Write;
            _hooked = null;
            var vessel = VesselControl.Vessel();
            if (vessel != null && _vessel != null)
            {
                vessel.SetControlOwnerToDefault();
                SetRcs(vessel, _rcsBefore);
                VesselControl.SetSas(vessel, AutopilotMode.StabilityAssist);
            }
            Status = status;
            Finished = true;
        }

        public override void Stop()
        {
            Log("stopped by the user");
            End("Aborted");
        }

        private static void Log(string text) => HamiltonPlugin.Log.LogInfo("Hamilton dock " + text);
    }
}
