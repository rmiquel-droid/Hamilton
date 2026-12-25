using KSP.Sim;
using KSP.Sim.impl;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Everything that needs a target: transfer, matching planes, matching velocity.
    public static class TargetPlannerWindow
    {
        private static readonly string[] OpNames = { "Hohmann transfer", "Match planes", "Match velocity", "Course correction", "Rendezvous", "Planetary transfer" };
        private static readonly string[] NodeChoices = { "Earliest", "Ascending node", "Descending node" };

        private static GameObject _window;
        private static DropdownField _op, _where;
        private static VisualElement _hohmann, _moonRow, _vesselRow;
        private static Button _execute;
        private static TextField _moonAlt, _approach;
        private static Toggle _retrograde, _circularize;
        private static Label _targetName;
        private static NodePanel _panel;

        public static bool IsOpen => _window != null;

        public static void SetOpen(bool open)
        {
            if (open && _window == null) Create();
            else if (!open && _window != null)
            {
                Object.Destroy(_window);
                _window = null;
            }
        }

        private static void Create()
        {
            var shell = new AppShell { Title = "Target Planner" };
            shell.style.width = 400;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _targetName = GameUi.WrappedLabel();
            body.Add(_targetName);

            _op = new DropdownField("Operation", new System.Collections.Generic.List<string>(OpNames), 0);
            _op.RegisterValueChangedCallback(_ => { if (_op.index == 5) TransferDefaults(); UpdateOptions(); });
            body.Add(_op);

            _where = new DropdownField("Burn at", new System.Collections.Generic.List<string>(NodeChoices), 0);
            body.Add(_where);

            _hohmann = new VisualElement();
            _moonRow = GameUi.InputRow("Periapsis at target (km)", "30", out _, out _moonAlt);
            _vesselRow = GameUi.InputRow("Closest approach (m)", "200", out _, out _approach);
            _retrograde = GameUi.CheckBox("Retrograde arrival", false);
            _circularize = GameUi.CheckBox("Circularize at arrival", false);
            _hohmann.Add(_moonRow);
            _hohmann.Add(_vesselRow);
            _hohmann.Add(_retrograde);
            _hohmann.Add(_circularize);
            _execute = GameUi.ActionButton("Execute transfer", () => PlanTransfer(true));
            _hohmann.Add(GameUi.ButtonRow(_execute));
            body.Add(_hohmann);

            _panel = new NodePanel(body, CreateNode);

            _window = GameUi.Show(shell, "MJRedux_TargetPlanner");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static void Refresh()
        {
            if (_window == null) return;
            var target = VesselControl.Vessel()?.TargetObject;
            _targetName.text = target == null ? "No target selected. Pick one on the map." : "Target: " + target.DisplayName;
            UpdateOptions();
            _execute.SetEnabled(VesselControl.Vessel() != null && Runner.Active == null);
            _panel.Refresh();
        }

        // A body target takes a periapsis and a side; a vessel target takes a closest approach.
        private static void UpdateOptions()
        {
            _where.style.display = _op.index == 1 ? DisplayStyle.Flex : DisplayStyle.None;
            bool correct = _op.index == 3, transfer = _op.index == 5;
            _panel.CreateText = _op.index == 4 ? "Rendezvous" : transfer ? "Plan transfer" : "Create node";
            _hohmann.style.display = _op.index == 0 || correct || transfer ? DisplayStyle.Flex : DisplayStyle.None;
            _execute.parent.style.display = transfer ? DisplayStyle.Flex : DisplayStyle.None;
            _circularize.style.display = correct ? DisplayStyle.None : DisplayStyle.Flex;
            bool moon = VesselControl.Vessel()?.TargetObject?.IsCelestialBody ?? false;
            _moonRow.style.display = moon ? DisplayStyle.Flex : DisplayStyle.None;
            _vesselRow.style.display = moon ? DisplayStyle.None : DisplayStyle.Flex;
            _retrograde.style.display = moon ? DisplayStyle.Flex : DisplayStyle.None;
            if (!transfer) return;

            // The destination is always a body; the return from a moon needs no target and is always prograde.
            var vessel = VesselControl.Vessel();
            bool fromMoon = vessel != null && TransferPilot.AtMoon(vessel.mainBody);
            _moonRow.style.display = DisplayStyle.Flex;
            _vesselRow.style.display = DisplayStyle.None;
            _retrograde.style.display = fromMoon ? DisplayStyle.None : DisplayStyle.Flex;
        }

        // A periapsis just above the destination's air, and circularize on.
        private static void TransferDefaults()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || TransferPilot.Destination(vessel, out var destination) != null) return;
            _moonAlt.value = destination.hasAtmosphere ? (destination.atmosphereDepth / 1000 + 10).ToString("F0") : "30";
            _circularize.value = true;
        }

        private static void PlanTransfer(bool execute)
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }
            if (!ManeuverPlannerWindow.TryParse(_moonAlt.value, out double km)) { NodePanel.Say("Type a number first"); return; }
            if (km < 0) { NodePanel.Say("The distance cannot be negative"); return; }
            string error = TransferPilot.Destination(vessel, out var destination)
                ?? TransferPilot.Check(vessel, destination, km * 1000, _circularize.value, execute);
            if (error != null) { NodePanel.Say(error); return; }
            Runner.Run(new TransferPilot(vessel, destination, km * 1000, _retrograde.value, _circularize.value, execute,
                () => NodePanel.AutoWarp));
        }

        // The orbit of the selected target, or null.
        internal static IKeplerPatch TargetOrbit(VesselComponent vessel)
        {
            var target = vessel?.TargetObject;
            if (target == null) return null;
            if (target.IsCelestialBody) return target.CelestialBody?.Orbit;
            if (target.IsVessel) return target.Vessel?.Orbit;
            if (target.IsPart) return target.Part?.PartOwner?.SimulationObject?.Vessel?.Orbit;
            return null;
        }

        private static void CreateNode()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }
            if (_op.index == 5) { PlanTransfer(false); return; }
            var target = TargetOrbit(vessel);
            if (target == null) { NodePanel.Say("Select a target first"); return; }

            if (_op.index == 0 || _op.index == 3) { PlanHohmann(vessel); return; }
            if (_op.index == 4) { Runner.Run(new Rendezvous(() => NodePanel.AutoWarp)); return; }
            if (!PlanStart.Get(vessel, out IKeplerPatch orbit, out double startUT)) { NodePanel.Say("Cannot find the path after the last node"); return; }

            PlannedBurn plan;
            string error;
            if (_op.index == 2)
            {
                if (vessel.TargetObject.IsCelestialBody) { NodePanel.Say("Match velocity needs a vessel target"); return; }
                error = OrbitMath.MatchVelocity(orbit, startUT, target, out plan);
            }
            else if (_where.index == 0)
            {
                error = OrbitMath.MatchPlanesEarliest(orbit, startUT, target, out plan);
            }
            else
            {
                error = OrbitMath.Plan(_where.index == 1 ? Op.MatchPlanesAN : Op.MatchPlanesDN, orbit, startUT, 0, target, out plan);
            }

            if (error != null) { NodePanel.Say(error); return; }
            MJReduxPlugin.Log.LogInfo($"MJRedux TEST plan: {plan.Text} in {plan.UT - VesselControl.UT:N0} s");
            Runner.Run(new PlanController(vessel, plan));
        }

        private static void PlanHohmann(VesselComponent vessel)
        {
            double moonKm = 30, approach = 200;
            bool moon = vessel.TargetObject.IsCelestialBody;
            if (moon ? !ManeuverPlannerWindow.TryParse(_moonAlt.value, out moonKm) : !ManeuverPlannerWindow.TryParse(_approach.value, out approach))
            {
                NodePanel.Say("Type a number first");
                return;
            }
            if (moonKm < 0 || approach < 0) { NodePanel.Say("The distance cannot be negative"); return; }
            Runner.Run(new HohmannPlanner(vessel, moonKm * 1000, approach, _retrograde.value, _circularize.value, _op.index == 3));
        }
    }
}
