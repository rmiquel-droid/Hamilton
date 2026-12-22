using System.Globalization;
using KSP.Sim;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Operations on the ship's own orbit. Anything involving a target is in the Target Planner.
    public static class ManeuverPlannerWindow
    {
        private static readonly string[] OpNames =
        {
            "Circularize at Ap", "Circularize at Pe", "Set Pe (at Ap)", "Set Ap (at Pe)",
            "Incl. at AN", "Incl. at DN"
        };

        private static readonly Op[] Ops =
        {
            Op.CircularizeAp, Op.CircularizePe, Op.SetPe, Op.SetAp,
            Op.InclinationAN, Op.InclinationDN
        };

        private static GameObject _window;
        private static DropdownField _op;
        private static VisualElement _inputRow;
        private static Label _inputLabel;
        private static TextField _input;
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
            var shell = new AppShell { Title = "Maneuver Planner" };
            shell.style.width = 400;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _op = new DropdownField("Operation", new System.Collections.Generic.List<string>(OpNames), 0);
            _op.RegisterValueChangedCallback(_ => UpdateInput());
            body.Add(_op);

            _inputRow = GameUi.InputRow("", "100", out _inputLabel, out _input);
            body.Add(_inputRow);

            _panel = new NodePanel(body, CreateNode);

            _window = GameUi.Show(shell, "MJRedux_ManeuverPlanner");
            shell.schedule.Execute(() => { if (_window != null) _panel.Refresh(); }).Every(250);
            UpdateInput();
            _panel.Refresh();
        }

        private static bool NeedsInput(Op op) => op == Op.SetPe || op == Op.SetAp || op == Op.InclinationAN || op == Op.InclinationDN;

        private static void UpdateInput()
        {
            var op = Ops[_op.index];
            _inputRow.style.display = NeedsInput(op) ? DisplayStyle.Flex : DisplayStyle.None;
            _inputLabel.text = op == Op.SetPe || op == Op.SetAp ? "Altitude (km)" : "Inclination (°)";
        }

        public static bool TryParse(string text, out double value) =>
            double.TryParse(text.Trim().Replace(',', '.'), NumberStyles.Float, CultureInfo.InvariantCulture, out value);

        private static void CreateNode()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }

            var op = Ops[_op.index];
            double value = 0;
            if (NeedsInput(op) && !TryParse(_input.value, out value)) { NodePanel.Say("Type a number first"); return; }
            if (!PlanStart.Get(vessel, out IKeplerPatch orbit, out double startUT)) { NodePanel.Say("Cannot find the path after the last node"); return; }

            string error = OrbitMath.Plan(op, orbit, startUT, value, null, out var plan);
            if (error != null) { NodePanel.Say(error); return; }

            MJReduxPlugin.Log.LogInfo($"MJRedux TEST plan: {op} value {value} in {plan.UT - VesselControl.UT:N0} s, burn x{plan.Burn.x:N2} y{plan.Burn.y:N2} z{plan.Burn.z:N2} m/s");
            Runner.Run(new PlanController(vessel, plan));
        }
    }
}
