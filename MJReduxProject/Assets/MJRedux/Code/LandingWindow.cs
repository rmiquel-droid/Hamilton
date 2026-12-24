using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Settings and Land button for the landing pilot.
    public static class LandingWindow
    {
        private static GameObject _window;
        private static TextField _speed;
        private static Toggle _gear, _autoWarp;
        private static Button _land, _abort;
        private static Label _status;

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
            var shell = new AppShell { Title = "Landing" };
            shell.style.width = 320;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            body.Add(GameUi.InputRow("Touchdown speed (m/s)", "2", out _, out _speed));
            _gear = GameUi.CheckBox("Deploy gear", true);
            body.Add(_gear);
            _autoWarp = GameUi.CheckBox("Auto-warp", NodePanel.AutoWarp);
            _autoWarp.RegisterValueChangedCallback(e => NodePanel.AutoWarp = e.newValue);
            body.Add(_autoWarp);

            _land = GameUi.ActionButton("Land", Land);
            _abort = GameUi.ActionButton("Abort", () => { Runner.Halt(); NodePanel.Say("Aborted"); });
            body.Add(GameUi.ButtonRow(_land, _abort));

            _status = GameUi.WrappedLabel();
            _status.style.minHeight = 30;
            body.Add(_status);

            _window = GameUi.Show(shell, "MJRedux_Landing");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static void Refresh()
        {
            if (_window == null) return;
            bool running = Runner.Active != null;
            _land.SetEnabled(!running && VesselControl.Vessel() != null);
            _abort.SetEnabled(running);
            _autoWarp.SetValueWithoutNotify(NodePanel.AutoWarp);
            _status.text = Runner.Message;
        }

        private static void Land()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }
            if (!ManeuverPlannerWindow.TryParse(_speed.value, out double speed)) { NodePanel.Say("Type a number first"); return; }
            if (speed < 0.5 || speed > 10) { NodePanel.Say("The touchdown speed must be between 0.5 and 10 m/s"); return; }

            string error = LandingPilot.Check(vessel);
            if (error != null) { NodePanel.Say(error); return; }
            Runner.Run(new LandingPilot(speed, _gear.value, () => NodePanel.AutoWarp));
        }
    }
}
