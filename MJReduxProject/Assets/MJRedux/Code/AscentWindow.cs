using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Settings and Launch button for the ascent pilot.
    public static class AscentWindow
    {
        private static GameObject _window;
        private static TextField _altitude, _inclination, _turnStart, _turnEnd, _turnShape;
        private static Toggle _autoStage, _autoWarp;
        private static Button _launch, _toTarget, _abort;
        private static Label _status, _target;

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
            var shell = new AppShell { Title = "Ascent" };
            shell.style.width = 320;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _altitude = Row(body, "Orbit altitude (km)", "100");
            _inclination = Row(body, "Inclination (°)", "0");
            _turnStart = Row(body, "Turn start (km)", "2");
            _turnEnd = Row(body, "Turn end (km)", "51");
            _turnShape = Row(body, "Turn shape", "0.75");

            _autoStage = GameUi.CheckBox("Auto-stage", true);
            body.Add(_autoStage);
            _autoWarp = GameUi.CheckBox("Auto-warp", NodePanel.AutoWarp);
            _autoWarp.RegisterValueChangedCallback(e => NodePanel.AutoWarp = e.newValue);
            body.Add(_autoWarp);
            _target = GameUi.WrappedLabel();
            body.Add(_target);
            _toTarget = GameUi.ActionButton("Launch to target", LaunchTo);
            body.Add(GameUi.ButtonRow(_toTarget));


            _launch = GameUi.ActionButton("Launch", Launch);
            _abort = GameUi.ActionButton("Abort", () => { Runner.Halt(); NodePanel.Say("Aborted"); });
            body.Add(GameUi.ButtonRow(_launch, _abort));

            _status = GameUi.WrappedLabel();
            _status.style.minHeight = 30;
            body.Add(_status);

            _window = GameUi.Show(shell, "MJRedux_Ascent");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static TextField Row(VisualElement body, string text, string value)
        {
            body.Add(GameUi.InputRow(text, value, out _, out var field));
            return field;
        }

        private static void Refresh()
        {
            if (_window == null) return;
            bool running = Runner.Active != null;
            _launch.SetEnabled(!running && VesselControl.Vessel() != null);
            _abort.SetEnabled(running);
            var target = VesselControl.Vessel()?.TargetObject;
            _target.text = target == null ? "No target selected" : "Target: " + target.DisplayName;
            _toTarget.SetEnabled(!running && target != null);
            _autoWarp.SetValueWithoutNotify(NodePanel.AutoWarp);
            _status.text = Runner.Message;
        }

        private static void Launch()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }
            if (!Read(out var set)) return;

            string error = AscentPilot.Check(vessel, set);
            if (error != null) { NodePanel.Say(error); return; }
            Runner.Run(new AscentPilot(set, () => NodePanel.AutoWarp));
        }

        private static void LaunchTo()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { NodePanel.Say("No active vessel"); return; }
            if (!Read(out var set)) return;

            string error = LaunchToTarget.Check(vessel, set);
            if (error != null) { NodePanel.Say(error); return; }
            Runner.Run(new LaunchToTarget(set, () => NodePanel.AutoWarp));
        }

        private static bool Read(out AscentSettings set)
        {
            set = new AscentSettings { AutoStage = _autoStage.value };
            if (!ManeuverPlannerWindow.TryParse(_altitude.value, out set.TargetKm)
                || !ManeuverPlannerWindow.TryParse(_inclination.value, out set.Inclination)
                || !ManeuverPlannerWindow.TryParse(_turnStart.value, out set.TurnStartKm)
                || !ManeuverPlannerWindow.TryParse(_turnEnd.value, out set.TurnEndKm)
                || !ManeuverPlannerWindow.TryParse(_turnShape.value, out set.TurnShape))
            {
                NodePanel.Say("Type a number in every field");
                return false;
            }
            return true;
        }
    }
}
