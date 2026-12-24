using System;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Settings and Land button for the landing pilot.
    public static class LandingWindow
    {
        private static GameObject _window;
        private static TextField _speed, _latitude, _longitude;
        private static Button _pick, _clear;
        private static int _shown;
        private static Toggle _gear, _autoWarp;
        private static Button _land, _abort;
        private static Label _status;

        public static bool IsOpen => _window != null;

        public static void SetOpen(bool open)
        {
            if (open && _window == null) Create();
            else if (!open && _window != null)
            {
                UnityEngine.Object.Destroy(_window);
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

            body.Add(GameUi.InputRow("Target latitude", "", out _, out _latitude));
            body.Add(GameUi.InputRow("Target longitude", "", out _, out _longitude));
            _pick = GameUi.ActionButton("Pick on map", LandingTarget.Pick);
            _clear = GameUi.ActionButton("Clear target", LandingTarget.Clear);
            body.Add(GameUi.ButtonRow(_pick, _clear));
            _shown = -1; // fill the fields from the current target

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
            LandingTarget.Refresh();
            if (_shown != LandingTarget.Changes)
            {
                _shown = LandingTarget.Changes;
                bool has = LandingTarget.Body != null;
                _latitude.value = has ? LandingTarget.Latitude.ToString("F4") : "";
                _longitude.value = has ? LandingTarget.Longitude.ToString("F4") : "";
            }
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

            bool air = vessel.mainBody.hasAtmosphere;
            LandingTarget.CancelPick();

            // Empty fields: no target. Typed values count for the body the ship is at.
            bool aimed = _latitude.value.Trim() != "" || _longitude.value.Trim() != "";
            double latitude = 0, longitude = 0;
            if (aimed)
            {
                if (!ManeuverPlannerWindow.TryParse(_latitude.value, out latitude) || !ManeuverPlannerWindow.TryParse(_longitude.value, out longitude)
                    || latitude < -90 || latitude > 90 || longitude < -360 || longitude > 360)
                {
                    NodePanel.Say("Type both a latitude and a longitude, or clear both");
                    return;
                }
                string name = vessel.mainBody.bodyName;
                bool picked = LandingTarget.Body != null && _latitude.value == LandingTarget.Latitude.ToString("F4")
                    && _longitude.value == LandingTarget.Longitude.ToString("F4");
                if (picked && LandingTarget.Body != name) { NodePanel.Say($"The target is on {LandingTarget.Body}, the ship is at {name}"); return; }
                if (picked) { latitude = LandingTarget.Latitude; longitude = LandingTarget.Longitude; }
                else LandingTarget.Set(name, latitude, longitude);
            }
            string error = air ? AtmoLandingPilot.Check(vessel, aimed) : LandingPilot.Check(vessel);
            if (error != null) { NodePanel.Say(error); return; }
            Func<bool> warp = () => NodePanel.AutoWarp;
            Runner.Run(air ? (Controller)new AtmoLandingPilot(speed, _gear.value, warp, aimed, latitude, longitude)
                : new LandingPilot(speed, _gear.value, warp, aimed, latitude, longitude));
        }
    }
}
