using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // The small main window: one button per module. Each module opens its own small window.
    public static class Launcher
    {
        public const string AppButtonId = "BTN-MJRedux";
        private static GameObject _window;

        public static void SetOpen(bool open)
        {
            if (open && _window == null) Create();
            else if (!open && _window != null)
            {
                Object.Destroy(_window);
                _window = null;
                SetAppButtonOff();
            }
        }

        // Closes the launcher and every module window (campaign unload).
        public static void CloseAll()
        {
            Runner.Halt();
            ArrivalWatch.Cancel();
            OrbitalInfoWindow.SetOpen(false);
            ManeuverPlannerWindow.SetOpen(false);
            TargetPlannerWindow.SetOpen(false);
            ManeuverManagerWindow.SetOpen(false);
            AscentWindow.SetOpen(false);
            LandingWindow.SetOpen(false);
            SetOpen(false);
        }

        private static void Create()
        {
            var shell = new AppShell { Title = "MJRedux" };
            shell.style.width = 190;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            body.Add(GameUi.ActionButton("Orbital Info", () => OrbitalInfoWindow.SetOpen(!OrbitalInfoWindow.IsOpen)));
            body.Add(GameUi.ActionButton("Ascent", () => AscentWindow.SetOpen(!AscentWindow.IsOpen)));
            body.Add(GameUi.ActionButton("Landing", () => LandingWindow.SetOpen(!LandingWindow.IsOpen)));
            body.Add(GameUi.ActionButton("Maneuver Planner", () => ManeuverPlannerWindow.SetOpen(!ManeuverPlannerWindow.IsOpen)));

            body.Add(GameUi.ActionButton("Target Planner", () => TargetPlannerWindow.SetOpen(!TargetPlannerWindow.IsOpen)));
            body.Add(GameUi.ActionButton("Maneuver Manager", () => ManeuverManagerWindow.SetOpen(!ManeuverManagerWindow.IsOpen)));

            _window = GameUi.Show(shell, "MJRedux_Launcher");
        }

        // AppbarBackend is internal to the game, so it is reached by reflection (same trick as Alarmy).
        // If the game changes it, the button light just stays on.
        private static void SetAppButtonOff()
        {
            try
            {
                const System.Reflection.BindingFlags all = System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic
                    | System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.Instance;
                var type = System.Type.GetType("Redux.UI.AppBar.AppbarBackend, Ksp2Redux");
                var instance = type?.GetProperty("Instance", all)?.GetValue(null);
                type?.GetMethod("SetFlightButtonState", all)?.Invoke(instance, new object[] { AppButtonId, false });
            }
            catch (System.Exception e)
            {
                MJReduxPlugin.Log.LogWarning("MJRedux could not reset the app bar button: " + e.Message);
            }
        }
    }
}
