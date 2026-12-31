using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace Hamilton
{
    // The one Hamilton window: Go (the ship flies), Plan (only nodes change), Info (read only), and a bar at the
    // bottom with status, auto-warp and Abort. While an autopilot flies it shrinks to its progress.
    internal static class MainWindow
    {
        public const string AppButtonId = "BTN-Hamilton";
        private static readonly string[] TabNames = { "Go", "Plan", "Info" };

        private static GameObject _window;
        private static VisualElement _full, _progress;
        private static readonly VisualElement[] _pages = new VisualElement[3];
        private static readonly Button[] _tabs = new Button[3];
        private static Label _header, _node, _title, _stages, _status;
        private static Button _abort, _expand;
        private static Toggle _autoWarp, _autoStage, _deploy;
        private static GoTab _go;
        private static PlanTab _plan;
        private static InfoPanel _info;
        private static int _tab;

        private static Controller _flying;     // the autopilot the window shrinks for
        private static string _flyingTitle;
        private static bool _expanded;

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

        // Stops everything and closes the windows (campaign unload).
        public static void CloseAll()
        {
            Runner.Halt();
            ArrivalWatch.Cancel();
            _flying = null;
            InfoPanel.ClosePopOut();
            SetOpen(false);
        }

        // Starts an autopilot and shrinks the window to its progress.
        public static void Fly(string title, Controller controller)
        {
            _flying = controller;
            _flyingTitle = title;
            _expanded = false;
            Runner.Message = "";
            Runner.Run(controller);
            Refresh();
        }

        private static void Create()
        {
            var shell = new AppShell { Title = "Hamilton" };
            shell.style.width = 420;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _full = new VisualElement();
            body.Add(_full);
            _header = GameUi.WrappedLabel();
            _full.Add(_header);
            _node = GameUi.WrappedLabel();
            _full.Add(_node);

            for (int i = 0; i < TabNames.Length; i++)
            {
                int index = i;
                _tabs[i] = GameUi.ActionButton(TabNames[i], () => { _tab = index; Refresh(); });
                _pages[i] = new VisualElement();
            }
            _full.Add(GameUi.ButtonRow(_tabs));
            foreach (var page in _pages) _full.Add(page);
            _go = new GoTab(_pages[0]);
            _plan = new PlanTab(_pages[1]);
            _info = new InfoPanel(_pages[2]);
            _pages[2].Add(GameUi.ButtonRow(GameUi.ActionButton("Pop out", InfoPanel.PopOut)));

            _progress = new VisualElement();
            body.Add(_progress);
            _title = GameUi.WrappedLabel();
            _progress.Add(_title);
            _stages = GameUi.WrappedLabel();
            _progress.Add(_stages);
            _expand = GameUi.ActionButton("Show the whole window", () => { _expanded = true; Refresh(); });
            _progress.Add(GameUi.ButtonRow(_expand));

            _status = GameUi.WrappedLabel();
            _status.style.minHeight = 30;
            _status.style.marginTop = 6;
            body.Add(_status);

            _autoWarp = GameUi.CheckBox("Auto-warp", Runner.AutoWarp);
            _autoWarp.RegisterValueChangedCallback(e => Runner.AutoWarp = e.newValue);
            _autoWarp.style.marginRight = 12;
            _autoStage = GameUi.CheckBox("Auto-stage", Runner.AutoStage);
            _autoStage.RegisterValueChangedCallback(e => Runner.AutoStage = e.newValue);
            _autoStage.style.flexGrow = 1;
            _abort = GameUi.ActionButton("Abort", () => { Runner.Halt(); Runner.Message = "Aborted"; Refresh(); });
            _abort.style.width = 100;
            _abort.style.flexShrink = 0;
            // The game's default label width would push Abort out of the window.
            _autoWarp.labelElement.style.minWidth = _autoStage.labelElement.style.minWidth = 0;
            // On its own line, under the tabs, so it covers both Go and Plan's Execute buttons.
            _deploy = GameUi.CheckBox("Deploy in orbit (fairing, panels, antennas)", Runner.DeployInOrbit);
            _deploy.RegisterValueChangedCallback(e => Runner.DeployInOrbit = e.newValue);
            _deploy.labelElement.style.minWidth = 0;
            body.Add(_deploy);
            var bar = new VisualElement();
            bar.style.flexDirection = FlexDirection.Row;
            bar.style.alignItems = Align.Center;
            bar.Add(_autoWarp);
            bar.Add(_autoStage);
            bar.Add(_abort);
            body.Add(bar);

            GameUi.Compact(body);
            foreach (var child in body.Children()) child.style.flexShrink = 0;   // squeezed children spill out of the frame
            _window = GameUi.Show(shell, "Hamilton_Main");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static void Refresh()
        {
            if (_window == null) return;
            LandingTarget.Refresh();

            bool running = Runner.Active != null;
            bool shrunk = running && Runner.Active == _flying && !_expanded;
            _full.style.display = shrunk ? DisplayStyle.None : DisplayStyle.Flex;
            _progress.style.display = shrunk ? DisplayStyle.Flex : DisplayStyle.None;
            _status.text = Runner.Message;
            _autoWarp.SetValueWithoutNotify(Runner.AutoWarp);
            _autoStage.SetValueWithoutNotify(Runner.AutoStage);
            _deploy.SetValueWithoutNotify(Runner.DeployInOrbit);
            _abort.SetEnabled(running);

            if (shrunk)
            {
                _title.text = "Flying: " + _flyingTitle;
                _stages.text = Progress(_flying);
                _stages.style.display = _flying.Stages == null ? DisplayStyle.None : DisplayStyle.Flex;
                return;
            }

            var vessel = VesselControl.Vessel();
            var target = vessel?.TargetObject;
            _header.text = vessel == null ? "No active vessel"
                : $"{vessel.mainBody.bodyName}, {vessel.Situation}. " + (target == null ? "No target" : "Target: " + target.DisplayName);
            var nodes = NodeTools.Nodes(vessel);
            _node.text = nodes.Count == 0 ? "No maneuver nodes"
                : $"Next node in {Fmt.Time(nodes[0].Time - VesselControl.UT)}: {nodes[0].BurnVector.magnitude:N1} m/s, burn {nodes[0].BurnDuration:N0} s ({nodes.Count} total)";

            for (int i = 0; i < _pages.Length; i++)
            {
                _pages[i].style.display = i == _tab ? DisplayStyle.Flex : DisplayStyle.None;
                GameUi.Highlight(_tabs[i], i == _tab);
            }
            if (_tab == 0) _go.Refresh();
            else if (_tab == 1) _plan.Refresh();
            else _info.Refresh();
        }

        // Done steps grey, the one under way bright, the rest dim.
        private static string Progress(Controller controller)
        {
            var stages = controller.Stages;
            if (stages == null) return "";
            var parts = new string[stages.Length];
            for (int i = 0; i < stages.Length; i++)
                parts[i] = i < controller.StageIndex ? $"<color=#7fbf7f>{stages[i]}</color>"
                    : i == controller.StageIndex ? $"<b>[{stages[i]}]</b>"
                    : $"<color=#777b85>{stages[i]}</color>";
            return string.Join("  ", parts);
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
                HamiltonPlugin.Log.LogWarning("Hamilton could not reset the app bar button: " + e.Message);
            }
        }
    }
}
