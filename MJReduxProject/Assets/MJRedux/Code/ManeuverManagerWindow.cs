using System;
using System.Collections.Generic;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;
using Object = UnityEngine.Object;

namespace MJRedux
{
    // Lists every maneuver node and edits the selected one: delta-v per axis, time, delete, fly up to it.
    public static class ManeuverManagerWindow
    {
        private static readonly double[] DvSteps = { 0.01, 0.1, 1, 10, 100 };
        private static readonly string[] DvStepNames = { "0.01 m/s", "0.1 m/s", "1 m/s", "10 m/s", "100 m/s" };
        private static readonly double[] TimeSteps = { 1, 10, 60, 600 };
        private static readonly string[] TimeStepNames = { "1 s", "10 s", "1 min", "10 min" };

        // The orbit after a node, as numbers, so it can be compared with what it was when editing started.
        private struct Result
        {
            public bool Ok;
            public string Body;
            public double Pe, Ap, Inc;
            public bool Open;
            public string Encounter;
        }

        private static GameObject _window;
        private static VisualElement _list, _editor;
        private static ScrollView _scroll;
        private static readonly List<Button> _rows = new List<Button>();
        private static readonly List<Button> _runButtons = new List<Button>();
        private static readonly List<Button> _deleteButtons = new List<Button>();
        private static DropdownField _dvStep, _timeStep;
        private static Label _progradeValue, _normalValue, _radialValue, _timeValue, _result, _status;
        private static Toggle _autoWarp;
        private static Button _abort;

        private static string _selected;        // node id, or null
        private static double _savedTime;
        private static Vector3d _savedBurn;
        private static Result _before;
        private static bool _edited;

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
            _rows.Clear();
            _runButtons.Clear();
            _deleteButtons.Clear();
            _selected = null;

            var shell = new AppShell { Title = "Maneuver Manager" };
            shell.style.width = 500;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _scroll = new ScrollView();
            _scroll.style.maxHeight = 180;
            _scroll.style.flexGrow = 0;   // only as tall as the rows
            _scroll.style.flexShrink = 0;
            _list = _scroll.contentContainer;
            body.Add(_scroll);

            _editor = new VisualElement();
            _editor.style.marginTop = 6;
            body.Add(_editor);

            _dvStep = new DropdownField("Delta-v step", new List<string>(DvStepNames), 2);
            _editor.Add(_dvStep);
            _progradeValue = AxisRow("Prograde", new Vector3d(0, 0, 1));
            _normalValue = AxisRow("Normal", new Vector3d(0, 1, 0));
            _radialValue = AxisRow("Radial", new Vector3d(1, 0, 0));

            _timeStep = new DropdownField("Time step", new List<string>(TimeStepNames), 1);
            _editor.Add(_timeStep);
            _timeValue = GameUi.ValueRow(_editor, "Burn starts in");
            _editor.Add(GameUi.ButtonRow(
                GameUi.ActionButton("- step", () => ShiftTime(-TimeSteps[_timeStep.index])),
                GameUi.ActionButton("+ step", () => ShiftTime(TimeSteps[_timeStep.index])),
                GameUi.ActionButton("- orbit", () => ShiftOrbit(-1)),
                GameUi.ActionButton("+ orbit", () => ShiftOrbit(1))));
            _editor.Add(GameUi.ButtonRow(
                GameUi.ActionButton("At Ap", () => Snap("Ap")),
                GameUi.ActionButton("At Pe", () => Snap("Pe")),
                GameUi.ActionButton("At AN", () => Snap("AN")),
                GameUi.ActionButton("At DN", () => Snap("DN"))));

            _result = GameUi.WrappedLabel();
            _result.style.marginTop = 6;
            _editor.Add(_result);
            _editor.Add(GameUi.ButtonRow(GameUi.ActionButton("Revert", Revert)));

            _autoWarp = GameUi.CheckBox("Auto-warp to node", NodePanel.AutoWarp);
            _autoWarp.RegisterValueChangedCallback(e => NodePanel.AutoWarp = e.newValue);
            body.Add(_autoWarp);
            _abort = GameUi.ActionButton("Abort", () => { Runner.Halt(); NodePanel.Say("Aborted"); });
            body.Add(GameUi.ButtonRow(_abort));

            _status = GameUi.WrappedLabel();
            _status.style.minHeight = 30;
            body.Add(_status);

            GameUi.Compact(body);
            foreach (var child in body.Children()) child.style.flexShrink = 0;   // squeezed children spill out of the frame
            _window = GameUi.Show(shell, "MJRedux_ManeuverManager");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static Label AxisRow(string name, Vector3d axis)
        {
            var row = new VisualElement();
            row.style.flexDirection = FlexDirection.Row;
            row.style.alignItems = Align.Center;

            var label = new Label(name);
            label.style.fontSize = 12;
            label.style.width = 80;
            row.Add(label);

            var value = new Label("-");
            value.style.fontSize = 12;
            value.style.flexGrow = 1;
            value.style.unityTextAlign = TextAnchor.MiddleRight;
            row.Add(value);

            row.Add(GameUi.ActionButton("-", () => Nudge(axis * -DvSteps[_dvStep.index])));
            row.Add(GameUi.ActionButton("+", () => Nudge(axis * DvSteps[_dvStep.index])));
            row.Add(GameUi.ActionButton("0", () =>
            {
                var node = Selected(out _, out _);
                if (node == null) return;
                Nudge(axis * -Vector3d.Dot(node.BurnVector, axis));
            }));

            _editor.Add(row);
            return value;
        }

        // ----- list and readout -----

        private static void Refresh()
        {
            if (_window == null) return;

            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            bool idle = Runner.Active == null;

            if (_rows.Count != nodes.Count) BuildRows(nodes.Count);
            _scroll.style.display = nodes.Count == 0 ? DisplayStyle.None : DisplayStyle.Flex;

            for (int i = 0; i < nodes.Count; i++)
            {
                var node = nodes[i];
                string mark = node.NodeID.ToString() == _selected ? "> " : "";
                _rows[i].text = $"{mark}{i + 1}. in {Fmt.Time(node.Time - VesselControl.UT)}, {node.BurnVector.magnitude:N1} m/s\n{Describe(After(vessel, nodes, i))}";
                _runButtons[i].SetEnabled(idle);
                _deleteButtons[i].SetEnabled(idle);
            }

            var selected = Selected(out var all, out int index);
            _editor.style.display = selected == null ? DisplayStyle.None : DisplayStyle.Flex;
            if (selected != null)
            {
                _editor.SetEnabled(idle);
                Vector3d burn = selected.BurnVector;
                _radialValue.text = $"{burn.x:N2} m/s";
                _normalValue.text = $"{burn.y:N2} m/s";
                _progradeValue.text = $"{burn.z:N2} m/s";
                _timeValue.text = Fmt.Time(selected.Time - VesselControl.UT);

                var now = After(vessel, all, index);
                // The predicted path can lag behind a new node, so take the starting values when they first appear.
                if (!_before.Ok && !_edited) _before = now;
                _result.text = "After this node: " + Describe(now) + Change(_before, now);
            }

            _autoWarp.SetValueWithoutNotify(NodePanel.AutoWarp);
            _abort.SetEnabled(!idle);
            _status.text = nodes.Count == 0 ? "No maneuver nodes" : Runner.Message;
        }

        private static void BuildRows(int count)
        {
            _list.Clear();
            _rows.Clear();
            _runButtons.Clear();
            _deleteButtons.Clear();
            for (int i = 0; i < count; i++)
            {
                int index = i;
                var select = GameUi.ActionButton("", () => Select(index));
                select.style.whiteSpace = WhiteSpace.Normal;
                select.style.fontSize = 12;
                select.style.height = StyleKeyword.Auto;
                select.style.flexBasis = 0;
                select.style.maxWidth = StyleKeyword.None;
                var run = GameUi.ActionButton("Execute", () => Execute(index));
                var delete = GameUi.ActionButton("Delete", () => Delete(index));
                foreach (var button in new[] { run, delete })
                {
                    button.style.flexGrow = button.style.flexShrink = 0;
                    button.style.width = 80;
                }

                var row = new VisualElement();
                row.style.flexDirection = FlexDirection.Row;
                select.style.flexGrow = 1;
                select.style.flexShrink = 1;
                row.Add(select);
                row.Add(run);
                row.Add(delete);
                _list.Add(row);

                _rows.Add(select);
                _runButtons.Add(run);
                _deleteButtons.Add(delete);
            }
        }

        private static Result After(VesselComponent vessel, List<ManeuverNodeData> nodes, int i)
        {
            var node = nodes[i];
            double ut = node.Time + Math.Max(0, node.BurnDuration) + 5;
            if (i + 1 < nodes.Count) ut = Math.Min(ut, nodes[i + 1].Time - 0.5);

            var patch = NodeTools.PatchAfter(vessel, ut);
            if (patch == null) return default;
            double radius = patch.referenceBody.radius;
            var result = new Result
            {
                Ok = true,
                Body = patch.referenceBody.bodyName,
                Pe = patch.Periapsis - radius,
                Ap = patch.Apoapsis - radius,
                Inc = patch.inclination,
                Open = patch.eccentricity >= 1
            };

            if (patch.PatchEndTransition == PatchTransitionType.Encounter)
            {
                var next = NodeTools.PatchAfter(vessel, patch.EndUT + 1);
                if (next != null && next.referenceBody.bodyName != result.Body)
                    result.Encounter = $"{next.referenceBody.bodyName} Pe {Fmt.Dist(next.Periapsis - next.referenceBody.radius)}";
            }
            return result;
        }

        private static string Describe(Result r)
        {
            if (!r.Ok) return "no predicted orbit";
            string text = $"{r.Body}: Pe {Fmt.Dist(r.Pe)}, Ap {(r.Open ? "-" : Fmt.Dist(r.Ap))}, i {r.Inc:N2}°";
            return r.Encounter == null ? text : text + ", encounter " + r.Encounter;
        }

        private static string Change(Result before, Result now)
        {
            if (!_edited || !before.Ok || !now.Ok || before.Body != now.Body) return "";
            string ap = before.Open || now.Open ? "" : $", Ap {Signed(now.Ap - before.Ap)}";
            return $"\nChange: Pe {Signed(now.Pe - before.Pe)}{ap}, i {now.Inc - before.Inc:+0.00;-0.00;0.00}°";
        }

        private static string Signed(double meters) => (meters > 0 ? "+" : "") + Fmt.Dist(meters);

        // ----- actions -----

        private static ManeuverNodeData Selected(out List<ManeuverNodeData> nodes, out int index)
        {
            nodes = NodeTools.Nodes(VesselControl.Vessel());
            index = nodes.FindIndex(n => n.NodeID.ToString() == _selected);
            return index < 0 ? null : nodes[index];
        }

        private static void Select(int i)
        {
            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            if (i >= nodes.Count) return;
            _selected = nodes[i].NodeID.ToString();
            _savedTime = nodes[i].Time;
            _savedBurn = nodes[i].BurnVector;
            _before = After(vessel, nodes, i);
            _edited = false;
            Refresh();
        }

        private static void Nudge(Vector3d change)
        {
            var node = Selected(out _, out _);
            if (node == null || Runner.Active != null) return;
            NodeTools.Nudge(VesselControl.Vessel(), node, change);
            _edited = true;
            Refresh();
        }

        // A node stays between its neighbours: after the previous burn ends, and finished before the next one starts.
        private static void MoveTo(double ut)
        {
            var node = Selected(out var nodes, out int i);
            if (node == null || Runner.Active != null) return;

            double earliest = VesselControl.UT + 1;
            if (i > 0) earliest = Math.Max(earliest, nodes[i - 1].Time + Math.Max(0, nodes[i - 1].BurnDuration) + 1);
            double latest = i + 1 < nodes.Count ? nodes[i + 1].Time - Math.Max(0, node.BurnDuration) - 1 : double.MaxValue;
            if (ut < earliest || ut > latest) { NodePanel.Say("Not possible: that time is past or crosses another node"); Refresh(); return; }

            Log($"move node {i + 1} by {ut - node.Time:N1} s");
            NodeTools.Move(VesselControl.Vessel(), node, ut, node.BurnVector);
            _edited = true;
            NodePanel.Say("");
            Refresh();
        }

        private static void ShiftTime(double seconds)
        {
            var node = Selected(out _, out _);
            if (node != null) MoveTo(node.Time + seconds);
        }

        // The orbit the selected node burns from: the ship's orbit, or the path after the previous node.
        private static IKeplerPatch OrbitBefore(out ManeuverNodeData node)
        {
            node = Selected(out var nodes, out int i);
            if (node == null) return null;
            var vessel = VesselControl.Vessel();
            var orbit = i == 0 ? vessel.Orbit
                : NodeTools.PatchAfter(vessel, nodes[i - 1].Time + Math.Max(0, nodes[i - 1].BurnDuration) + 1);
            if (orbit == null || orbit.eccentricity >= 1 || orbit.period <= 0) { NodePanel.Say("This needs a closed orbit before the node"); return null; }
            return orbit;
        }

        private static void ShiftOrbit(int direction)
        {
            var orbit = OrbitBefore(out var node);
            if (orbit != null) MoveTo(node.Time + direction * orbit.period);
        }

        // Centres the burn on the chosen point of the orbit, the one nearest to where the node is now.
        private static void Snap(string point)
        {
            var orbit = OrbitBefore(out var node);
            if (orbit == null) return;

            double half = Math.Max(0, node.BurnDuration) / 2;
            double from = Math.Max(VesselControl.UT + 1 + half, node.Time + half - orbit.period / 2);
            double ut;
            if (point == "Ap" || point == "Pe") ut = OrbitMath.FindExtreme(orbit, from, point == "Ap");
            else if (!OrbitMath.FindCrossing(orbit, from, new Vector3d(0, 0, 1), point == "AN", out ut))
            {
                NodePanel.Say("This orbit never crosses the equator");
                return;
            }
            MoveTo(ut - half);
        }

        private static void Revert()
        {
            var node = Selected(out _, out int i);
            if (node == null || Runner.Active != null) return;
            Log($"revert node {i + 1}");
            NodeTools.Move(VesselControl.Vessel(), node, _savedTime, _savedBurn);
            _edited = false;
            Refresh();
        }

        private static void Delete(int i)
        {
            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            if (i >= nodes.Count || Runner.Active != null) return;
            Log($"delete node {i + 1} of {nodes.Count}");
            NodeTools.Remove(vessel, nodes[i]);
            if (nodes.Count == 1) ArrivalWatch.Cancel();
            _selected = null;
            NodePanel.Say("Node deleted");
            Refresh();
        }

        private static void Execute(int i)
        {
            if (Runner.Active != null || i >= NodeTools.Nodes(VesselControl.Vessel()).Count) return;
            Log($"fly {i + 1} node(s)");
            Runner.Run(new NodeExecutor(i + 1, () => NodePanel.AutoWarp));
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST manager " + text);
    }
}
