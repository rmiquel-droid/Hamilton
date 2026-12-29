using System;
using System.Collections.Generic;
using KSP.Sim;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using UnityEngine.UIElements;
using UnityEngine;

namespace MJRedux
{
    // Everything that only makes or changes nodes: the node list, the editor for the selected node, and "Add node".
    // Nothing here flies until an Execute button is pressed.
    internal class PlanTab
    {
        private static readonly double[] DvSteps = { 0.01, 0.1, 1, 10, 100 };
        private static readonly string[] DvStepNames = { "0.01 m/s", "0.1 m/s", "1 m/s", "10 m/s", "100 m/s" };
        private static readonly double[] TimeSteps = { 1, 10, 60, 600 };
        private static readonly string[] TimeStepNames = { "1 s", "10 s", "1 min", "10 min" };
        private static readonly string[] NodeChoices = { "Earliest", "Ascending node", "Descending node" };

        // What "Add node" offers. The first six work on the ship's own orbit, the rest need a target or a destination.
        private enum Kind { CircularizeAp, CircularizePe, SetPe, SetAp, InclinationAN, InclinationDN, Hohmann, MatchPlanes, Correction, MatchVelocity, Planet }

        private static readonly Op[] OwnOps = { Op.CircularizeAp, Op.CircularizePe, Op.SetPe, Op.SetAp, Op.InclinationAN, Op.InclinationDN };
        private static readonly string[] KindNames =
        {
            "Circularize at Ap", "Circularize at Pe", "Set Pe (at Ap)", "Set Ap (at Pe)", "Incl. at AN", "Incl. at DN",
            "Hohmann transfer", "Match planes", "Course correction", "Match velocity", "Transfer to "
        };

        // The orbit after a node, as numbers, so it can be compared with what it was when editing started.
        private struct Result
        {
            public bool Ok;
            public string Body;
            public double Pe, Ap, Inc;
            public bool Open;
            public string Encounter;
        }

        private readonly VisualElement _list, _editor, _add;
        private readonly List<Button> _rows = new List<Button>();
        private readonly Button _execNext, _execAll, _clear, _create;
        private readonly DropdownField _dvStep, _timeStep, _op, _where;
        private readonly Label _progradeValue, _normalValue, _radialValue, _timeValue, _result, _why;
        private readonly TextField _value, _periapsis, _approach;
        private readonly Label _valueLabel;
        private readonly VisualElement _valueRow, _periapsisRow, _approachRow;
        private readonly Toggle _retrograde, _circularize;
        private readonly List<Kind> _kinds = new List<Kind>();   // what the dropdown holds now
        private string _destination = "";

        private string _selected;        // node id, or null
        private double _savedTime;
        private Vector3d _savedBurn;
        private Result _before;
        private bool _edited;

        public PlanTab(VisualElement page)
        {
            // shortcut: no scrolling, a ScrollView breaks the window frame height here; add one if long node lists get in the way.
            _list = new VisualElement();
            page.Add(_list);
            _execNext = GameUi.ActionButton("Execute next", () => Execute(0));
            _execAll = GameUi.ActionButton("Execute all", () => Execute(int.MaxValue - 1));
            _clear = GameUi.ActionButton("Clear nodes", ClearNodes);
            page.Add(GameUi.ButtonRow(_execNext, _execAll, _clear));

            _editor = new VisualElement();
            _editor.style.marginTop = 6;
            page.Add(_editor);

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
            _editor.Add(GameUi.ButtonRow(
                GameUi.ActionButton("Fly up to here", () => Execute(SelectedIndex())),
                GameUi.ActionButton("Revert", Revert),
                GameUi.ActionButton("Delete", () => Delete(SelectedIndex())),
                GameUi.ActionButton("Done", () => { _selected = null; Refresh(); })));

            _add = new VisualElement();
            _add.style.marginTop = 6;
            page.Add(_add);
            _op = new DropdownField("Add node", new List<string> { KindNames[0] }, 0);
            _kinds.Add(Kind.CircularizeAp);
            _op.RegisterValueChangedCallback(_ => Refresh());
            _add.Add(_op);
            _where = new DropdownField("Burn at", new List<string>(NodeChoices), 0);
            _add.Add(_where);
            _valueRow = GameUi.InputRow("", "100", out _valueLabel, out _value);
            _periapsisRow = GameUi.InputRow("Periapsis at target (km)", "30", out _, out _periapsis);
            _approachRow = GameUi.InputRow("Closest approach (m)", "200", out _, out _approach);
            _retrograde = GameUi.CheckBox("Retrograde arrival", false);
            _circularize = GameUi.CheckBox("Circularize at arrival", false);
            _add.Add(_valueRow);
            _add.Add(_periapsisRow);
            _add.Add(_approachRow);
            _add.Add(_retrograde);
            _add.Add(_circularize);
            _why = GameUi.WrappedLabel();
            _add.Add(_why);
            _create = GameUi.ActionButton("Create node", CreateNode);
            _add.Add(GameUi.ButtonRow(_create));
        }

        private Label AxisRow(string name, Vector3d axis)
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

        public void Refresh()
        {
            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            bool idle = Runner.Active == null;

            if (_rows.Count != nodes.Count) BuildRows(nodes.Count);
            var selected = Selected(out var all, out int index);

            for (int i = 0; i < nodes.Count; i++)
            {
                var node = nodes[i];
                string text = $"{i + 1}. in {Fmt.Time(node.Time - VesselControl.UT)}, {node.BurnVector.magnitude:N1} m/s";
                _rows[i].text = i == index ? $"{text}\n{Describe(After(vessel, nodes, i))}" : text;
                GameUi.Highlight(_rows[i], i == index);
            }

            _execNext.SetEnabled(idle && nodes.Count > 0);
            _execAll.SetEnabled(idle && nodes.Count > 1);
            _clear.SetEnabled(idle && nodes.Count > 0);
            _execNext.parent.style.display = nodes.Count > 0 ? DisplayStyle.Flex : DisplayStyle.None;

            _editor.style.display = selected == null ? DisplayStyle.None : DisplayStyle.Flex;
            _add.style.display = selected == null ? DisplayStyle.Flex : DisplayStyle.None;
            if (selected == null) { RefreshAdd(vessel, nodes.Count, idle); return; }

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

        private void BuildRows(int count)
        {
            _list.Clear();
            _rows.Clear();
            for (int i = 0; i < count; i++)
            {
                int index = i;
                var row = GameUi.ActionButton("", () => { if (SelectedIndex() == index) { _selected = null; Refresh(); } else Select(index); });
                row.style.whiteSpace = WhiteSpace.Normal;
                row.style.fontSize = 12;
                row.style.height = StyleKeyword.Auto;
                row.style.maxWidth = StyleKeyword.None;
                row.style.flexShrink = 0;
                _list.Add(row);
                _rows.Add(row);
            }
        }

        // ----- add node -----

        private void RefreshAdd(VesselComponent vessel, int nodes, bool idle)
        {
            var kinds = new List<Kind> { Kind.CircularizeAp, Kind.CircularizePe, Kind.SetPe, Kind.SetAp, Kind.InclinationAN, Kind.InclinationDN };
            var target = VesselControl.TargetOrbit(vessel);
            bool local = target != null && target.referenceBody.bodyName == vessel.mainBody.bodyName;
            bool toBody = local && vessel.TargetObject.IsCelestialBody;
            CelestialBodyComponent destination = null;
            if (local)
            {
                kinds.Add(Kind.Hohmann);
                kinds.Add(Kind.MatchPlanes);
                kinds.Add(Kind.Correction);
                if (!toBody) kinds.Add(Kind.MatchVelocity);
            }
            else if (vessel != null && TransferPilot.Destination(vessel, out destination) == null) kinds.Add(Kind.Planet);
            else destination = null;

            // Rebuilt only when the choices change, keeping what was chosen.
            string name = destination?.bodyName ?? "";
            if (!Same(kinds, _kinds) || name != _destination)
            {
                var chosen = _kinds[Math.Max(0, _op.index)];
                _kinds.Clear();
                _kinds.AddRange(kinds);
                var names = new List<string>();
                foreach (var k in kinds) names.Add(KindNames[(int)k] + (k == Kind.Planet ? name : ""));
                _op.choices = names;
                _op.SetValueWithoutNotify(names[Math.Max(0, kinds.IndexOf(chosen))]);

                // A periapsis just above the destination's air, set only when the destination changes.
                if (destination != null && name != _destination)
                    _periapsis.value = destination.hasAtmosphere ? (destination.atmosphereDepth / 1000 + 10).ToString("F0") : "30";
                _destination = name;
            }

            var kind = _kinds[Math.Max(0, _op.index)];
            bool planet = kind == Kind.Planet, aim = kind == Kind.Hohmann || kind == Kind.Correction;
            bool fromMoon = planet && TransferPilot.AtMoon(vessel.mainBody);
            bool needsValue = kind == Kind.SetPe || kind == Kind.SetAp || kind == Kind.InclinationAN || kind == Kind.InclinationDN;
            _where.style.display = Display(kind == Kind.MatchPlanes);
            _valueRow.style.display = Display(needsValue);
            _valueLabel.text = kind == Kind.SetPe || kind == Kind.SetAp ? "Altitude (km)" : "Inclination (°)";
            _periapsisRow.style.display = Display(planet || aim && toBody);
            _approachRow.style.display = Display(aim && !toBody);
            _retrograde.style.display = Display(planet && !fromMoon || aim && toBody);
            _circularize.style.display = Display(kind == Kind.Hohmann);
            _circularize.label = toBody ? "Circularize at arrival" : "Match velocity at arrival";

            string why = vessel == null ? "No active vessel"
                : vessel.LandedOrSplashed || vessel.Situation == VesselSituations.PreLaunch ? "Get into orbit first"
                : nodes >= NodeTools.MaxNodes ? "No more nodes can be added" : null;
            _why.text = why ?? "";
            _why.style.display = Display(why != null);
            _create.SetEnabled(why == null && idle);
        }

        private static DisplayStyle Display(bool on) => on ? DisplayStyle.Flex : DisplayStyle.None;

        private static bool Same(List<Kind> a, List<Kind> b)
        {
            if (a.Count != b.Count) return false;
            for (int i = 0; i < a.Count; i++) if (a[i] != b[i]) return false;
            return true;
        }

        private void CreateNode()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || Runner.Active != null) return;
            var kind = _kinds[Math.Max(0, _op.index)];

            if (kind == Kind.Planet) { PlanPlanet(vessel); return; }
            if (kind == Kind.Hohmann || kind == Kind.Correction) { PlanHohmann(vessel, kind == Kind.Correction); return; }

            double value = 0;
            if (kind >= Kind.SetPe && kind <= Kind.InclinationDN && !GameUi.TryParse(_value.value, out value)) { Runner.Message = "Type a number first"; return; }
            if (!PlanStart.Get(vessel, out IKeplerPatch orbit, out double startUT)) { Runner.Message = "Cannot find the path after the last node"; return; }

            var target = VesselControl.TargetOrbit(vessel);
            PlannedBurn plan;
            string error;
            if (kind < Kind.Hohmann) error = OrbitMath.Plan(OwnOps[(int)kind], orbit, startUT, value, null, out plan);
            else if (target == null) { Runner.Message = "Select a target first"; return; }
            else if (kind == Kind.MatchVelocity) error = OrbitMath.MatchVelocity(orbit, startUT, target, out plan);
            else if (_where.index == 0) error = OrbitMath.MatchPlanesEarliest(orbit, startUT, target, out plan);
            else error = OrbitMath.Plan(_where.index == 1 ? Op.MatchPlanesAN : Op.MatchPlanesDN, orbit, startUT, 0, target, out plan);

            if (error != null) { Runner.Message = error; return; }
            MJReduxPlugin.Log.LogInfo($"MJRedux TEST plan: {plan.Text} in {plan.UT - VesselControl.UT:N0} s, burn x{plan.Burn.x:N2} y{plan.Burn.y:N2} z{plan.Burn.z:N2} m/s");
            Runner.Run(new PlanController(vessel, plan));
        }

        private void PlanHohmann(VesselComponent vessel, bool correct)
        {
            if (vessel.TargetObject == null) { Runner.Message = "Select a target first"; return; }
            double moonKm = 30, approach = 200;
            bool moon = vessel.TargetObject.IsCelestialBody;
            if (moon ? !GameUi.TryParse(_periapsis.value, out moonKm) : !GameUi.TryParse(_approach.value, out approach))
            {
                Runner.Message = "Type a number first";
                return;
            }
            if (moonKm < 0 || approach < 0) { Runner.Message = "The distance cannot be negative"; return; }
            Runner.Run(new HohmannPlanner(vessel, moonKm * 1000, approach, _retrograde.value, _circularize.value && !correct, correct));
        }

        private void PlanPlanet(VesselComponent vessel)
        {
            if (!GameUi.TryParse(_periapsis.value, out double km)) { Runner.Message = "Type a number first"; return; }
            if (km < 0) { Runner.Message = "The distance cannot be negative"; return; }
            string error = TransferPilot.Destination(vessel, out var destination)
                ?? TransferPilot.Check(vessel, destination, km * 1000, false, false);
            if (error != null) { Runner.Message = error; return; }
            Runner.Run(new TransferPilot(vessel, destination, km * 1000,
                _retrograde.value && !TransferPilot.AtMoon(vessel.mainBody), false, false, () => Runner.AutoWarp));
        }

        // ----- editing -----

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

        private string Change(Result before, Result now)
        {
            if (!_edited || !before.Ok || !now.Ok || before.Body != now.Body) return "";
            string ap = before.Open || now.Open ? "" : $", Ap {Signed(now.Ap - before.Ap)}";
            return $"\nChange: Pe {Signed(now.Pe - before.Pe)}{ap}, i {now.Inc - before.Inc:+0.00;-0.00;0.00}°";
        }

        private static string Signed(double meters) => (meters > 0 ? "+" : "") + Fmt.Dist(meters);

        // ----- actions -----

        private ManeuverNodeData Selected(out List<ManeuverNodeData> nodes, out int index)
        {
            nodes = NodeTools.Nodes(VesselControl.Vessel());
            index = nodes.FindIndex(n => n.NodeID.ToString() == _selected);
            return index < 0 ? null : nodes[index];
        }

        private void Select(int i)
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

        private void Nudge(Vector3d change)
        {
            var node = Selected(out _, out _);
            if (node == null || Runner.Active != null) return;
            NodeTools.Nudge(VesselControl.Vessel(), node, change);
            _edited = true;
            Refresh();
        }

        // A node stays between its neighbours: after the previous burn ends, and finished before the next one starts.
        private void MoveTo(double ut)
        {
            var node = Selected(out var nodes, out int i);
            if (node == null || Runner.Active != null) return;

            double earliest = VesselControl.UT + 1;
            if (i > 0) earliest = Math.Max(earliest, nodes[i - 1].Time + Math.Max(0, nodes[i - 1].BurnDuration) + 1);
            double latest = i + 1 < nodes.Count ? nodes[i + 1].Time - Math.Max(0, node.BurnDuration) - 1 : double.MaxValue;
            if (ut < earliest || ut > latest) { Runner.Message = "Not possible: that time is past or crosses another node"; Refresh(); return; }

            Log($"move node {i + 1} by {ut - node.Time:N1} s");
            NodeTools.Move(VesselControl.Vessel(), node, ut, node.BurnVector);
            _edited = true;
            Runner.Message = "";
            Refresh();
        }

        private void ShiftTime(double seconds)
        {
            var node = Selected(out _, out _);
            if (node != null) MoveTo(node.Time + seconds);
        }

        // The orbit the selected node burns from: the ship's orbit, or the path after the previous node.
        private IKeplerPatch OrbitBefore(out ManeuverNodeData node)
        {
            node = Selected(out var nodes, out int i);
            if (node == null) return null;
            var vessel = VesselControl.Vessel();
            var orbit = i == 0 ? vessel.Orbit
                : NodeTools.PatchAfter(vessel, nodes[i - 1].Time + Math.Max(0, nodes[i - 1].BurnDuration) + 1);
            if (orbit == null || orbit.eccentricity >= 1 || orbit.period <= 0) { Runner.Message = "This needs a closed orbit before the node"; return null; }
            return orbit;
        }

        private void ShiftOrbit(int direction)
        {
            var orbit = OrbitBefore(out var node);
            if (orbit != null) MoveTo(node.Time + direction * orbit.period);
        }

        // Centres the burn on the chosen point of the orbit, the one nearest to where the node is now.
        private void Snap(string point)
        {
            var orbit = OrbitBefore(out var node);
            if (orbit == null) return;

            double half = Math.Max(0, node.BurnDuration) / 2;
            double from = Math.Max(VesselControl.UT + 1 + half, node.Time + half - orbit.period / 2);
            double ut;
            if (point == "Ap" || point == "Pe") ut = OrbitMath.FindExtreme(orbit, from, point == "Ap");
            else if (!OrbitMath.FindCrossing(orbit, from, new Vector3d(0, 0, 1), point == "AN", out ut))
            {
                Runner.Message = "This orbit never crosses the equator";
                return;
            }
            MoveTo(ut - half);
        }

        private void Revert()
        {
            var node = Selected(out _, out int i);
            if (node == null || Runner.Active != null) return;
            Log($"revert node {i + 1}");
            NodeTools.Move(VesselControl.Vessel(), node, _savedTime, _savedBurn);
            _edited = false;
            Refresh();
        }

        private int SelectedIndex()
        {
            Selected(out _, out int index);
            return index;
        }

        private void Delete(int i)
        {
            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            if (i < 0 || i >= nodes.Count || Runner.Active != null) return;
            Log($"delete node {i + 1} of {nodes.Count}");
            NodeTools.Remove(vessel, nodes[i]);
            if (nodes.Count == 1) ArrivalWatch.Cancel();
            _selected = null;
            Runner.Message = "Node deleted";
            Refresh();
        }

        private static void ClearNodes()
        {
            if (Runner.Active != null) return;
            ArrivalWatch.Cancel();
            NodeTools.ClearAll(VesselControl.Vessel());
            Runner.Message = "Nodes cleared";
        }

        // Flies the nodes up to and including this one.
        private static void Execute(int i)
        {
            var nodes = NodeTools.Nodes(VesselControl.Vessel());
            if (Runner.Active != null || i < 0 || nodes.Count == 0) return;
            int count = Math.Min(i + 1, nodes.Count);
            Log($"fly {count} node(s)");
            MainWindow.Fly(count == 1 ? "maneuver node" : $"{count} maneuver nodes", new NodeExecutor(count, () => Runner.AutoWarp));
        }

        private static void Log(string text) => MJReduxPlugin.Log.LogInfo("MJRedux TEST manager " + text);
    }
}
