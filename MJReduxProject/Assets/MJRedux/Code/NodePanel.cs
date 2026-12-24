using UnityEngine.UIElements;

namespace MJRedux
{
    // The lower half of both planner windows: create and clear, the next node, and flying the nodes.
    internal class NodePanel
    {
        private readonly Button _create, _clear, _execNext, _execAll, _abort;
        private readonly Toggle _autoWarp;
        private readonly Label _nodeInfo, _status;

        // Both windows fly the same nodes, so they share the auto-warp setting.
        internal static bool AutoWarp = true;

        public NodePanel(VisualElement body, System.Action create)
        {
            _create = GameUi.ActionButton("Create node", create);
            _clear = GameUi.ActionButton("Clear nodes", ClearNodes);
            body.Add(GameUi.ButtonRow(_create, _clear));

            _nodeInfo = GameUi.WrappedLabel();
            _nodeInfo.style.marginTop = 6;
            body.Add(_nodeInfo);

            _autoWarp = GameUi.CheckBox("Auto-warp to node", AutoWarp);
            _autoWarp.RegisterValueChangedCallback(e => AutoWarp = e.newValue);
            body.Add(_autoWarp);

            _execNext = GameUi.ActionButton("Execute next", () => Execute(1));
            _execAll = GameUi.ActionButton("Execute all", () => Execute(int.MaxValue));
            _abort = GameUi.ActionButton("Abort", Abort);
            body.Add(GameUi.ButtonRow(_execNext, _execAll, _abort));

            _status = GameUi.WrappedLabel();
            _status.style.marginTop = 6;
            _status.style.minHeight = 30;
            body.Add(_status);
        }

        public static void Say(string text) => Runner.Message = text;

        public string CreateText { set => _create.text = value; }

        public void Refresh()
        {
            var vessel = VesselControl.Vessel();
            var nodes = NodeTools.Nodes(vessel);
            _nodeInfo.text = nodes.Count == 0
                ? "No maneuver nodes"
                : $"Next node in {Fmt.Time(nodes[0].Time - VesselControl.UT)}: {nodes[0].BurnVector.magnitude:N1} m/s, burn {nodes[0].BurnDuration:N0} s ({nodes.Count} total)";
            _status.text = Runner.Message;
            _autoWarp.SetValueWithoutNotify(AutoWarp);

            // Buttons are only usable when they make sense.
            bool running = Runner.Active != null;
            bool hasNodes = nodes.Count > 0;
            _create.SetEnabled(vessel != null && !running && nodes.Count < NodeTools.MaxNodes);
            _clear.SetEnabled(hasNodes);
            _execNext.SetEnabled(hasNodes && !running);
            _execAll.SetEnabled(nodes.Count > 1 && !running);
            _abort.SetEnabled(running);
        }

        private static void ClearNodes()
        {
            Runner.Halt();
            ArrivalWatch.Cancel();
            NodeTools.ClearAll(VesselControl.Vessel());
            Say("Nodes cleared");
        }

        private static void Execute(int count)
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null) { Say("No active vessel"); return; }
            if (NodeTools.Nodes(vessel).Count == 0) { Say("No maneuver node"); return; }
            Runner.Run(new NodeExecutor(count, () => AutoWarp));
        }

        private static void Abort()
        {
            Runner.Halt();
            Say("Aborted");
        }
    }
}
