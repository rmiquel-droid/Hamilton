using System;
using KSP.Sim;
using KSP.Sim.impl;
using UnityEngine.UIElements;

namespace Hamilton
{
    // Everything that flies the ship: one card per goal, one open at a time. A card that cannot be used now says why.
    internal class GoTab
    {
        // A foldable card: a header button and a body.
        private class Card
        {
            public Button Header;
            public VisualElement Body = new VisualElement();
        }

        // A foldable "Advanced" section that says when something in it differs from the defaults.
        private class Advanced
        {
            public Button Header;
            public VisualElement Body = new VisualElement();
            public Func<bool> Changed;
            private bool _open;

            public Advanced(VisualElement parent, Func<bool> changed)
            {
                Changed = changed;
                Header = GameUi.ActionButton("Advanced", () => { _open = !_open; Refresh(); });
                parent.Add(Header);
                parent.Add(Body);
                Refresh();
            }

            public void Refresh()
            {
                Body.style.display = _open ? DisplayStyle.Flex : DisplayStyle.None;
                Header.text = (_open ? "- Advanced" : "+ Advanced") + (Changed != null && Changed() ? " (changed)" : "");
            }
        }

        private readonly Card _launch, _land, _transfer, _rendezvous;
        private Card _open;

        // Launch
        private TextField _altitude, _inclination, _turnStart, _turnEnd, _turnShape;
        private Button _toTarget;
        private Advanced _launchAdvanced;

        // Land
        private TextField _speed, _latitude, _longitude;
        private Toggle _gear;
        private Advanced _landAdvanced;
        private int _shown = -1; // fill the fields from the current target

        // Transfer
        private TextField _periapsis, _approach;
        private Toggle _retrograde, _circularize, _closeIn, _dockLaunch, _dockTransfer;
        private VisualElement _periapsisRow, _approachRow;
        private Advanced _transferAdvanced;
        private Button _fly;
        private string _destination;             // what the periapsis default was set for

        private readonly Button _meet, _dock;

        public GoTab(VisualElement page)
        {
            _launch = AddCard(page);
            _land = AddCard(page);
            _transfer = AddCard(page);
            _rendezvous = AddCard(page);

            BuildLaunch(_launch.Body);
            BuildLand(_land.Body);
            BuildTransfer(_transfer.Body);
            _meet = GameUi.ActionButton("Rendezvous", Meet);
            _dock = GameUi.ActionButton("Dock", Dock);
            _rendezvous.Body.Add(GameUi.ButtonRow(_meet, _dock));
        }

        private Card AddCard(VisualElement page)
        {
            var card = new Card();
            card.Header = GameUi.ActionButton("", () => { _open = _open == card ? null : card; Refresh(); });
            card.Body.style.display = DisplayStyle.None;
            card.Body.style.marginLeft = card.Body.style.marginRight = 8;
            page.Add(card.Header);
            page.Add(card.Body);
            return card;
        }

        private static TextField Row(VisualElement parent, string text, string value)
        {
            parent.Add(GameUi.InputRow(text, value, out _, out var field));
            return field;
        }

        private void BuildLaunch(VisualElement body)
        {
            _altitude = Row(body, "Orbit altitude (km)", "100");
            _inclination = Row(body, "Inclination (°)", "0");
            _launchAdvanced = new Advanced(body, () => _turnStart != null
                && (_turnStart.value != "2" || _turnEnd.value != "51" || _turnShape.value != "0.75"));
            _turnStart = Row(_launchAdvanced.Body, "Turn start (km)", "2");
            _turnEnd = Row(_launchAdvanced.Body, "Turn end (km)", "51");
            _turnShape = Row(_launchAdvanced.Body, "Turn shape", "0.75");

            _dockLaunch = GameUi.CheckBox("Dock on arrival", false);
            body.Add(_dockLaunch);
            _toTarget = GameUi.ActionButton("Launch to target", LaunchToIt);
            body.Add(GameUi.ButtonRow(GameUi.ActionButton("Launch", Launch), _toTarget));
        }

        private void BuildLand(VisualElement body)
        {
            _latitude = Row(body, "Target latitude", "");
            _longitude = Row(body, "Target longitude", "");
            body.Add(GameUi.ButtonRow(GameUi.ActionButton("Pick on map", LandingTarget.Pick),
                GameUi.ActionButton("Clear target", LandingTarget.Clear)));
            var note = GameUi.WrappedLabel("Leave both empty to land anywhere.");
            body.Add(note);
            _landAdvanced = new Advanced(body, () => _speed != null && (_speed.value != "2" || !_gear.value));
            _speed = Row(_landAdvanced.Body, "Touchdown speed (m/s)", "2");
            _gear = GameUi.CheckBox("Deploy gear", true);
            _landAdvanced.Body.Add(_gear);
            body.Add(GameUi.ButtonRow(GameUi.ActionButton("Land", Land)));
        }

        private void BuildTransfer(VisualElement body)
        {
            _periapsisRow = GameUi.InputRow("Periapsis at arrival (km)", "30", out _, out _periapsis);
            _approachRow = GameUi.InputRow("Closest approach (m)", "200", out _, out _approach);
            body.Add(_periapsisRow);
            body.Add(_approachRow);
            _circularize = GameUi.CheckBox("Circularize at arrival", true);
            _closeIn = GameUi.CheckBox("Match velocity and close in", true);
            body.Add(_circularize);
            body.Add(_closeIn);
            _dockTransfer = GameUi.CheckBox("Dock on arrival", false);
            body.Add(_dockTransfer);
            _transferAdvanced = new Advanced(body, () => _retrograde != null && _retrograde.value);
            _retrograde = GameUi.CheckBox("Retrograde arrival", false);
            _transferAdvanced.Body.Add(_retrograde);
            _fly = GameUi.ActionButton("Fly transfer", Transfer);
            body.Add(GameUi.ButtonRow(_fly));
        }

        // ----- what can be used now -----

        private static bool OnGround(VesselComponent vessel) =>
            vessel.LandedOrSplashed || vessel.Situation == VesselSituations.PreLaunch;

        // A moon or vessel around the body we orbit: flown directly. Anything else leaves the sphere of influence.
        private static bool Local(VesselComponent vessel)
        {
            var target = vessel.TargetObject;
            if (target == null) return false;
            if (!target.IsCelestialBody) return true;
            return !vessel.mainBody.IsStar && target.CelestialBody.referenceBody.bodyName == vessel.mainBody.bodyName;
        }

        // The target is the body the ship is at.
        private static bool Here(VesselComponent vessel)
        {
            var target = vessel.TargetObject;
            return target != null && target.IsCelestialBody && target.CelestialBody.bodyName == vessel.mainBody.bodyName;
        }

        public void Refresh()
        {
            var vessel = VesselControl.Vessel();
            bool running = Runner.Active != null;
            var target = vessel?.TargetObject;
            string none = vessel == null ? "no active vessel" : null;
            bool ground = vessel != null && OnGround(vessel);

            // Launch: on the ground, or an ascent that was stopped before reaching space.
            string launch = none;
            if (launch == null && !ground)
            {
                var body = vessel.mainBody;
                if (vessel.Orbit.Periapsis - body.radius >= (body.hasAtmosphere ? body.atmosphereDepth : 0)) launch = "already in orbit";
            }
            Show(_launch, "Launch", launch, running);
            _toTarget.text = target == null ? "Launch to target" : "Launch to " + target.DisplayName;
            _toTarget.SetEnabled(ground && target != null);
            _dockLaunch.style.display = target != null && !target.IsCelestialBody ? DisplayStyle.Flex : DisplayStyle.None;
            _launchAdvanced.Refresh();

            Show(_land, "Land", none ?? (ground ? "already on the ground" : null), running);
            _landAdvanced.Refresh();
            if (_shown != LandingTarget.Changes)
            {
                _shown = LandingTarget.Changes;
                bool has = LandingTarget.Body != null;
                _latitude.value = has ? LandingTarget.Latitude.ToString("F4") : "";
                _longitude.value = has ? LandingTarget.Longitude.ToString("F4") : "";
            }

            RefreshTransfer(vessel, none ?? (ground ? "get into orbit first" : null), running);

            string meet = none ?? (ground ? "get into orbit first" : null);
            if (meet == null)
            {
                var orbit = VesselControl.TargetOrbit(vessel);
                if (orbit == null || target.IsCelestialBody || orbit.referenceBody.bodyName != vessel.mainBody.bodyName)
                    meet = "target a vessel here";
            }
            Show(_rendezvous, meet == null ? "Rendezvous with " + target.DisplayName : "Rendezvous", meet, running);
        }

        private void RefreshTransfer(VesselComponent vessel, string reason, bool running)
        {
            string title = "Transfer";
            bool local = false, fromMoon = false, toVessel = false;
            CelestialBodyComponent destination = null;

            if (reason == null)
            {
                var target = vessel.TargetObject;
                if (Here(vessel))
                {
                    // Still on a flyby path: the capture can be finished. In a closed orbit there is nothing to do.
                    if (vessel.Orbit.eccentricity < 1) reason = "already at " + vessel.mainBody.bodyName;
                    else
                    {
                        destination = vessel.mainBody;
                        fromMoon = true; // no side to choose any more
                        title = "Finish arrival at " + destination.bodyName;
                    }
                }
                else if (Local(vessel))
                {
                    local = true;
                    toVessel = !target.IsCelestialBody;
                    var orbit = VesselControl.TargetOrbit(vessel);
                    if (orbit == null || orbit.referenceBody.bodyName != vessel.mainBody.bodyName) reason = "the target orbits a different body";
                    else
                    {
                        title = "Transfer to " + target.DisplayName;
                        if (!toVessel) destination = target.CelestialBody;
                    }
                }
                else
                {
                    reason = TransferPilot.Destination(vessel, out destination);
                    if (reason == null)
                    {
                        fromMoon = TransferPilot.AtMoon(vessel.mainBody);
                        title = (fromMoon ? "Return to " : "Transfer to ") + destination.bodyName;
                    }
                }
            }
            Show(_transfer, title, reason, running);

            // A periapsis just above the destination's air, set only when the destination changes.
            if (destination != null && _destination != destination.bodyName)
            {
                _destination = destination.bodyName;
                _periapsis.value = destination.hasAtmosphere ? (destination.atmosphereDepth / 1000 + 10).ToString("F0") : "30";
                _circularize.value = true;
            }
            var body = toVessel ? DisplayStyle.None : DisplayStyle.Flex;
            _periapsisRow.style.display = _circularize.style.display = body;
            _approachRow.style.display = _closeIn.style.display = _dockTransfer.style.display =
                local && toVessel ? DisplayStyle.Flex : DisplayStyle.None;
            _transferAdvanced.Header.style.display = body;
            _transferAdvanced.Refresh();
            if (toVessel || fromMoon) _transferAdvanced.Body.style.display = DisplayStyle.None; // a return is always prograde
            if (fromMoon) _transferAdvanced.Header.style.display = DisplayStyle.None;
        }

        private void Show(Card card, string title, string reason, bool running)
        {
            bool open = card == _open && reason == null;
            card.Header.text = reason != null ? $"{title}: {reason}" : (open ? "- " : "+ ") + title;
            card.Header.SetEnabled(reason == null);
            card.Body.style.display = open ? DisplayStyle.Flex : DisplayStyle.None;
            card.Body.SetEnabled(!running);
        }

        // ----- actions -----

        private bool ReadAscent(out AscentSettings set)
        {
            set = new AscentSettings();
            if (!GameUi.TryParse(_altitude.value, out set.TargetKm)
                || !GameUi.TryParse(_inclination.value, out set.Inclination)
                || !GameUi.TryParse(_turnStart.value, out set.TurnStartKm)
                || !GameUi.TryParse(_turnEnd.value, out set.TurnEndKm)
                || !GameUi.TryParse(_turnShape.value, out set.TurnShape))
            {
                Runner.Message = "Type a number in every field";
                return false;
            }
            return true;
        }

        private void Launch()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || Runner.Active != null || !ReadAscent(out var set)) return;
            string error = AscentPilot.Check(vessel, set);
            if (error != null) { Runner.Message = error; return; }
            MainWindow.Fly("launch to orbit", new AscentPilot(set, () => Runner.AutoWarp));
        }

        private void LaunchToIt()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || Runner.Active != null || !ReadAscent(out var set)) return;
            bool dock = !vessel.TargetObject.IsCelestialBody && _dockLaunch.value;
            string error = LaunchToTarget.Check(vessel, set) ?? (dock ? DockingPilot.Equipment(vessel) : null);
            if (error != null) { Runner.Message = error; return; }
            MainWindow.Fly("launch to " + vessel.TargetObject.DisplayName, new LaunchToTarget(set, dock, () => Runner.AutoWarp));
        }

        private void Land()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || Runner.Active != null) return;
            if (!GameUi.TryParse(_speed.value, out double speed)) { Runner.Message = "Type a touchdown speed"; return; }
            if (speed < 0.5 || speed > 10) { Runner.Message = "The touchdown speed must be between 0.5 and 10 m/s"; return; }

            bool air = vessel.mainBody.hasAtmosphere;
            LandingTarget.CancelPick();

            // Empty fields: no target. Typed values count for the body the ship is at.
            bool aimed = _latitude.value.Trim() != "" || _longitude.value.Trim() != "";
            double latitude = 0, longitude = 0;
            if (aimed)
            {
                if (!GameUi.TryParse(_latitude.value, out latitude) || !GameUi.TryParse(_longitude.value, out longitude)
                    || latitude < -90 || latitude > 90 || longitude < -360 || longitude > 360)
                {
                    Runner.Message = "Type both a latitude and a longitude, or clear both";
                    return;
                }
                string name = vessel.mainBody.bodyName;
                bool picked = LandingTarget.Body != null && _latitude.value == LandingTarget.Latitude.ToString("F4")
                    && _longitude.value == LandingTarget.Longitude.ToString("F4");
                if (picked && LandingTarget.Body != name) { Runner.Message = $"The target is on {LandingTarget.Body}, the ship is at {name}"; return; }
                if (picked) { latitude = LandingTarget.Latitude; longitude = LandingTarget.Longitude; }
                else LandingTarget.Set(name, latitude, longitude);
            }
            string error = air ? AtmoLandingPilot.Check(vessel, aimed) : LandingPilot.Check(vessel);
            if (error != null) { Runner.Message = error; return; }
            Func<bool> warp = () => Runner.AutoWarp;
            MainWindow.Fly("landing on " + vessel.mainBody.bodyName, air
                ? (Controller)new AtmoLandingPilot(speed, _gear.value, warp, aimed, latitude, longitude)
                : new LandingPilot(speed, _gear.value, warp, aimed, latitude, longitude));
        }

        private void Transfer()
        {
            var vessel = VesselControl.Vessel();
            if (vessel == null || Runner.Active != null) return;
            bool local = Local(vessel);
            bool toVessel = local && !vessel.TargetObject.IsCelestialBody;

            double km = 30, approach = 200;
            if (toVessel ? !GameUi.TryParse(_approach.value, out approach) : !GameUi.TryParse(_periapsis.value, out km))
            {
                Runner.Message = "Type a number first";
                return;
            }
            if (km < 0 || approach < 0) { Runner.Message = "The distance cannot be negative"; return; }

            if (local)
            {
                bool circularize = !toVessel && _circularize.value;
                bool dock = toVessel && _dockTransfer.value;
                string problem = TargetTransfer.Check(vessel, km * 1000, circularize) ?? (dock ? DockingPilot.Equipment(vessel) : null);
                if (problem != null) { Runner.Message = problem; return; }
                MainWindow.Fly("transfer to " + vessel.TargetObject.DisplayName, new TargetTransfer(vessel, km * 1000, approach,
                    !toVessel && _retrograde.value, circularize, _closeIn.value, dock, () => Runner.AutoWarp));
                return;
            }

            var destination = vessel.mainBody;
            string error = (Here(vessel) ? null : TransferPilot.Destination(vessel, out destination))
                ?? TransferPilot.Check(vessel, destination, km * 1000, _circularize.value, true);
            if (error != null) { Runner.Message = error; return; }
            MainWindow.Fly("transfer to " + destination.bodyName, new TransferPilot(vessel, destination, km * 1000,
                _retrograde.value && !TransferPilot.AtMoon(vessel.mainBody), _circularize.value, true, () => Runner.AutoWarp));
        }

        private void Meet()
        {
            var vessel = VesselControl.Vessel();
            if (vessel?.TargetObject == null || Runner.Active != null) return;
            MainWindow.Fly("rendezvous with " + vessel.TargetObject.DisplayName, new Rendezvous(() => Runner.AutoWarp));
        }

        private void Dock()
        {
            if (VesselControl.Vessel()?.TargetObject == null || Runner.Active != null) return;
            MainWindow.Fly("docking", new DockingPilot());
        }
    }
}
