using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace Hamilton
{
    // Read-only orbit readout for the active vessel: one compact column, used by the Info tab and by its own small window.
    internal class InfoPanel
    {
        private const string WindowId = "Hamilton_OrbitalInfo";
        private static GameObject _window;

        private readonly Label _name, _body, _situation, _apAlt, _peAlt, _timeAp, _timePe, _period, _inc, _ecc, _orbSpeed, _srfSpeed, _altSea, _altTerrain;

        public InfoPanel(VisualElement parent)
        {
            _name = GameUi.WrappedLabel();
            parent.Add(_name);
            _body = GameUi.ValueRow(parent, "Body");
            _situation = GameUi.ValueRow(parent, "Situation");
            _altSea = GameUi.ValueRow(parent, "Altitude (sea)");
            _altTerrain = GameUi.ValueRow(parent, "Altitude (terrain)");
            _apAlt = GameUi.ValueRow(parent, "Apoapsis");
            _peAlt = GameUi.ValueRow(parent, "Periapsis");
            _timeAp = GameUi.ValueRow(parent, "Time to Ap");
            _timePe = GameUi.ValueRow(parent, "Time to Pe");
            _period = GameUi.ValueRow(parent, "Period");
            _inc = GameUi.ValueRow(parent, "Inclination");
            _ecc = GameUi.ValueRow(parent, "Eccentricity");
            _orbSpeed = GameUi.ValueRow(parent, "Orbital speed");
            _srfSpeed = GameUi.ValueRow(parent, "Surface speed");
        }

        public void Refresh()
        {
            var vessel = VesselControl.Vessel();
            var orbit = vessel?.Orbit;
            if (vessel == null || orbit == null) { _name.text = "No active vessel"; return; }
            _name.text = vessel.DisplayName;

            double radius = vessel.mainBody.radius;
            bool closed = orbit.eccentricity < 1;

            _body.text = vessel.mainBody.bodyName;
            _situation.text = vessel.Situation.ToString();
            _altSea.text = Fmt.Dist(vessel.AltitudeFromSeaLevel);
            _altTerrain.text = Fmt.Dist(vessel.AltitudeFromTerrain);
            _apAlt.text = closed ? Fmt.Dist(orbit.Apoapsis - radius) : "-";
            _peAlt.text = Fmt.Dist(orbit.Periapsis - radius);
            _timeAp.text = closed ? Fmt.Time(orbit.TimeToAp) : "-";
            _timePe.text = Fmt.Time(orbit.TimeToPe);
            _period.text = closed ? Fmt.Time(orbit.period) : "-";
            _inc.text = $"{orbit.inclination:N2}°";
            _ecc.text = $"{orbit.eccentricity:N4}";
            _orbSpeed.text = Fmt.Speed(vessel.OrbitalSpeed);
            _srfSpeed.text = Fmt.Speed(vessel.SrfSpeedMagnitude);
        }

        // ----- the pop-out window -----

        public static void PopOut()
        {
            if (_window != null) return;
            var shell = new AppShell { Title = "Orbital Info" };
            shell.style.width = 230;
            shell.CloseClicked += ClosePopOut;

            var body = GameUi.Body();
            shell.Add(body);
            var panel = new InfoPanel(body);

            _window = GameUi.Show(shell, WindowId);
            shell.schedule.Execute(panel.Refresh).Every(250);
            panel.Refresh();
        }

        public static void ClosePopOut()
        {
            if (_window == null) return;
            Object.Destroy(_window);
            _window = null;
        }
    }
}
