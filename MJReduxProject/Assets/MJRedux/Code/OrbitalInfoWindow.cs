using KSP.Game;
using UitkForKsp2.Controls;
using UnityEngine;
using UnityEngine.UIElements;

namespace MJRedux
{
    // Read-only orbit readout for the active vessel. One compact column of label/value rows.
    public static class OrbitalInfoWindow
    {
        private static GameObject _window;
        private static Label _status;
        private static Label _body, _situation, _apAlt, _peAlt, _timeAp, _timePe, _period, _inc, _ecc, _orbSpeed, _srfSpeed, _altSea, _altTerrain;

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
            var shell = new AppShell { Title = "Orbital Info" };
            shell.style.width = 230;
            shell.CloseClicked += () => SetOpen(false);

            var body = GameUi.Body();
            shell.Add(body);

            _status = new Label();
            _status.style.fontSize = 12;
            body.Add(_status);

            _body = GameUi.ValueRow(body, "Body");
            _situation = GameUi.ValueRow(body, "Situation");
            _altSea = GameUi.ValueRow(body, "Altitude (sea)");
            _altTerrain = GameUi.ValueRow(body, "Altitude (terrain)");
            _apAlt = GameUi.ValueRow(body, "Apoapsis");
            _peAlt = GameUi.ValueRow(body, "Periapsis");
            _timeAp = GameUi.ValueRow(body, "Time to Ap");
            _timePe = GameUi.ValueRow(body, "Time to Pe");
            _period = GameUi.ValueRow(body, "Period");
            _inc = GameUi.ValueRow(body, "Inclination");
            _ecc = GameUi.ValueRow(body, "Eccentricity");
            _orbSpeed = GameUi.ValueRow(body, "Orbital speed");
            _srfSpeed = GameUi.ValueRow(body, "Surface speed");

            _window = GameUi.Show(shell, "MJRedux_OrbitalInfo");
            shell.schedule.Execute(Refresh).Every(250);
            Refresh();
        }

        private static void Refresh()
        {
            if (_window == null) return;

            var vessel = GameManager.Instance?.Game?.ViewController?.GetActiveSimVessel(true);
            var orbit = vessel?.Orbit;
            if (vessel == null || orbit == null)
            {
                _status.text = "No active vessel";
                return;
            }
            _status.text = vessel.DisplayName;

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
    }
}
