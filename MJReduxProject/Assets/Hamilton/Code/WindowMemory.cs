using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using UitkForKsp2.API;
using UnityEngine;
using UnityEngine.UIElements;

namespace Hamilton
{
    // Remembers where each window was left, in a small text file in the mod's own folder: "id x y" per line.
    internal static class WindowMemory
    {
        private static readonly Dictionary<string, Vector2> Positions = new Dictionary<string, Vector2>();
        private static string _file;

        public static void Load(string modFolder)
        {
            _file = Path.Combine(modFolder, "windows.txt");
            try
            {
                if (!File.Exists(_file)) return;
                foreach (var line in File.ReadAllLines(_file))
                {
                    var parts = line.Split(' ');
                    if (parts.Length == 3
                        && float.TryParse(parts[1], NumberStyles.Float, CultureInfo.InvariantCulture, out float x)
                        && float.TryParse(parts[2], NumberStyles.Float, CultureInfo.InvariantCulture, out float y))
                        Positions[parts[0]] = new Vector2(x, y);
                }
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not read the window positions: " + e.Message);
            }
        }

        // Places a new window where it was last, kept on screen, and follows it when it is moved.
        public static void Apply(VisualElement window, string id)
        {
            if (!Positions.ContainsKey(id)) window.CenterByDefault();
            else window.SetDefaultPosition(size =>
            {
                Rect screen = window.panel?.visualTree?.contentRect
                              ?? new Rect(0, 0, ReferenceResolution.Width, ReferenceResolution.Height);
                Vector2 saved = Positions[id];
                return new Vector2(
                    Mathf.Clamp(saved.x, 0, Mathf.Max(0, screen.width - size.x)),
                    Mathf.Clamp(saved.y, 0, Mathf.Max(0, screen.height - size.y)));
            });

            // Written once the window has stopped moving, not on every frame of a drag.
            Vector2 last = default;
            window.schedule.Execute(() =>
            {
                if (window.resolvedStyle.position != Position.Absolute || window.layout.width <= 0) return;
                Vector2 now = window.layout.position;
                bool still = now == last;
                last = now;
                if (!still || (Positions.TryGetValue(id, out var saved) && saved == now)) return;
                Positions[id] = now;
                Save();
            }).Every(200);
        }

        private static void Save()
        {
            if (_file == null) return;
            try
            {
                var lines = new List<string>();
                foreach (var entry in Positions)
                    lines.Add(string.Format(CultureInfo.InvariantCulture, "{0} {1} {2}", entry.Key, entry.Value.x, entry.Value.y));
                File.WriteAllLines(_file, lines);
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton could not save the window positions: " + e.Message);
            }
        }
    }
}
