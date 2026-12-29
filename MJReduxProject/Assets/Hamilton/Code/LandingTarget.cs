using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;

namespace Hamilton
{
    // The spot to land on, picked with the game's own "click to place a waypoint", and shown as a waypoint on the map.
    // PlayerWaypointManager is internal to the game, so it is reached by reflection (like the app bar in MainWindow).
    // If a game update changes it, the latitude and longitude can still be typed.
    internal static class LandingTarget
    {
        private const string MarkerName = "Hamilton target";
        private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance;

        public static string Body { get; private set; }  // null: no target
        public static double Latitude { get; private set; }
        public static double Longitude { get; private set; }
        public static bool Picking { get; private set; }
        public static int Changes { get; private set; }  // goes up when the target changes, so the window can refill its fields

        private static readonly Action<string, double, double> Completed = OnCompleted;
        private static readonly Action<string> Failed = OnFailed;

        public static void Pick()
        {
            try
            {
                var manager = Manager(out var type);
                if (manager == null) { Runner.Message = "The map picker is not available: type the latitude and longitude"; return; }
                Listen(manager, type, false);
                Listen(manager, type, true);
                Picking = true;
                type.GetMethod("BeginPlacement", All).Invoke(manager, null);
                Runner.Message = "Click the landing spot (right click cancels)";
            }
            catch (Exception e) { Broken(e); }
        }

        // Stops waiting once the game has ended the placement without a spot (right click, Escape).
        public static void Refresh()
        {
            if (!Picking) return;
            try
            {
                var manager = Manager(out var type);
                if (manager != null && (bool)type.GetProperty("IsPlacementActive", All).GetValue(manager)) return;
                Picking = false;
                if (manager != null) Listen(manager, type, false);
            }
            catch (Exception e) { Broken(e); }
        }

        public static void CancelPick()
        {
            if (!Picking) return;
            try
            {
                var manager = Manager(out var type);
                type?.GetMethod("CancelPlacement", All).Invoke(manager, null);
            }
            catch (Exception e) { Broken(e); }
            Refresh();
        }

        // Sets the target and moves the map marker there.
        public static void Set(string body, double latitude, double longitude)
        {
            Body = body;
            Latitude = latitude;
            Longitude = longitude;
            Changes++;
            HamiltonPlugin.Log.LogInfo($"Hamilton target set: {body} {latitude:N4}, {longitude:N4}");
            try
            {
                var manager = Manager(out var type);
                if (manager == null) return;
                RemoveMarkers(manager, type);
                type.GetMethod("Add", All).Invoke(manager, new object[] { MarkerName, body, latitude, longitude, null });
            }
            catch (Exception e) { Broken(e); }
        }

        public static void Clear()
        {
            CancelPick();
            Body = null;
            Changes++;
            try
            {
                var manager = Manager(out var type);
                if (manager != null) RemoveMarkers(manager, type);
            }
            catch (Exception e) { Broken(e); }
        }

        private static void OnCompleted(string body, double latitude, double longitude)
        {
            if (!Picking) return;
            Picking = false;
            Set(body, latitude, longitude);
            Runner.Message = $"Target on {body} picked";
        }

        private static void OnFailed(string reason)
        {
            HamiltonPlugin.Log.LogInfo("Hamilton target pick failed: " + reason);
            Runner.Message = "Nothing to land on there: click the ground of a body";
        }

        private static void RemoveMarkers(object manager, Type type)
        {
            var ids = new List<string>();
            foreach (var record in (IEnumerable)type.GetProperty("Records", All).GetValue(manager))
            {
                var kind = record.GetType();
                if (kind.GetField("Name", All)?.GetValue(record) as string == MarkerName)
                    ids.Add(kind.GetField("Id", All)?.GetValue(record) as string);
            }
            foreach (var id in ids) type.GetMethod("Remove", All).Invoke(manager, new object[] { id });
        }

        private static void Listen(object manager, Type type, bool on)
        {
            Toggle(manager, type.GetEvent("PlacementCompleted", All), Completed, on);
            Toggle(manager, type.GetEvent("PlacementFailed", All), Failed, on);
        }

        private static void Toggle(object manager, EventInfo evt, Delegate handler, bool on) =>
            (on ? evt.GetAddMethod(true) : evt.GetRemoveMethod(true)).Invoke(manager, new object[] { handler });

        private static object Manager(out Type type)
        {
            type = Type.GetType("Redux.UI.Waypoints.PlayerWaypointManager, Ksp2Redux");
            return type?.GetProperty("Instance", All)?.GetValue(null);
        }

        private static void Broken(Exception e)
        {
            Picking = false;
            HamiltonPlugin.Log.LogWarning("Hamilton waypoint access failed: " + e);
            Runner.Message = "The map picker failed: type the latitude and longitude";
        }
    }
}
