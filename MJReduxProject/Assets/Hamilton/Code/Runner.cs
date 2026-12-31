using System;
using System.Collections;
using UnityEngine;

namespace Hamilton
{
    // Something that drives the vessel over time (for example executing a maneuver node).
    // Only one controller runs at a time.
    public abstract class Controller
    {
        public string Status = "";
        public bool Finished;

        // False for a controller that must keep fairings on and panels folded: a landing, or one that only plans.
        public virtual bool MayDeploy => true;

        // Progress steps for the window to show while flying, or null, and the one under way.
        public virtual string[] Stages => null;
        public int StageIndex { get; protected set; }

        // Called every frame while the controller is active.
        public abstract void Update();

        // Called when the controller is stopped from outside. Must leave the vessel safe (throttle 0).
        public virtual void Stop() { }

        // Waits until the ship is inside this body's sphere of influence, from a path that meets it at `due`.
        // The game can switch minutes after the predicted time, so keep waiting; check the body afterwards.
        protected IEnumerator Arrive(string goal, double due, string label, Func<bool> autoWarp)
        {
            const double Patience = 21600; // s past the predicted time
            double until = due + 60;
            while (VesselControl.Vessel()?.mainBody.bodyName != goal && VesselControl.UT < due + Patience)
            {
                var wait = Wait(Math.Max(until, VesselControl.UT + 60), label, autoWarp);
                while (wait.MoveNext()) yield return null;
                until = VesselControl.UT + 60;
            }
        }

        // Waits for a time, warping there when auto-warp is on.
        protected IEnumerator Wait(double until, string label, Func<bool> autoWarp)
        {
            bool warping = false;
            string body = VesselControl.Vessel()?.mainBody.bodyName;
            while (VesselControl.UT < until)
            {
                string here = VesselControl.Vessel()?.mainBody.bodyName;
                if (here != body) { body = here; warping = false; } // a change of sphere of influence can cut the warp
                bool wanted = autoWarp() && until - VesselControl.UT > 15;
                if (wanted && !warping) VesselControl.WarpTo(until - 10);
                else if (!wanted && warping && !autoWarp()) VesselControl.StopWarp();
                warping = wanted;
                if (!wanted) VesselControl.SlowWarp(until - VesselControl.UT, 10); // a warp set by hand
                Status = label + Fmt.Time(until - VesselControl.UT);
                yield return null;
            }
            VesselControl.StopWarp();
        }
    }

    // A MonoBehaviour that lives for the whole game session. GeneralMod has no Update, so this calls the active controller.
    public class Runner : MonoBehaviour
    {
        public static Runner Instance;
        public static Controller Active;

        // Warp up to the next burn or event: one setting for every autopilot.
        public static bool AutoWarp = true;

        // Drop a stage that has run dry, during the ascent and node burns.
        public static bool AutoStage = true;

        // Jettison fairings and open solar panels and antennas once in orbit. Off by default: it cannot be undone.
        public static bool DeployInOrbit;
        private static bool _deployed;

        // Set by Staging while it waits on an engine, shown instead of the controller status.
        public static string StagingNote;

        // The text shown on the status line of the window.
        public static string Message = "";

        public static void Create()
        {
            if (Instance != null) return;
            var go = new GameObject("HamiltonRunner");
            DontDestroyOnLoad(go);
            Instance = go.AddComponent<Runner>();
        }

        public static void Run(Controller controller)
        {
            Halt();
            Create(); // nothing flies without the object that calls Update
            StagingNote = null;
            _deployed = false;
            Active = controller;
        }

        public static void Halt()
        {
            if (Active == null) return;
            var old = Active;
            Active = null;
            old.Stop();
        }

        private void OnDestroy() => HamiltonPlugin.Log.LogInfo("Hamilton runner destroyed");

        private void Update()
        {
            try { ArrivalWatch.Tick(); }
            catch (Exception e)
            {
                ArrivalWatch.Cancel();
                HamiltonPlugin.Log.LogWarning("Hamilton arrival failed: " + e);
            }

            if (Active == null) return;
            var current = Active;
            try
            {
                // Before the controller runs, so it happens ahead of any time warp it starts.
                if (DeployInOrbit && !_deployed && current.MayDeploy) _deployed = Deployer.TryDeploy(VesselControl.Vessel());
                current.Update();
            }
            catch (Exception e)
            {
                HamiltonPlugin.Log.LogWarning("Hamilton controller failed: " + e);
                Message = "Error: " + e.Message;
                Halt();
                return;
            }

            Message = StagingNote ?? current.Status;
            if (current.Finished && Active == current) Active = null;
        }
    }
}
