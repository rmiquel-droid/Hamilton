using System;
using UnityEngine;

namespace MJRedux
{
    // Something that drives the vessel over time (for example executing a maneuver node).
    // Only one controller runs at a time.
    public abstract class Controller
    {
        public string Status = "";
        public bool Finished;

        // Called every frame while the controller is active.
        public abstract void Update();

        // Called when the controller is stopped from outside. Must leave the vessel safe (throttle 0).
        public virtual void Stop() { }
    }

    // A MonoBehaviour that lives for the whole game session. GeneralMod has no Update, so this calls the active controller.
    public class Runner : MonoBehaviour
    {
        public static Runner Instance;
        public static Controller Active;

        // The text shown on the status line of the windows.
        public static string Message = "";

        public static void Create()
        {
            if (Instance != null) return;
            var go = new GameObject("MJReduxRunner");
            DontDestroyOnLoad(go);
            Instance = go.AddComponent<Runner>();
        }

        public static void Run(Controller controller)
        {
            Halt();
            Active = controller;
        }

        public static void Halt()
        {
            if (Active == null) return;
            var old = Active;
            Active = null;
            old.Stop();
        }

        private void Update()
        {
            try { ArrivalWatch.Tick(); }
            catch (Exception e)
            {
                ArrivalWatch.Cancel();
                MJReduxPlugin.Log.LogWarning("MJRedux arrival failed: " + e);
            }

            if (Active == null) return;
            var current = Active;
            try
            {
                current.Update();
            }
            catch (Exception e)
            {
                MJReduxPlugin.Log.LogWarning("MJRedux controller failed: " + e);
                Message = "Error: " + e.Message;
                Halt();
                return;
            }

            Message = current.Status;
            if (current.Finished && Active == current) Active = null;
        }
    }
}
