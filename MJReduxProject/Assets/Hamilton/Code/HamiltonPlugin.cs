using SpaceWarp2.API.Mods;
using SpaceWarp2.UI.API.Appbar;

namespace Hamilton
{
    public class HamiltonPlugin : GeneralMod
    {
        public static SpaceWarp2.API.Logging.ILogger Log;

        public override void OnPreInitialized() { }

        public override void OnInitialized()
        {
            Log = SWLogger;
            WindowMemory.Load(SWMetadata.Folder.FullName);
            Appbar.RegisterAppButton("Hamilton", MainWindow.AppButtonId, AppIcon.Create(), MainWindow.SetOpen);
            Log.LogInfo("Hamilton initialized");
        }

        // Not in OnInitialized: the built game throws away an object made that early (the editor does not).
        public override void OnCampaignLoaded() => Runner.Create();

        public override void OnCampaignUnloading() => MainWindow.CloseAll();

        public override void OnPostInitialized() { }
    }
}
