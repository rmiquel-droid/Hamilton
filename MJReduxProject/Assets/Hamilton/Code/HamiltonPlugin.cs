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
            Runner.Create();
            Appbar.RegisterAppButton("Hamilton", MainWindow.AppButtonId, AppIcon.Create(), MainWindow.SetOpen);
            Log.LogInfo("Hamilton initialized");
        }

        public override void OnCampaignUnloading() => MainWindow.CloseAll();

        public override void OnPostInitialized() { }
    }
}
