using SpaceWarp2.API.Mods;
using SpaceWarp2.UI.API.Appbar;

namespace MJRedux
{
    public class MJReduxPlugin : GeneralMod
    {
        public static SpaceWarp2.API.Logging.ILogger Log;

        public override void OnPreInitialized() { }

        public override void OnInitialized()
        {
            Log = SWLogger;
            WindowMemory.Load(SWMetadata.Folder.FullName);
            Runner.Create();
            Appbar.RegisterAppButton("MJRedux", Launcher.AppButtonId, AppIcon.Create(), Launcher.SetOpen);
            Log.LogInfo("MJRedux initialized");
        }

        public override void OnCampaignUnloading() => Launcher.CloseAll();

        public override void OnPostInitialized() { }
    }
}
