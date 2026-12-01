using KTools;

namespace Fido
{
    /// <summary>
    /// FIDO's page in the game's settings menu (2026-12-01, user: global settings only - flight settings stay in
    /// FIDO's own tabs). Includes the settings that had no on-screen control (unload / census / worker threads).
    /// </summary>
    public static class FidoSettingsPage
    {
        public static void Register()
        {
            static Training.TrainingPilot T() => Training.TrainingPilot.Instance;
            new GameSettingsPage("FIDO")
                .Section("FIDO - Training")
                .Slider("Flights per Training", "How many launches a Training runs (Kaizen may add a few while it tunes graphics)", () => T()?.flights, 1, 20)
                .Toggle("Unload unused assets after each revert", "Frees graphics memory the last flight left behind (Kaizen does this itself when installed)", () => T()?.unload_on_revert)
                .Toggle("Also unload before reverting", "Lowers the memory peak while the revert loads the pad again", () => T()?.unload_before_revert)
                .Toggle("Asset census in the log", "Logs what is loaded, grew or was freed around each unload (for diagnosing memory)", () => T()?.asset_census)
                .Section("FIDO - Performance")
                .Toggle("Plan on worker threads", "The launch check and the transfer planner run beside the game instead of pausing it", () => Lift.Next.LaunchCheckJob.worker_threads)
                .Toggle("Check the first worker result each session", "Runs the first launch check twice and compares (costs ~50 ms once per session)", () => Lift.Next.LaunchCheckJob.verify_first)
                .Section("FIDO - Debug")
                .Toggle("Debug mode", "Shows FIDO's debug-only pilots and extra details", () => FidoSettings.debug_mode)
                .Register();
        }
    }
}
