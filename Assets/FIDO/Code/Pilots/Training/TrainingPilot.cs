using System;
using Fido.Controller;
using Fido.Lift;
using KSP.Game;
using KSP.Messages;
using KSP.Sim.impl;
using KTools;
using UnityEngine;
using ILogger = SpaceWarp2.API.Logging.ILogger;

namespace Fido.Training
{
    /// <summary>
    /// Training tab: flies the vessel from the pad to a circular orbit with the New lift system,
    /// reverts to launch and repeats, X times. The New system learns the design after every pad
    /// launch (CraftMemory + Calibrator), so the loop itself is the training.
    /// </summary>
    public class TrainingPilot : Pilot
    {
        public static TrainingPilot Instance { get; private set; }

        public ILogger logger = SpaceWarp2.API.Logging.LogManager.GetLogger("FIDO.Training");

        public Setting<int> flights = new("training.flights", DefaultFlights);

        // 2026-11-24: Revert to Launch never runs Unity's UnloadUnusedAssets (Player.log only shows
        // it at startup), so each reverted flight's dropped assets stay in VRAM - polar flights
        // +0.65-0.9 GB per revert, crash loading flight 3 at ~11.6 of 12 GB. Unload once back on the
        // pad; the census logs what is loaded / grew / was freed (KTools.AssetCensus, FIDO.Census).
        public Setting<bool> unload_on_revert = new("training.unload_on_revert", true);
        public Setting<bool> asset_census = new("training.asset_census", true);
        // 2026-11-24 later: with the unload after the revert the settled VRAM stays flat, but the
        // revert itself still peaks at 11.7-11.8 of 12 GB (new scene loads while the old one is
        // held). Unloading what the flight already dropped (staged debris, terrain it flew over)
        // before reverting lowers the base that peak starts from.
        public Setting<bool> unload_before_revert = new("training.unload_before_revert", false);

        // 2026-11-14: the game froze on the 7th flight in a row, then crashed in d3d11 (DXVK)
        // reloading the scene after the 4th revert - sessions are capped at the most that has
        // completed cleanly; restart the game between sessions
        // the 3-flight cap (above) was lifted at the player's request on 2026-11-15; if the game
        // freezes or crashes after many reverts again, restart it between sessions
        public const int DefaultFlights = 3;

        public const int MaxFailsInARow = 3;
        // 2026-12-01 (user): Training adds flights while Kaizen still needs them to finish tuning graphics, at most this many
        public const int MaxGraphicsFlights = 4;
        const float PadSettleSeconds = 5, ResultPauseSeconds = 3, RevertTimeoutSeconds = 120, UnloadTimeoutSeconds = 60;

        public enum Phase { Idle, WaitPad, Unloading, Flying, Pause, UnloadingBeforeRevert, Reverting }
        public Phase phase { get; private set; } = Phase.Idle;

        public int done, ok_count, fails_in_a_row, target;
        public string status_line = "";
        public bool status_ok = true;
        public readonly System.Collections.Generic.List<string> results = new();
        /// <summary>Kaizen's graphics tuning: one line for the Training tab ("" = nothing to show).</summary>
        public string graphics_line = "";
        bool graphics_learning;   // this Training tunes graphics (Kaizen needed it at the start)
        int graphics_extra;

        IGGuid vessel_id;
        double flight_end_ut;
        float phase_time;
        bool unloaded_this_revert;
        AsyncOperation unload_op;
        AssetCensus.Snapshot unload_before;
        float unload_started;
        string unload_tag;

        public TrainingPilot()
        {
            Instance = this;
            debug_mode_only = false;
            _page = new TrainingUI(this);
            FidoPilotsMgr.Instance.RegisterPilot("Training", this);
        }

        static LiftPilot Lift => LiftPilot.Instance;
        static VesselComponent Vessel => FidoPlugin.Instance.current_vessel?.VesselComponent;

        // ================================================================ start / stop

        public string StartProblem()
        {
            var vessel = Vessel;
            if (vessel == null) return "No vessel";
            if (!vessel.Landed) return "Put the vessel on the launch pad first";
            if (!RevertAllowed()) return "Revert is turned off in this game's difficulty options - training needs it";
            return null;
        }

        public void Begin()
        {
            if (isRunning) return;
            string problem = StartProblem();
            if (problem != null) { SetStatus(problem, false); return; }
            target = Mathf.Max(1, flights.V);
            done = ok_count = fails_in_a_row = 0;
            results.Clear();
            graphics_extra = 0;
            graphics_learning = KaizenGraphics.Needed();
            graphics_line = graphics_learning ? "Kaizen will tune graphics for this PC during these flights" : "";
            logger.LogInfo($"[Training] start: {target} flights" + (graphics_learning ? " - Kaizen tunes graphics on them" : ""));
            if (asset_census.V) AssetCensus.Take("training start");
            base.isRunning = true;
            StartFlight();
        }

        public void Stop(string why = "Stopped")
        {
            if (!isRunning) return;
            if (phase == Phase.Flying && Lift.isRunning) Lift.isRunning = false;
            if (phase == Phase.Flying && graphics_learning) KaizenGraphics.End(false);   // releases Kaizen's held levels
            graphics_learning = false;
            Fido.Lift.Coasting.HoldWarp = false;
            phase = Phase.Idle;
            base.isRunning = false;
            if (why == "Finished")
                SetStatus($"Training complete: {ok_count} of {target} flights reached orbit", ok_count == target);
            else
                SetStatus($"{why} after {done} of {target} flights ({ok_count} reached orbit)", why != "Stopped");
            logger.LogInfo($"[Training] {why}: {done}/{target} flown, {ok_count} reached orbit");
            // ended by itself (finished, too many failures, revert failed) while still in flight:
            // show the result - the window is often closed during a long session
            if (why != "Stopped" && why != "Left flight") ShowTrainingTab();
        }

        static void ShowTrainingTab()
        {
            try
            {
                var w = Fido.UI.FidoWindow.Instance;
                if (w == null) return;
                w.IsWindowOpen = true;
                w.SelectTab(TrainingUI.Code);
            }
            catch (Exception) { }  // UI not ready - the status is in the Training tab and the log anyway
        }

        public override bool isRunning
        {
            get => base.isRunning;
            set
            {
                if (value == isRunning) return;
                if (value) Begin(); else Stop();
            }
        }

        public override void onReset()
        {
            // every pilot start resets the others (we start Lift ourselves) and the revert reloads
            // the flight scene - only leaving flight for good ends training
            if (!isRunning || phase == Phase.Reverting || InFlight()) return;
            Stop("Left flight");
        }

        // ================================================================ loop

        void StartFlight()
        {
            var vessel = Vessel;
            vessel_id = vessel.SimulationObject.GlobalId;
            var s = Lift.settings;
            s.auto_circularize.V = true;      // a flight ends once the orbit is circular
            if (graphics_learning) KaizenGraphics.Begin(done + 1);
            Fido.Lift.Coasting.HoldWarp = graphics_learning;   // Kaizen can't measure under physics warp
            SetStatus($"Flight {done + 1} of {target}: launching{GraphicsTag()}", true);
            logger.LogInfo($"[Training] flight {done + 1}/{target}: launch");
            phase = Phase.Flying;
            phase_time = Time.unscaledTime;
            Lift.isRunning = true;
            if (!Lift.isRunning) FlightOver();  // refused on the pad (the end status says why)
        }

        void FlightOver()
        {
            bool ok = Lift.result_ok;
            string why = string.IsNullOrEmpty(Lift.end_status) ? (ok ? "orbit" : "stopped") : Lift.end_status;
            done++;
            Fido.Lift.Coasting.HoldWarp = false;
            if (ok) { ok_count++; fails_in_a_row = 0; } else fails_in_a_row++;
            string line = $"{done}: {(ok ? "orbit" : "failed")} - {why}";
            results.Add(line);
            logger.LogInfo($"[Training] flight {done}/{target} {(ok ? "OK" : "FAILED")}: {why}");

            if (graphics_learning)
            {
                KaizenGraphics.End(ok);
                if (!KaizenGraphics.Needed())
                {
                    graphics_learning = false;
                    graphics_line = KaizenGraphics.Summary();
                    logger.LogInfo("[Training] Kaizen finished tuning graphics: " + graphics_line);
                }
                else if (done >= target && graphics_extra < MaxGraphicsFlights && fails_in_a_row < MaxFailsInARow)
                {
                    graphics_extra++;
                    target++;
                    graphics_line = "Kaizen needs another flight to finish tuning graphics - added flight " + target;
                    logger.LogInfo($"[Training] Kaizen still tuning graphics - flight {target} added ({graphics_extra} of at most {MaxGraphicsFlights})");
                }
                else if (done >= target)
                    graphics_line = "Graphics tuning not finished - the next Training carries on";
            }

            if (done >= target) { Stop("Finished"); return; }
            if (fails_in_a_row >= MaxFailsInARow) { Stop($"{MaxFailsInARow} failed flights in a row - stopped"); return; }

            flight_end_ut = GeneralTools.Current_UT;
            phase = Phase.Pause;
            phase_time = Time.unscaledTime;
            SetStatus($"Flight {done} {(ok ? "reached orbit" : "failed")} - reverting to launch", ok);
        }

        public override void Update()
        {
            if (!isRunning) return;
            float t = Time.unscaledTime - phase_time;
            switch (phase)
            {
                case Phase.Flying:
                    if (!Lift.isRunning) { FlightOver(); return; }
                    SetStatus($"Flight {done + 1} of {target}: {Lift.status}{GraphicsTag()}", true);
                    break;

                case Phase.Pause:
                    if (t < ResultPauseSeconds) return;
                    if (unload_before_revert.V) { BeginUnload(before_revert: true); return; }
                    DoRevert();
                    break;

                case Phase.UnloadingBeforeRevert:
                    if (!UnloadDone(t)) return;
                    DoRevert();
                    break;

                case Phase.Reverting:
                {
                    // back at launch: the clock goes back to launch time and the vessel sits on the pad
                    var vessel = Vessel;
                    bool back = InFlight() && vessel != null && vessel.Landed && GeneralTools.Current_UT < flight_end_ut - 1;
                    if (back) { phase = Phase.WaitPad; phase_time = Time.unscaledTime; unloaded_this_revert = false; return; }
                    if (t > RevertTimeoutSeconds) Stop("Revert didn't complete - stopped");
                    break;
                }

                case Phase.WaitPad:
                {
                    var vessel = Vessel;
                    if (vessel == null || !vessel.Landed) { phase_time = Time.unscaledTime; return; }
                    SetStatus($"Flight {done + 1} of {target}: settling on the pad", true);
                    if (t < PadSettleSeconds) return;
                    if (unload_on_revert.V && !unloaded_this_revert)
                    {
                        // the Kaizen mod unloads after every revert (2026-11-30): wait for it instead
                        bool kaizen_saw = Kaizen(out bool busy, out int reverts) && reverts != kaizen_reverts_before;
                        if (!kaizen_saw && kaizen_active != null && t < PadSettleSeconds + 3) return; // its message may come late
                        if (kaizen_saw)
                        {
                            if (busy && t < PadSettleSeconds + UnloadTimeoutSeconds)
                            {
                                SetStatus($"Flight {done + 1} of {target}: waiting for Kaizen's unload", true);
                                return;
                            }
                            if (!kaizen_logged) logger.LogInfo("[Training] Kaizen unloads unused assets after reverts - FIDO's own unload skipped");
                            kaizen_logged = true;
                            unloaded_this_revert = true;
                        }
                        else { BeginUnload(before_revert: false); return; }
                    }
                    StartFlight();
                    break;
                }

                case Phase.Unloading:
                    if (!UnloadDone(t)) return;
                    phase = Phase.WaitPad;
                    phase_time = Time.unscaledTime - PadSettleSeconds;  // settled already
                    break;
            }
        }

        void DoRevert()
        {
            Kaizen(out _, out kaizen_reverts_before);
            if (!Revert()) { Stop("Revert failed - stopped"); return; }
            phase = Phase.Reverting;
            phase_time = Time.unscaledTime;
        }

        // The Kaizen mod (game fixes) unloads unused assets after every revert; found by reflection so
        // neither mod needs the other. True if it's installed with that fix on; busy = still unloading.
        static System.Reflection.PropertyInfo kaizen_active, kaizen_busy, kaizen_reverts;
        static bool kaizen_looked, kaizen_logged;
        int kaizen_reverts_before = -1;

        static bool Kaizen(out bool busy, out int reverts)
        {
            busy = false;
            reverts = -1;
            if (!kaizen_looked)
            {
                kaizen_looked = true;
                foreach (var asm in System.AppDomain.CurrentDomain.GetAssemblies())
                {
                    var type = asm.GetType("Kaizen.RevertUnload", false);
                    if (type == null) continue;
                    kaizen_active = type.GetProperty("Active", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
                    kaizen_busy = type.GetProperty("Busy", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
                    kaizen_reverts = type.GetProperty("Reverts", System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static);
                    break;
                }
            }
            try
            {
                if (kaizen_active == null || !(bool)kaizen_active.GetValue(null)) return false;
                busy = kaizen_busy != null && (bool)kaizen_busy.GetValue(null);
                reverts = kaizen_reverts != null ? (int)kaizen_reverts.GetValue(null) : -1;
                return true;
            }
            catch (System.Exception) { return false; }
        }

        // true once the running unload has finished (or timed out) and been logged
        bool UnloadDone(float t)
        {
            if (unload_op != null && !unload_op.isDone && t < UnloadTimeoutSeconds) return false;
            if (unload_op != null && !unload_op.isDone)
                logger.LogWarning($"[Training] unload still running after {UnloadTimeoutSeconds} s - going on anyway");
            AssetCensus.Finish(unload_tag, unload_started, unload_before, asset_census.V);
            unload_op = null;
            unload_before = null;
            return true;
        }

        void BeginUnload(bool before_revert)
        {
            if (!before_revert) unloaded_this_revert = true;
            unload_tag = before_revert ? $"before revert {done}" : $"after revert {done}";
            SetStatus(before_revert ? $"Flight {done} over: unloading unused assets before reverting"
                                    : $"Flight {done + 1} of {target}: unloading the last flight's assets", true);
            unload_before = asset_census.V ? AssetCensus.Take(unload_tag) : null;
            unload_started = Time.realtimeSinceStartup;
            unload_op = AssetCensus.StartUnload(unload_tag);
            phase = before_revert ? Phase.UnloadingBeforeRevert : Phase.Unloading;
            phase_time = Time.unscaledTime;
        }

        string GraphicsTag() => graphics_learning ? " - Kaizen tuning graphics" : "";

        /// <summary>Kaizen's graphics learning during Training (Kaizen.GraphicsLearning), found by reflection so neither
        /// mod needs the other: Kaizen holds one cloud level per situation for each training flight and judges it.</summary>
        static class KaizenGraphics
        {
            static System.Type type;
            static bool looked;

            static System.Type T()
            {
                if (looked) return type;
                looked = true;
                foreach (var asm in System.AppDomain.CurrentDomain.GetAssemblies())
                    if ((type = asm.GetType("Kaizen.GraphicsLearning", false)) != null) break;
                return type;
            }

            const System.Reflection.BindingFlags F = System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Static;

            static object Get(string name)
            {
                try { return T()?.GetProperty(name, F)?.GetValue(null); }
                catch (Exception e) { SpaceWarp2.API.Logging.LogManager.GetLogger("FIDO.Training").LogWarning($"[Training] Kaizen {name}: {e.InnerException?.Message ?? e.Message}"); return null; }
            }

            static void Call(string name, object arg)
            {
                try { T()?.GetMethod(name, F)?.Invoke(null, new[] { arg }); }
                catch (Exception e) { SpaceWarp2.API.Logging.LogManager.GetLogger("FIDO.Training").LogWarning($"[Training] Kaizen {name}: {e.InnerException?.Message ?? e.Message}"); }
            }

            public static bool Needed() => Get("Needed") is bool b && b;
            public static string Summary() => Get("Summary") as string ?? "";
            public static void Begin(int flight) => Call("BeginTrainingFlight", flight);
            public static void End(bool reached_orbit) => Call("EndTrainingFlight", reached_orbit);
        }

        // ================================================================ game

        bool Revert()
        {
            try
            {
                var game = GeneralTools.Game;
                if (!RevertAllowed()) return false;

                // The pause menu's own "Revert to Launch" (GlobalEscapeMenu.RevertToLaunchpad, private,
                // no confirmation dialog): exactly what clicking it does - leave mission control / the
                // training centre, hide the launchpad dialog, quit any tutorial, then the revert message.
                var menus = Resources.FindObjectsOfTypeAll<GlobalEscapeMenu>();
                var method = typeof(GlobalEscapeMenu).GetMethod("RevertToLaunchpad",
                    System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
                if (menus != null && menus.Length > 0 && method != null)
                {
                    method.Invoke(menus[0], null);
                    logger.LogInfo("[Training] revert to launch (pause menu's Revert to Launch)");
                    return true;
                }

                // fallback: the message that menu item sends
                logger.LogWarning("[Training] pause menu not found - sending the revert message directly");
                if (!game.Messages.TryCreateMessage(out RevertToLaunchMessage msg)) return false;
                msg.vesselID = vessel_id;
                game.Messages.Publish(msg);
                logger.LogInfo("[Training] revert to launch");
                return true;
            }
            catch (Exception e)
            {
                logger.LogError("[Training] revert: " + e);
                return false;
            }
        }

        static bool RevertAllowed()
        {
            try { return GeneralTools.Game.SessionManager.IsDifficultyOptionEnabled("AllowRevert"); }
            catch (Exception) { return false; }
        }

        static bool InFlight()
        {
            try
            {
                var state = GeneralTools.Game.GlobalGameState.GetGameState().GameState;
                return state == GameState.FlightView || state == GameState.Map3DView;
            }
            catch (Exception) { return false; }
        }

        void SetStatus(string text, bool ok)
        {
            status_line = text;
            status_ok = ok;
        }
    }
}
