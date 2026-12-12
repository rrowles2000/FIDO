using System;
using System.Collections.Generic;
using System.Reflection;
using Fido.Lift.Stage1;
using KSP.Game;
using KSP.Messages;
using KSP.Sim.DeltaV;
using UnityEngine;
using ILogger = SpaceWarp2.API.Logging.ILogger;

namespace Fido.Lift.Next
{
    /// <summary>
    /// The craft in the VAB, as FIDO's models see it - shared by FIDO's Mission planner (stage budgets)
    /// and the MER mod (launch check, Engineer's Report rows), which depends on FIDO. Split out of the
    /// old VabAdvisor on 2026-11-30 when the VAB checks moved to MER.
    ///
    /// Δv data: the game publishes VesselDeltaVCalculationMessage (with the VesselDeltaVComponent)
    /// each time it recalculates the assembly's Δv - after any edit, including StageGroup's regroup.
    /// DvVersion counts them, so callers can tell when the craft changed.
    ///
    /// StageGroup (Module_StageOneSeparator.MarkedSeparatorPart / SetAdvice) is found by reflection,
    /// so neither mod needs the other installed.
    /// </summary>
    public static class VabCraft
    {
        static readonly ILogger logger = SpaceWarp2.API.Logging.LogManager.GetLogger("FIDO.VabCraft");
        public const double LaunchAltitudeM = 70;

        static bool subscribed;
        static readonly List<VesselDeltaVComponent> recent = new();
        static int craft_version = -1;
        static Stage1Model craft_model;
        static object craft_part;
        static VesselDeltaVComponent craft_dv;
        static bool api_looked;
        static MethodInfo marked_method, set_method;
        static bool error_logged;

        /// <summary>Bumped every time the game recalculates the craft's Δv (i.e. the craft changed).</summary>
        public static int DvVersion { get; private set; }

        /// <summary>Called every frame from FidoPlugin.Update; subscribes once in the VAB.</summary>
        public static void Update()
        {
            if (!subscribed && InVab()) Subscribe();
        }

        public static bool InVab()
        {
            try { return GameManager.Instance.Game.GlobalGameState.GetGameState().GameState == GameState.VehicleAssemblyBuilder; }
            catch (Exception) { return false; }
        }

        /// <summary>True if StageGroup's API was found.</summary>
        public static bool StageGroupInstalled => FindApi();

        /// <summary>The VAB part marked as the stage-1 separator (StageGroup), or null.</summary>
        public static object MarkedSeparator()
        {
            try { return FindApi() ? marked_method.Invoke(null, null) : null; }
            catch (Exception) { return null; }
        }

        /// <summary>Shows text as the "Stage 1 check" line in that separator's part window.</summary>
        public static void SetAdvice(object part, string text)
        {
            try { if (part != null && FindApi()) set_method.Invoke(null, new[] { part, text }); }
            catch (Exception) { }
        }

        /// <summary>
        /// The craft as a stage-1 model (marked separator if StageGroup has one, else the first engine
        /// stage counts as stage 1). Null if the craft has no Δv data yet. Rebuilt only when the
        /// game recalculates the craft's Δv.
        /// </summary>
        public static Stage1Model CraftModel() => CraftModel(out _);

        public static Stage1Model CraftModel(out VesselDeltaVComponent dv)
        {
            dv = null;
            try
            {
                if (!InVab()) return null;
                if (!subscribed) Subscribe();
                object part = MarkedSeparator();
                dv = part != null ? FindDeltaV(part) : null;
                dv ??= Fido.Mission.MissionStore.MainAssembly?.VesselDeltaV ?? (recent.Count > 0 ? recent[0] : null);
                var body = GameManager.Instance?.Game?.UniverseModel?.HomeWorld;
                if (dv == null || body == null) return null;
                if (craft_model != null && ReferenceEquals(part, craft_part) && ReferenceEquals(dv, craft_dv) && craft_version == DvVersion)
                    return craft_model;
                craft_model = Stage1Model.FromDeltaV(dv, body, 0, LaunchAltitudeM, part as IDeltaVPart, allowNoUpper: true);
                craft_part = part;
                craft_dv = dv;
                craft_version = DvVersion;
                return craft_model;
            }
            catch (Exception e)
            {
                if (!error_logged) logger.LogError("[VAB] craft model failed: " + e);
                error_logged = true;
                return null;
            }
        }

        // the Δv component whose stages contain the marked separator (else the latest one seen)
        public static VesselDeltaVComponent FindDeltaV(object part)
        {
            foreach (var dv in recent)
            {
                var stages = dv?.StageInfo;
                if (stages == null) continue;
                foreach (var stage in stages)
                {
                    if (stage?.Parts == null) continue;
                    foreach (var info in stage.Parts)
                        if (ReferenceEquals(info?.PartRef, part)) return dv;
                }
            }
            return recent.Count > 0 ? recent[0] : null;
        }

        /// <summary>The game's own first-stage TWR at sea level (logged beside FIDO's).</summary>
        public static float GameFirstStageTwr(VesselDeltaVComponent dv)
        {
            DeltaVStageInfo first = null;
            if (dv?.StageInfo != null)
                foreach (var s in dv.StageInfo)
                    if (s != null && s.ThrustVac > 0 && (first == null || s.Stage > first.Stage)) first = s;
            return first?.TWRASL ?? 0;
        }

        static void Subscribe()
        {
            var messages = GameManager.Instance?.Game?.Messages;
            if (messages == null) return;
            messages.Subscribe<VesselDeltaVCalculationMessage>(msg =>
            {
                var comp = (msg as VesselDeltaVCalculationMessage)?.DeltaVComponent;
                if (comp == null) return;
                recent.Remove(comp);
                recent.Insert(0, comp);
                DvVersion++;
                if (recent.Count > 6) recent.RemoveAt(recent.Count - 1);
            });
            subscribed = true;
        }

        static bool FindApi()
        {
            if (api_looked) return marked_method != null && set_method != null;
            api_looked = true;
            Type t = null;
            foreach (var asm in AppDomain.CurrentDomain.GetAssemblies())
            {
                t = asm.GetType("StageGroup.Module_StageOneSeparator", false);
                if (t != null) break;
            }
            marked_method = t?.GetMethod("MarkedSeparatorPart", BindingFlags.Public | BindingFlags.Static);
            set_method = t?.GetMethod("SetAdvice", BindingFlags.Public | BindingFlags.Static);
            if (marked_method == null || set_method == null)
                logger.LogInfo("[VAB] StageGroup API not found (StageGroup missing or older) - no stage-1 separator mark");
            return marked_method != null && set_method != null;
        }
    }
}
