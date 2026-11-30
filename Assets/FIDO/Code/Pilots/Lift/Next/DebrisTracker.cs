using System;
using System.Collections.Generic;
using Fido.KSPService;
using KSP.Game;
using KSP.Sim.impl;
using KTools;

namespace Fido.Lift.Next
{
    /// <summary>
    /// The stages a New-system flight drops, as far as flying needs them: FinalCircularize waits for
    /// the dropped stage to drift clear before turning and burning (NearestDistanceM).
    ///
    /// Following each piece until the game destroys it, and logging that ("[Debris] tracking /
    /// DESTROYED / DOWN / STILL UP", the debris-periapsis rule's evidence) moved to the INCO
    /// diagnostics mod on 2026-11-30: FIDO raises Telemetry.DebrisReleased for each one.
    /// </summary>
    public static class DebrisTracker
    {
        static readonly HashSet<string> known = new();   // vessels that existed at launch
        static readonly HashSet<string> dropped = new(); // this flight's dropped stages

        /// <summary>Remember every vessel that exists now (at launch), so later debris can be told apart.</summary>
        public static void Snapshot()
        {
            known.Clear();
            dropped.Clear();
            try
            {
                foreach (var v in GameManager.Instance.Game.SpaceSimulation.UniverseModel.GetAllVessels())
                    if (v?.SimulationObject != null) known.Add(v.SimulationObject.GlobalId.ToString());
            }
            catch (Exception) { }
        }

        /// <summary>All debris that appeared since Snapshot (called right after stage 1 separates).</summary>
        public static void RegisterNew()
        {
            try
            {
                foreach (var v in GameManager.Instance.Game.SpaceSimulation.UniverseModel.GetAllVessels())
                    if (v?.SimulationObject != null && v.IsDebris() && !known.Contains(v.SimulationObject.GlobalId.ToString()))
                        Register(v);
            }
            catch (Exception) { }
        }

        public static void Register(VesselComponent v)
        {
            if (v?.SimulationObject == null) return;
            if (dropped.Add(v.SimulationObject.GlobalId.ToString()))
                Telemetry.RaiseDebrisReleased(v);
        }

        /// <summary>
        /// Distance in metres from <paramref name="self"/> to the nearest stage this flight dropped,
        /// around the same body (NaN if none). From the orbits, so it works on and off rails.
        /// </summary>
        public static double NearestDistanceM(VesselComponent self)
        {
            double best = double.NaN;
            try
            {
                var so = self?.Orbit;
                if (so == null || dropped.Count == 0) return best;
                double now = GeneralTools.Current_UT;
                Vector3d r_self = so.GetRelativePositionAtUTZup(now);
                foreach (var v in GameManager.Instance.Game.SpaceSimulation.UniverseModel.GetAllVessels())
                {
                    if (v?.SimulationObject == null || v == self || v.Orbit == null) continue;
                    if (v.Orbit.referenceBody != so.referenceBody) continue;
                    if (!dropped.Contains(v.SimulationObject.GlobalId.ToString())) continue;
                    double d = (v.Orbit.GetRelativePositionAtUTZup(now) - r_self).magnitude;
                    if (double.IsNaN(best) || d < best) best = d;
                }
            }
            catch (Exception) { }
            return best;
        }
    }
}
