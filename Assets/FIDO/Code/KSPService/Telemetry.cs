using System;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using ILogger = ReduxLib.Logging.ILogger;

namespace Fido.KSPService
{
    /// <summary>
    /// Events FIDO raises for diagnostic mods (INCO - Instrumentation and Communications Officer,
    /// split out on 2026-11-30). FIDO flies the same with or without a listener; INCO subscribes
    /// and does the measuring and logging. A handler that throws is logged once and ignored.
    ///
    ///   BurnIgnited / BurnEnded   every node burn FIDO flies (BurnManeuver): at ignition, and when
    ///                             it ends (complete, overshoot, flameout, ...)
    ///   CircIgnited / CircTick    the lift's closed-loop circularisation: at ignition, and every
    ///                             frame of the burn with what it is steering to
    /// </summary>
    public static class Telemetry
    {
        static readonly ILogger logger = ReduxLib.ReduxLib.GetLogger("FIDO.Telemetry");

        public class Burn
        {
            public VesselComponent vessel;
            public ManeuverNodeData node;
            public double nodeDv;            // the node's required Δv at ignition
            public double remainingDv;       // FIDO's count of what is left (at the end: the final error)
            public double solverRemaining;   // the game solver's figure (NaN if none)
            public string reason = "";       // at the end: complete / overshoot / flameout / ...
        }

        public class CircSample
        {
            public KSPVessel vessel;
            public double sinceIgnitionS;
            public Vector3d direction;       // wanted thrust direction, world (the vehicle's up frame)
            public double pitchCmdDeg;       // commanded pitch above the horizon
            public float throttle;
        }

        public static event Action<Burn> BurnIgnited, BurnEnded;
        public static event Action<VesselComponent> CircIgnited;
        public static event Action<CircSample> CircTick;

        static bool failed_logged;

        public static void RaiseBurnIgnited(Burn b) => Raise(BurnIgnited, b);
        public static void RaiseBurnEnded(Burn b) => Raise(BurnEnded, b);
        public static void RaiseCircIgnited(VesselComponent v) => Raise(CircIgnited, v);
        public static bool CircListened => CircTick != null;
        public static void RaiseCircTick(CircSample s) => Raise(CircTick, s);

        static void Raise<T>(Action<T> handlers, T arg)
        {
            if (handlers == null) return;
            foreach (Action<T> h in handlers.GetInvocationList())
            {
                try { h(arg); }
                catch (Exception e)
                {
                    if (!failed_logged) logger.LogWarning($"[Telemetry] listener {h.Method.DeclaringType?.FullName}.{h.Method.Name} failed: {e.Message}");
                    failed_logged = true;
                }
            }
        }
    }
}
