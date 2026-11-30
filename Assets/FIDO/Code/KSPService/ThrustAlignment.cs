using System;
using System.Collections.Generic;
using KSP.Game;
using KSP.Modules;
using KSP.Sim.impl;
using UnityEngine;
using ILogger = ReduxLib.Logging.ILogger;

namespace Fido.KSPService
{
    /// <summary>
    /// One log line: does the thrust line of each lit engine pass through the centre of mass?
    /// (30 Nov 2026: the upper stage is twisted ~2.5° in pitch and yaw at every circularisation burn,
    /// growing with thrust, same size every flight; the craft is centred in the VAB.)
    ///
    /// All in Unity physics space, decomposed in the control part's frame (nose = up; right / fwd =
    /// the two lateral axes):
    ///   CoM        the game's vessel CoM, and our own from the parts' CoMs and masses
    ///   tilt       angle of the thrust force from the nose axis, and its right / fwd parts
    ///   miss       distance the thrust line passes from the CoM (right / fwd parts, mm)
    ///   torque     thrust x miss (kN·m) - what the gimbal and SAS have to hold
    ///   gimbal     the gimbal's current actuation
    /// Thrust direction from the engine's thrustTransform children (force = -forward); the game's
    /// own ThrustDirRelativePartWorldSpace is logged beside it in case the convention differs.
    /// </summary>
    public static class ThrustAlignment
    {
        public static void Log(VesselComponent vessel, ILogger logger, string tag)
        {
            try
            {
                var vb = vessel?.SimulationObject?.objVesselBehavior;
                var control = vb?.ControlTransform;
                var parts = vessel?.SimulationObject?.PartOwner?.Parts;
                if (vb == null || control == null || parts == null) { logger.LogInfo($"{tag}: no vessel view"); return; }
                var space = GameManager.Instance.Game.UniverseView.PhysicsSpace;

                var behaviors = new Dictionary<string, PartBehavior>();
                foreach (var b in vb.parts)
                    if (b != null) behaviors[b.Guid.ToString()] = b;

                Vector3d com_game = space.PositionToPhysics(vessel.CenterOfMass);
                Vector3d sum = Vector3d.zero;
                double mass = 0;
                foreach (var p in parts)
                {
                    if (p == null) continue;
                    double m = p.DryMass + p.ResourceMass;
                    sum += space.PositionToPhysics(p.CenterOfMass) * m;
                    mass += m;
                }
                Vector3d com_own = mass > 0 ? sum / mass : com_game;

                Vector3 nose = control.up.normalized, right = control.right.normalized, fwd = control.forward.normalized;
                double Mm(Vector3d v, Vector3 axis) => Vector3d.Dot(v, (Vector3d)axis) * 1000;
                double Deg(Vector3 f, Vector3 axis) => Math.Asin(Mathf.Clamp(Vector3.Dot(f, axis), -1, 1)) * 180 / Math.PI;

                Vector3d dcom = com_own - com_game;
                var lines = new List<string>
                {
                    $"CoM own - game: right {Mm(dcom, right):+0;-0} fwd {Mm(dcom, fwd):+0;-0} up {Mm(dcom, nose):+0;-0} mm, mass {mass:n2} t"
                };

                var engines = vessel.VesselDeltaV?.EngineInfo;
                int lit = 0;
                if (engines != null)
                    foreach (var e in engines)
                    {
                        if (e?.Engine == null || !e.Engine.EngineIgnited || e.Part == null) continue;
                        if (!behaviors.TryGetValue(e.Part.GlobalId.ToString(), out var pb) || pb == null) continue;
                        lit++;

                        Vector3 pos = Vector3.zero, exhaust = Vector3.zero;
                        int n = 0;
                        foreach (var t in pb.GetComponentsInChildren<Transform>(true))
                            if (t != null && t.name.IndexOf("thrustTransform", StringComparison.OrdinalIgnoreCase) >= 0)
                            {
                                pos += t.position;
                                exhaust += t.forward;
                                n++;
                            }
                        string src = $"{n} thrustTransform(s)";
                        if (n == 0) { pos = pb.transform.position; exhaust = -pb.transform.up; n = 1; src = "part transform (no thrustTransform)"; }
                        pos /= n;
                        Vector3 force = (-exhaust).normalized;
                        bool flipped = Vector3.Dot(force, nose) < 0;
                        if (flipped) force = -force;

                        Vector3 game_dir = e.Engine.ThrustDirRelativePartWorldSpace;
                        double game_angle = game_dir.sqrMagnitude > 1e-6 ? Vector3.Angle(game_dir, nose) : double.NaN;

                        Vector3d rel = com_game - (Vector3d)pos;
                        Vector3d f = (Vector3d)force;
                        Vector3d miss = rel - f * Vector3d.Dot(rel, f);
                        double thrust = e.Engine.FinalThrustValue;
                        double torque = thrust * miss.magnitude;

                        Vector3d axis_off = rel - (Vector3d)nose * Vector3d.Dot(rel, (Vector3d)nose); // CoM off the nose axis through the engine
                        string gimbal = "?";
                        var g = pb.GetComponentInChildren<Module_Gimbal>();
                        if (g != null) { var a = g.GimbalActuation; gimbal = $"({a.x:+0.000;-0.000}, {a.y:+0.000;-0.000}, {a.z:+0.000;-0.000})"; }

                        lines.Add($"{e.Part.PartName}: thrust {thrust:n1} kN, tilt {Vector3.Angle(force, nose):n2}° (right {Deg(force, right):+0.00;-0.00}° fwd {Deg(force, fwd):+0.00;-0.00}°){(flipped ? " [forward = thrust]" : "")}, " +
                                  $"game thrust dir {game_angle:n2}° from nose, miss right {Mm(miss, right):+0;-0} fwd {Mm(miss, fwd):+0;-0} mm ({miss.magnitude * 1000:n0} mm), " +
                                  $"torque {torque:n2} kN·m, CoM off engine axis right {Mm(axis_off, right):+0;-0} fwd {Mm(axis_off, fwd):+0;-0} mm, gimbal {gimbal}, {src}");
                    }
                if (lit == 0) lines.Add("no lit engine");
                logger.LogInfo($"{tag}: " + string.Join(" | ", lines));
            }
            catch (Exception ex) { logger.LogWarning($"{tag}: measurement failed: {ex.Message}"); }
        }
    }
}
