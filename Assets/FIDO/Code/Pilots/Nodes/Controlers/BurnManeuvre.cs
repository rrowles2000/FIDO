using System;
using System.Collections.Generic;
using System.Linq;
using KSP.Sim.impl;
using Fido.KSPService;
using KSP.Sim;
using KSP.Sim.Maneuver;
using KTools;
using Fido.UI;

// using KTools.UI;
using UnityEngine;
using UnityEngine.UIElements;
using Fido.Controller;
using ILogger = ReduxLib.Logging.ILogger;

namespace Fido.Node
{
    class BurnManeuverSettings
    {
        public static Setting<float> burn_adjust = new ("node_ex.burn.burn_adjust", 1.5f);
        public static Setting<float> max_dv_error = new ("node_ex.burn.max_dv_error", 0.1f);
        // Default flipped to true (was false): keeping SAS locked onto the live maneuver vector
        // for the whole burn, instead of dropping to plain stability-hold the moment burning
        // starts, is what Node/Lift/Landing's burns should all do out of the box - see the
        // Mode.Waiting -> Mode.Burning transition below. This is a single global static shared by
        // every BurnManeuver in the mod (Node's own burns, Lift's final circularize, and Landing's
        // Circularize/DeorbitBurn/MidCourseCorrection all construct their burns through this same
        // class), so this one flip changes all of them at once - intentionally, since more
        // accurate burns are wanted everywhere, not just here. The toggle itself (Node tab's
        // Experimental section) is left in place for anyone who wants the old fixed-orientation
        // behavior back.
        public static Setting<bool> rotate_during_burn = new ("node_ex.burn.rotate_during_burn", true);
        // FIDO owns the burn (2026-11-23, default on): "remaining" = node Δv minus the Δv the engines
        // have delivered along the node direction, counted every frame from their real thrust, the
        // vessel's mass and the nose's angle to the node - see BurnManeuver.OwnRemaining. Off = the
        // old way: the game's maneuver solver's "velocity after the burn" minus the current velocity,
        // which the game models over its own BurnDuration (811 s for a 72 s burn on a constellation
        // carrier: the burn stopped half done). Global, like rotate_during_burn.
        public static Setting<bool> own_burn = new ("node_ex.burn.own_burn", true);
    }

    public class BurnManeuver : ExecuteController
    {
        public ILogger logger = ReduxLib.ReduxLib.GetLogger("FIDO.BurnManeuver");

        BurndV burn_dV = new BurndV();
        KSPVessel current_vessel;

        public BurnManeuver()
        {
            current_vessel = FidoPlugin.Instance.current_vessel;
        }

        double start_dt;

        public enum Mode
        {
            Waiting,
            Burning
        }

        Mode mode = Mode.Waiting;

        public double remaining_dv;
        public double last_remaining_dv = -1;


        public float needed_throttle = 0;

        // m/s²; >0 caps the throttle so a light vessel isn't shoved at full thrust (Constellation
        // sets it - the carrier gets lighter with every satellite released and starts to wobble)
        public double max_accel = 0;
        public float remaining_full_burn_time = 0;

        // Opt-in: end the burn when the engines stop producing thrust while throttled up (the
        // stage ran dry). Off by default because the Node pilot relies on StagingPilot staging
        // through a flameout mid-burn. Stage1Burn turns it on so stage 1 can be asked for nearly
        // all its Δv: if it runs dry the burn ends and separation carries on (2026-11-15: a 3%
        // reserve, held back only to avoid a burn that never finishes, cost ~21 km of Pe).
        public bool end_on_flameout = false;
        // why the last burn ended ("complete", "overshoot", "solver NaN", "flameout") - the Mission
        // Execute-node step reads it with remaining_dv (C-4)
        public string end_reason = "";
        public const double IgnitionRampS = 1.5;
        const double FlameoutGraceS = 2;    // after ignition, for the engines to spool up
        const double FlameoutHoldS = 0.5;   // no thrust for this long = flamed out
        const float FlameoutMinThrottle = 0.05f;
        double no_thrust_since = -1;

        ManeuverNodeData maneuver;

        public void StartManeuver(ManeuverNodeData node)
        {
            maneuver = node;
            UT = node.Time;
            Start();
        }

        public override void Start()
        {
            finished = false;
            end_reason = "";
            mode = Mode.Waiting;
            remaining_dv = 0;
            nan_since = -1;
            no_thrust_since = -1;
            no_dir_since = -1;
            planned_orbit = null;
            trimming = false;
            last_remaining_dv = -1;

            if (current_vessel == null) return;

            SASTool.setAutoPilot(AutopilotMode.Maneuver);

            // compute initial direction

            double ut;

            Vector velocity_after_maneuver = current_vessel.VesselComponent.Orbiter.ManeuverPlanSolver.GetVelocityAfterFirstManeuver(out ut);
            var current_vel = current_vessel.VesselComponent.Orbit.GetOrbitalVelocityAtUTZup(ut);
            initial_dir = velocity_after_maneuver.vector - current_vel;
            delivered_dv = 0;
            LogGeometry("start", velocity_after_maneuver, ut, current_vel);
        }

        // ---------------------------------------------------------------- own burn (2026-11-23)
        // Δv delivered along the node direction since ignition: thrust acceleration (engines' real
        // thrust / mass) x cos(nose to node direction) x game time, summed every frame. Frame-free
        // and the same for prograde, normal and radial nodes; independent of the game's solver.
        double delivered_dv, last_count_ut;
        bool owning; // own_burn latched at ignition

        // C-8 (2026-11-26): a frame gap is clamped, not dropped (dropping it under-counted, so the
        // burn ran long), and a frame with no node direction (NaN angle) gets no credit - it used to
        // count as dead on (cos = 1). No direction for LostNodeS ends the burn ("node lost").
        const double MaxCountDtS = 1.0;
        const double LostNodeS = 1.0;
        double no_dir_since = -1;

        double OwnRemaining(double now_ut, out double angle_deg)
        {
            double dt = now_ut - last_count_ut;
            last_count_ut = now_ut;
            angle_deg = NodeAngleDeg();
            if (double.IsNaN(angle_deg))
            {
                if (no_dir_since < 0) no_dir_since = now_ut;
            }
            else
            {
                no_dir_since = -1;
                if (dt > 0)
                    delivered_dv += burn_dV.actual_dv * Math.Max(0, Math.Cos(angle_deg * Math.PI / 180)) * Math.Min(dt, MaxCountDtS);
            }
            return maneuver.BurnRequiredDV - delivered_dv;
        }

        // C-7 (2026-11-26): the own count is open loop (thrust / mass x cos x dt) and drifts ~1%
        // (2026-11-23: a 1,267 m/s burn stopped at 0.1 m/s by its count while the game's solver said
        // 11.5). Below TrimBelowDv by the count, the end of the burn steers by the solver's remaining
        // Δv instead, while that is finite and believable (under TrimTrustDv); otherwise the count.
        // OFF (2026-11-26, first flight with it): the solver is no better. On 8 stage-1 burns before,
        // the count's end left the solver saying 11-14 m/s yet Pe came 52.4-53.5 km for a 55 km aim
        // (count ~5 m/s short); finishing on the solver overshot 12 m/s (Pe 62.0, over the cap) - it
        // reads high near the end and lags at ~55 m/s². Next: trim against the target orbit (Pe/Ap).
        const bool SolverTrim = false;
        const double TrimBelowDv = 20;
        const double TrimTrustDv = 60;
        bool trimming;

        /// <summary>Angle (°) of the vessel's nose (control part up) to the game's node direction; NaN without one.</summary>
        double NodeAngleDeg()
        {
            try
            {
                var tel = SASTool.getTelemetry();
                if (tel == null || !tel.HasManeuver) return double.NaN;
                var dir = tel.ManeuverDirection;
                var r = Rotation.Reframed(current_vessel.GetRotation(), dir.coordinateSystem);
                Vector3d fwd = (r.localRotation * Vector3.up).normalized;
                return Vector3d.Angle(dir.vector, fwd);
            }
            catch { return double.NaN; }
        }

        /// <summary>Burn time at the capped acceleration (max_accel when > 0), from the node Δv - FIDO's own, not the game's.</summary>
        double OwnBurnTime()
        {
            burn_dV.LateUpdate();
            double a = burn_dV.full_dv;
            if (!(a > 0)) return double.NaN;
            if (max_accel > 0) a = Math.Min(a, max_accel);
            return maneuver.BurnRequiredDV / a;
        }

        // ---------------------------------------------------------------- diagnostics (2026-11-23)
        // A constellation altitude burn on an 81° orbit started with 978 m/s "remaining" for a 359 m/s
        // node and then burned the wrong way for two minutes. These lines show, at start, ignition and
        // every LogPeriodS while burning, whether the node, the target velocity or the pointing is off:
        //   node      the game's node: time, required Δv, raw BurnVector
        //   target    the frame of the solver's after-burn velocity, its speed minus the current
        //             speed at the node (frame-independent: ~node Δv for a pure prograde burn) and
        //             the vector difference FIDO steers by (they disagree if the frames don't match)
        //   split     that difference along prograde / normal / radial-out of the current orbit at
        //             the node (Zup, the frame GetOrbitalVelocityAtUTZup uses)
        //   pointing  angle of the vessel's nose (control part 'up') to the game's own node direction,
        //             to prograde and to retrograde, all in the game's frames

        static string V3(Vector3d v) => $"({v.x:0.0}, {v.y:0.0}, {v.z:0.0})";

        void LogGeometry(string what, Vector velocity_after, double ut, Vector3d current_vel)
        {
            try
            {
                var vc = current_vessel?.VesselComponent;
                if (vc == null) return;
                var delta = velocity_after.vector - current_vel;
                string node = maneuver == null ? "none" :
                    $"T {maneuver.Time - GeneralTools.Game.UniverseModel.UniverseTime:n1}s, Δv {maneuver.BurnRequiredDV:n1}, BurnVector {V3(maneuver.BurnVector)}";
                string frame = velocity_after.coordinateSystem?.ToString() ?? "null";

                var pos = vc.Orbit.GetRelativePositionAtUTZup(ut);
                var pro = current_vel.normalized;
                var nrm = Vector3d.Cross(pos, current_vel).normalized;
                var rad = Vector3d.Cross(current_vel, nrm).normalized; // radial-out, orthogonal to prograde

                logger.LogInfo($"[Burn] {what} geometry: {(BurnManeuverSettings.own_burn.V ? "FIDO owns the burn" : "solver burn")} | node {node} | target frame {frame}, |after| {velocity_after.vector.magnitude:n1} - |now| {current_vel.magnitude:n1} = " +
                               $"{velocity_after.vector.magnitude - current_vel.magnitude:n1} m/s, |after - now| {delta.magnitude:n1} m/s | " +
                               $"split prograde {Vector3d.Dot(delta, pro):n1} normal {Vector3d.Dot(delta, nrm):n1} radial-out {Vector3d.Dot(delta, rad):n1} | {Pointing()}");
            }
            catch (Exception e) { logger.LogWarning("[Burn] geometry log failed: " + e.Message); }
        }

        string Pointing()
        {
            try
            {
                var tel = SASTool.getTelemetry();
                if (tel == null) return "pointing: no telemetry";
                Rotation rot = current_vessel.GetRotation();
                double Ang(Vector dir)
                {
                    var r = Rotation.Reframed(rot, dir.coordinateSystem);
                    Vector3d fwd = (r.localRotation * Vector3.up).normalized;
                    return Vector3d.Angle(dir.vector, fwd);
                }
                string man = tel.HasManeuver ? $"{Ang(tel.ManeuverDirection):n1}°" : "no node";
                var pro = tel.OrbitMovementPrograde;
                return $"pointing: nose to node direction {man}, to prograde {Ang(pro):n1}°, to retrograde {180 - Ang(pro):n1}°, autopilot {SASTool.currentAutoPilot()?.AutopilotMode}";
            }
            catch (Exception e) { return "pointing: " + e.Message; }
        }

        // ---------------------------------------------------------------- orbit result (2026-11-26)
        // How good a burn was, judged by the orbit it leaves, not by any Δv figure (the solver's
        // "remaining" reads high near the end; C-7). At ignition: the game's planned orbit after the
        // node, plus the first patch around another body (an encounter: its periapsis). At the end:
        // the same read off the vessel's real trajectory. One "[Burn] orbit result" line per burn,
        // with the Δv at the planned apsis that would close the Pe gap (ksplog reads it).
        class OrbitSnap
        {
            public string body = "?", enc_body;
            public double ap_km = double.NaN, pe_km = double.NaN, inc = double.NaN, ecc = double.NaN, enc_pe_km = double.NaN;

            public static OrbitSnap From(IEnumerable<PatchedConicsOrbit> patches)
            {
                var list = patches?.Where(p => p != null).OrderBy(p => p.StartUT).ToList();
                if (list == null || list.Count == 0) return null;
                var first = list[0];
                var snap = new OrbitSnap
                {
                    body = first.referenceBody?.bodyName ?? "?",
                    pe_km = first.PeriapsisArl / 1000,
                    ap_km = first.eccentricity < 1 ? first.ApoapsisArl / 1000 : double.PositiveInfinity,
                    inc = first.inclination,
                    ecc = first.eccentricity,
                };
                var enc = list.FirstOrDefault(p => p.referenceBody?.bodyName != snap.body && p.referenceBody?.bodyName != first.referenceBody?.referenceBody?.bodyName);
                if (enc != null)
                {
                    snap.enc_body = enc.referenceBody.bodyName;
                    snap.enc_pe_km = enc.PeriapsisArl / 1000;
                }
                return snap;
            }

            /// <summary>Two-body orbit from a state vector (Zup frame of the body): the impulsive
            /// approximation of the node, used when the game's planned patches can't be read.</summary>
            public static OrbitSnap FromState(string body, double radius, Vector3d r, Vector3d v, double mu)
            {
                double rm = r.magnitude, v2 = v.sqrMagnitude;
                double energy = v2 / 2 - mu / rm;
                Vector3d h = Vector3d.Cross(r, v);
                double e = System.Math.Sqrt(System.Math.Max(0, 1 + 2 * energy * h.sqrMagnitude / (mu * mu)));
                double p = h.sqrMagnitude / mu;
                double rp = p / (1 + e);
                double ra = e < 1 ? p / (1 - e) : double.PositiveInfinity;
                return new OrbitSnap
                {
                    body = body,
                    pe_km = (rp - radius) / 1000,
                    ap_km = e < 1 ? (ra - radius) / 1000 : double.PositiveInfinity,
                    ecc = e,
                    inc = System.Math.Acos(System.Math.Max(-1, System.Math.Min(1, h.z / h.magnitude))) * 180 / System.Math.PI,
                };
            }

            static string Km(double km) => double.IsPositiveInfinity(km) ? "escape" : double.IsNaN(km) ? "?" : $"{km:n1}";

            public override string ToString() =>
                $"{body} Ap {Km(ap_km)} Pe {Km(pe_km)} km, inc {inc:n2}°, ecc {ecc:n4}" +
                (enc_body != null ? $", {enc_body} Pe {Km(enc_pe_km)} km" : ", no encounter");
        }

        OrbitSnap planned_orbit;

        string planned_source = "?";
        OrbitSnap game_predicted;

        // FIDO's own planned orbit (30 Nov 2026): the node's Δv added at once to our own state at the
        // node time - the orbit the node was designed for. The game's figures (ManeuverTrajectory,
        // GetVelocityAfterFirstManeuver = its post-maneuver orbit at that orbit's StartUT) are its
        // prediction of the FINISHED finite burn held in a fixed direction: for the stage-1 burn it
        // said Ap 95.5 / Pe 42.8 km when the node was built for Pe 55 and the flight got 85.6 / 53.3,
        // so the Pe gap measured against it (-9.3 m/s) meant nothing. BurnVector is (radial-out,
        // normal, prograde) at the node; normal taken as r x v here (sign unverified - only matters
        // for nodes with a normal part, check inc against the game's on one).
        OrbitSnap OwnPlanned()
        {
            try
            {
                if (maneuver == null) return null;
                var orbit = current_vessel.VesselComponent.Orbit;
                var body = orbit.referenceBody;
                double t = maneuver.Time;
                Vector3d r = orbit.GetRelativePositionAtUTZup(t);
                Vector3d v = orbit.GetOrbitalVelocityAtUTZup(t);
                Vector3d pro = v.normalized;
                Vector3d nrm = Vector3d.Cross(r, v).normalized;
                Vector3d rad = (r - pro * Vector3d.Dot(r, pro)).normalized;
                var bv = maneuver.BurnVector;
                Vector3d v_after = v + rad * bv.x + nrm * bv.y + pro * bv.z;
                return OrbitSnap.FromState(body.bodyName, body.radius, r, v_after, body.gravParameter);
            }
            catch (Exception e) { logger.LogWarning("[Burn] own planned orbit: " + e.Message); return null; }
        }

        // The game's planned orbit after the node, read at ignition. 30 Nov 2026: the first flight
        // with this line logged "planned ?" - nothing usable came from ManeuverTrajectory. Now tries,
        // in order: the active conic patches of ManeuverTrajectory that start after the burn begins,
        // the node's own ManeuverTrajectoryPatch, then the impulsive orbit from the solver's
        // after-node velocity (what the burn steers to). Logs what the trajectory held if 1 fails.
        OrbitSnap PlannedAfterNode()
        {
            if (maneuver == null) return null;
            double from_ut = maneuver.Time - System.Math.Max(5, maneuver.BurnDuration);
            try
            {
                var solver = current_vessel?.VesselComponent?.Orbiter?.ManeuverPlanSolver;
                var trajectory = solver?.ManeuverTrajectory;
                var conics = trajectory?.OfType<PatchedConicsOrbit>().Where(p => p.ActivePatch && p.StartUT >= from_ut).ToList();
                if (conics != null && conics.Count > 0)
                {
                    planned_source = "game trajectory";
                    return OrbitSnap.From(conics);
                }
                string diag = trajectory == null ? "null" :
                    $"{trajectory.Count} patch(es): " + string.Join("; ", trajectory.Select(p =>
                        p is PatchedConicsOrbit c ? $"conic {(c.ActivePatch ? "active" : "inactive")} start {c.StartUT - maneuver.Time:+0.0;-0.0}s"
                                                  : p?.GetType().Name ?? "null"));
                logger.LogInfo($"[Burn] planned orbit: no active conic after the node in the game's trajectory ({diag})");

                var patch = maneuver.ManeuverTrajectoryPatch;
                if (patch != null && patch.StartUT >= from_ut)
                {
                    planned_source = "node patch";
                    return OrbitSnap.From(new[] { patch });
                }

                Vector after = solver.GetVelocityAfterFirstManeuver(out double ut);
                var orbit = current_vessel.VesselComponent.Orbit;
                var body = orbit.referenceBody;
                Vector3d r = orbit.GetRelativePositionAtUTZup(ut);
                planned_source = "impulsive node";
                var snap = OrbitSnap.FromState(body.bodyName, body.radius, r, after.vector, body.gravParameter);
                return snap;
            }
            catch (Exception e) { logger.LogWarning("[Burn] reading the planned orbit: " + e.Message); return null; }
        }

        OrbitSnap ActualNow()
        {
            try
            {
                var vc = current_vessel?.VesselComponent;
                var trajectory = vc?.Orbiter?.PatchedConicSolver?.CurrentTrajectory?.OfType<PatchedConicsOrbit>().ToList();
                double now = GeneralTools.Game.UniverseModel.UniverseTime;
                // from the patch we're on now (drop any that already ended)
                var from_now = trajectory?.Where(p => p.EndUT <= 0 || p.EndUT >= now || double.IsInfinity(p.EndUT)).ToList();
                var snap = from_now != null && from_now.Count > 0 ? OrbitSnap.From(from_now) : null;
                // the orbit itself from the live vessel (the trajectory list can lag a frame); the
                // trajectory only adds the encounter
                var live = vc?.Orbit == null ? null : OrbitSnap.From(new[] { vc.Orbit });
                if (live == null) return snap;
                // (30 Nov: a trajectory patch around the same body was reported as an encounter)
                if (snap != null && snap.enc_body != null && snap.enc_body != live.body)
                {
                    live.enc_body = snap.enc_body;
                    live.enc_pe_km = snap.enc_pe_km;
                }
                return live;
            }
            catch (Exception e) { logger.LogWarning("[Burn] reading the actual orbit: " + e.Message); return null; }
        }

        // Δv (m/s, + = more burn was needed) at the planned orbit's apoapsis that moves the actual Pe
        // to the planned Pe - for an elliptical orbit around the same body; NaN otherwise
        double PeGapDv(OrbitSnap plan, OrbitSnap act)
        {
            try
            {
                if (plan == null || act == null || plan.body != act.body || !(act.ecc < 1) || !(plan.ecc < 1)) return double.NaN;
                var body = current_vessel?.VesselComponent?.mainBody;
                if (body == null || body.bodyName != act.body) return double.NaN;
                double mu = body.gravParameter, R = body.radius;
                double ra = R + act.ap_km * 1000;
                double V(double pe_km) { double rp = R + pe_km * 1000; return Math.Sqrt(mu * (2 / ra - 2 / (ra + rp))); }
                return V(plan.pe_km) - V(act.pe_km);
            }
            catch { return double.NaN; }
        }

        void LogOrbitResult(string reason)
        {
            var act = ActualNow();
            if (planned_orbit == null && act == null) return;
            double gap = PeGapDv(planned_orbit, act);
            string diff = planned_orbit != null && act != null && planned_orbit.body == act.body
                ? $" | error Ap {act.ap_km - planned_orbit.ap_km:+0.0;-0.0} Pe {act.pe_km - planned_orbit.pe_km:+0.0;-0.0} km, inc {act.inc - planned_orbit.inc:+0.00;-0.00}°" +
                  (planned_orbit.enc_body != null && act.enc_body == planned_orbit.enc_body ? $", {act.enc_body} Pe {act.enc_pe_km - planned_orbit.enc_pe_km:+0.0;-0.0} km" : "") +
                  (planned_orbit.enc_body != null && act.enc_body != planned_orbit.enc_body ? $", ENCOUNTER {(act.enc_body ?? "lost")}" : "") +
                  (double.IsNaN(gap) ? "" : $", Pe gap = {gap:+0.0;-0.0} m/s at Ap")
                : "";
            logger.LogInfo($"[Burn] orbit result ({reason}, node Δv {maneuver?.BurnRequiredDV ?? double.NaN:n1} m/s, count said {remaining_dv:n1} left, solver {solver_remaining:n1}): " +
                           $"planned ({planned_source}) {planned_orbit?.ToString() ?? "?"}" +
                           (game_predicted != null ? $"; game's finite-burn prediction Ap {game_predicted.ap_km:n1} Pe {game_predicted.pe_km:n1} km" : "") + $" | actual {act?.ToString() ?? "?"}{diff}");
        }

        Vector3d initial_dir = Vector3d.zero;

        // The game's maneuver solver can hand back NaN (2026-11-14: a stage-1 apoapsis burn sat at
        // throttle 0 for 76 s, Math.Sign throwing every frame, because the burn's reference
        // direction was taken once at Start while it was NaN). Now the reference is re-taken from
        // the first finite value, NaN frames are skipped, and after NaNTimeoutS the burn ends so
        // the pipeline can carry on (Stage1Burn separates, FinalCircularize re-plans).
        const double NaNTimeoutS = 3;
        double nan_since = -1;
        static bool Finite(Vector3d v) =>
            !(double.IsNaN(v.x) || double.IsNaN(v.y) || double.IsNaN(v.z) ||
              double.IsInfinity(v.x) || double.IsInfinity(v.y) || double.IsInfinity(v.z));
        int sign = 0;
        float angle;
        bool log_geometry_at_ignition;
        double solver_remaining = double.NaN;

        public double UT = 0;

        // [Burn] log: ignition, every LogPeriodS while burning, and the end - nothing about the
        // burn reached the log before 2026-11-13, when two circularisations went badly wrong
        const double LogPeriodS = 2.0;
        double next_log_ut;
        double ignition_ut;

        void LogBurn(string what)
        {
            var v = current_vessel?.VesselComponent;
            var o = v?.Orbit;
            if (o == null) return;
            double R = o.referenceBody.radius;
            double now = GeneralTools.Game.UniverseModel.UniverseTime;
            logger.LogInfo($"[Burn] {what}: {(now - UT >= 0 ? "+" : "")}{now - UT:n1}s from planned ignition, remaining {remaining_dv:n1} m/s" +
                           (owning ? $" (delivered {delivered_dv:n1}, game solver says {solver_remaining:n1}{(trimming ? ", trimming on solver" : "")})" : "") + ", " +
                           $"{(owning ? "nose off node" : "angle off start")} {angle:n1}°, throttle {last_throttle:n2}, Ap {(o.Apoapsis - R) / 1000:n1} Pe {(o.Periapsis - R) / 1000:n1} km, " +
                           $"inc {o.inclination:n2}°, mass {v.totalMass:n2} t");
        }

        public override void Update()
        {
            if (maneuver == null) return;

            if (finished)
                return;

            if (mode == Mode.Waiting)
            {
                start_dt = UT - GeneralTools.Game.UniverseModel.UniverseTime;
                if (start_dt > 0)
                {
                    status_line = $"Ignition in {StrTool.DurationToString(start_dt)}";
                    // FIDO's own burn time (the game's timer can be wildly off, and assumes full thrust)
                    double own_t = OwnBurnTime();
                    if (!double.IsNaN(own_t))
                        status_line += $" - burn {StrTool.DurationToString(own_t)}" + (max_accel > 0 && burn_dV.full_dv > max_accel ? $" at {max_accel:0.#} m/s²" : "");
                    set_throttle(0);
                    return;
                }
                else
                {
                    mode = Mode.Burning;
                    ignition_ut = GeneralTools.Game.UniverseModel.UniverseTime;
                    next_log_ut = 0;
                    owning = BurnManeuverSettings.own_burn.V;
                    delivered_dv = 0;
                    last_count_ut = ignition_ut;
                    remaining_dv = maneuver.BurnRequiredDV;
                    LogBurn($"ignition (node Δv {maneuver.BurnRequiredDV:n1} m/s, FIDO burn time {OwnBurnTime():n1} s, game's {maneuver.BurnDuration:n1} s" +
                            $"{(owning ? "" : ", solver burn")})");
                    log_geometry_at_ignition = true;
                    game_predicted = PlannedAfterNode();
                    planned_orbit = OwnPlanned();
                    if (planned_orbit != null) planned_source = "FIDO, instant burn";
                    else { planned_orbit = game_predicted; game_predicted = null; }

                    if (BurnManeuverSettings.rotate_during_burn.V)
                        SASTool.setAutoPilot(AutopilotMode.Maneuver);
                    else
                        SASTool.setAutoPilot(AutopilotMode.StabilityAssist);

                }
            }

            if (mode == Mode.Burning)
            {
                burn_dV.LateUpdate();

                if (maneuver == null) return;

                // ActiveVessel = GameManager.Instance?.Game?.ViewController?.GetActiveVehicle(true)?.GetSimVessel(true);
                double ut = 0;

                Vector velocity_after_maneuver = current_vessel.VesselComponent.Orbiter.ManeuverPlanSolver.GetVelocityAfterFirstManeuver(out ut);

                double dt = ut - GeneralTools.Game.UniverseModel.UniverseTime;

                // allow time warp up to what the auto warp can do.
                int max_warp_index = WarpToSettings.compute_wanted_warp_index(dt);
                if (max_warp_index == 1)
                    max_warp_index = 0; // no x2 speed

                if (max_warp_index < TimeWarpTools.CurrentRateIndex)
                    TimeWarpTools.SetRateIndex(max_warp_index, false);

                var current_vel = current_vessel.VesselComponent.Orbit.GetOrbitalVelocityAtUTZup(ut);
                double now_ut = GeneralTools.Game.UniverseModel.UniverseTime;
                if (log_geometry_at_ignition)
                {
                    log_geometry_at_ignition = false;
                    LogGeometry("ignition", velocity_after_maneuver, ut, current_vel);
                }
                var delta_speed_vector = velocity_after_maneuver.vector - current_vel;
                // the solver's view, kept for the log (and used when own_burn is off)
                solver_remaining = Finite(delta_speed_vector)
                    ? (Finite(initial_dir) && initial_dir.sqrMagnitude > 1e-6 ? Math.Sign(Vector3d.Dot(initial_dir, delta_speed_vector)) : 1) * delta_speed_vector.magnitude
                    : double.NaN;

                if (owning)
                {
                    double own = OwnRemaining(now_ut, out double a);
                    angle = (float)a;
                    if (no_dir_since >= 0)
                    {
                        if (now_ut - no_dir_since > LostNodeS)
                        {
                            remaining_dv = own;
                            logger.LogWarning($"[Burn] no node direction for {LostNodeS:n0} s - ending the burn");
                            Finished("node lost");
                            return;
                        }
                        if (now_ut - no_dir_since > 0.25) set_throttle(0);
                        return;
                    }
                    bool solver_ok = !double.IsNaN(solver_remaining) && Math.Abs(solver_remaining) < TrimTrustDv;
                    if (SolverTrim && !trimming && own < TrimBelowDv && solver_ok)
                    {
                        trimming = true;
                        logger.LogInfo($"[Burn] trim: {own:n1} m/s left by FIDO's count, {solver_remaining:n1} by the game's solver - finishing on the solver");
                    }
                    if (trimming && solver_ok)
                    {
                        remaining_dv = solver_remaining;
                        if (last_remaining_dv > 0 && last_remaining_dv < 1 && remaining_dv > last_remaining_dv)
                        {
                            Finished("overshoot");
                            return;
                        }
                    }
                    else remaining_dv = own;
                }
                else if (!Finite(delta_speed_vector))
                {
                    if (nan_since < 0)
                    {
                        nan_since = now_ut;
                        logger.LogWarning("[Burn] maneuver solver returned NaN - holding until it recovers");
                    }
                    if (now_ut - nan_since > NaNTimeoutS)
                    {
                        logger.LogWarning($"[Burn] maneuver solver NaN for {NaNTimeoutS:n0} s - ending this burn so the flight can carry on");
                        Finished("solver NaN");
                    }
                    else if (now_ut - nan_since > 0.5) set_throttle(0);
                    return;
                }
                if (nan_since >= 0)
                {
                    logger.LogInfo($"[Burn] maneuver solver recovered after {now_ut - nan_since:n1} s");
                    nan_since = -1;
                }
                if (!owning)
                {
                    if (!Finite(initial_dir) || initial_dir.sqrMagnitude < 1e-6) initial_dir = delta_speed_vector;
                    sign = Math.Sign(Vector3d.Dot(initial_dir, delta_speed_vector));

                    angle = (float)Vector3d.Angle(initial_dir, delta_speed_vector);
                    remaining_dv = sign * delta_speed_vector.magnitude;

                    if (last_remaining_dv > 0 && last_remaining_dv < 1 && remaining_dv > last_remaining_dv)
                    {
                        Finished("overshoot");
                        return;
                    }
                }

                last_remaining_dv = remaining_dv;

                if (end_on_flameout && now_ut - ignition_ut > FlameoutGraceS)
                {
                    bool no_thrust = last_throttle > FlameoutMinThrottle && burn_dV.actual_dv < 0.01f;
                    if (!no_thrust) no_thrust_since = -1;
                    else if (no_thrust_since < 0) no_thrust_since = now_ut;
                    else if (now_ut - no_thrust_since > FlameoutHoldS)
                    {
                        logger.LogInfo($"[Burn] flameout with {remaining_dv:n1} m/s left - ending the burn");
                        Finished("flameout");
                        return;
                    }
                }

                // var required_dv = maneuver.BurnRequiredDV;
                // remaining_dv = required_dv - burn_dV.burned_dV;
                if (remaining_dv <= BurnManeuverSettings.max_dv_error.V)
                {
                    Finished("complete");
                    return;
                }
                else
                {
                    compute_throttle();
                    // ramp up over IgnitionRampS: on 30 Nov the upper stage was twisted 2.7° off in
                    // pitch and yaw within 1.7 s of going straight to full throttle (gimbal/SAS too slow)
                    double since = now_ut - ignition_ut;
                    if (since < IgnitionRampS) needed_throttle = Mathf.Min(needed_throttle, (float)System.Math.Max(0.05, since / IgnitionRampS));
                    set_throttle(needed_throttle);
                    status_line = $"{remaining_dv:n2} m/s remaining";
                    if (now_ut >= next_log_ut)
                    {
                        next_log_ut = now_ut + LogPeriodS;
                        LogBurn("burning");
                        logger.LogInfo($"[Burn]   {Pointing()}");
                    }
                }
            }
        }

        void Finished(string reason)
        {
            end_reason = reason;
            status_line = $"Burn complete - {remaining_dv:n2} m/s error";
            set_throttle(0);
            finished = true;
            LogBurn($"complete ({reason}) after {GeneralTools.Game.UniverseModel.UniverseTime - ignition_ut:n1}s");
            LogOrbitResult(reason);
        }

        float last_throttle = -1;

        public void set_throttle(float throttle)
        {
            throttle = Mathf.Clamp01(throttle);
            current_vessel.SetThrottle(throttle);
            last_throttle = throttle;
        }

        public void compute_throttle()
        {
            if (remaining_dv <= 0)
            {
                needed_throttle = 0;
                return;
            }

            remaining_full_burn_time = (float)(remaining_dv / burn_dV.full_dv);
            if (remaining_full_burn_time >= 1)
            {
                needed_throttle = 1;
                CapThrottle();
                return;
            }

            needed_throttle = remaining_full_burn_time * BurnManeuverSettings.burn_adjust.V;
            CapThrottle();
        }

        void CapThrottle()
        {
            if (max_accel > 0 && burn_dV.full_dv > max_accel)
                needed_throttle = Mathf.Min(needed_throttle, (float)(max_accel / burn_dV.full_dv));
        }

        public override void updateUI(VisualElement root_el, FullStatus st)
        {
            switch (mode)
            {
                case Mode.Waiting:
                    st.Status("Standing by...");
                    st.Console(status_line);
                    break;
                case Mode.Burning:
                    st.Warning("Burning!");
                    if (maneuver.BurnRequiredDV >= 0)
                        st.Progress(remaining_dv / maneuver.BurnRequiredDV, $"{remaining_dv:n1} m/s");

                    // dV remaining and time remaining on one line so they read side by side
                    // instead of stacked as two separate console lines.
                    st.Console($"{status_line}    |    {StrTool.DurationToString(remaining_full_burn_time)}");
                    break;
            }

            if (FidoSettings.debug_mode.V)
            {
                if (maneuver == null) return;
                st.Console("-----------------");
                //st.Console($"start_dt {Tools.remainingStartTime(maneuver)}");
                //st.Console($"end_dt {Tools.remainingEndTime(maneuver)}");

                st.Console($"BurnRequiredDV {maneuver.BurnRequiredDV}");
                st.Console($"angle {angle}");
                st.Console($"sign {sign}");
                st.Console($"remaining_dv {remaining_dv}");
                st.Console($"remaining_full_burn_time {remaining_full_burn_time}");
                st.Console($"needed_throttle {needed_throttle}");

                //burn_dV.onGUI();
            }
        }
    }
}
