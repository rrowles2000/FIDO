using System.Linq;
using KSP.Modules;
using KSP.Sim.impl;
using KSP.Sim.Maneuver;
using KSP2FlightAssistant.MathLibrary;
using KTools;
using UnityEngine.UIElements;
using Fido.UI;
using Fido.Controller;
using Fido.Node;
using Fido.KSPService;
using Fido.Landing;
using Fido.Lift.Stage1;
using ILogger = SpaceWarp2.API.Logging.ILogger;

namespace Fido.Lift
{
    // Stage-1 disposal, after Coasting has warped clear of the atmosphere: one prograde node at
    // apoapsis for stage 1 - enough to lift periapsis to the cap, or (most of) what stage 1 has
    // left - flown with the same Turn/Warp/Burn pipeline as FinalCircularize, then stage until the
    // marked separator has fired. Does nothing unless disposal mode is on.
    public class Stage1Burn : ExecuteController
    {
        public ILogger logger = SpaceWarp2.API.Logging.LogManager.GetLogger("FIDO.Lift.Stage1Burn");
        LiftSettings lift_settings;
        KSPVessel current_vessel;
        LiftPilot lift;

        public enum Mode { Settle, Verify, Turn, Warp, Burn, Separate, Ignite }
        public Mode mode;
        TurnTo turn = new TurnTo();
        WarpTo warp = new WarpTo();
        BurnManeuver burn = new BurnManeuver();
        ManeuverCreator maneuver_creator = new ManeuverCreator();
        public SingleExecuteController current_executor = new SingleExecuteController();
        ManeuverNodeData node;
        PartComponent separator;
        // seconds before the node to light stage 1 (the node sits on apoapsis, see CreateNode)
        double ignite_lead_s;
        const double LateTurnMaxDeg = 5;
        double settle_until, next_stage_ut;
        int stage_attempts;
        string status_line = "";
        // set when the run ends needing the player (the upper engine wouldn't light safely)
        public string problem;

        // PLANE: the node also turns the orbit into the plane the launch heading aims for. The climb
        // only flies the heading until cut-off (~700 m/s across the ground on R2-1), so the planet's
        // spin is mostly still in the velocity and a prograde node keeps that plane: Polar (355.6°)
        // gave 80.3° on 2026-11-24. Turning at apoapsis, while the speed is still low, costs little
        // (~16 m/s extra on a 1,474 m/s burn for Polar from R2-1). The game's node "normal" sign is
        // learned from its own prediction (as ConstellationPilot.polar_normal_sign).
        static double normal_sign = 1;
        const double PlaneDeadbandDeg = 0.3, PlaneMaxTurnDeg = 20;
        double plan_UT, plan_prograde, plan_normal_zup, target_inc = double.NaN, inc_before;
        int verify_tries;
        float verify_since;

        // Small margin under stage 1's modelled Δv. It was 3% (~36 m/s) so a dry stage couldn't
        // leave the burn hanging, but on 2026-11-14 (83 t) that left the node 22 m/s short of the
        // 55 km cap - Pe 34 km on every flight, the reserve carried down unused. Running dry is now
        // handled by the burn itself (BurnManeuver.end_on_flameout), so only model error is covered.
        public const double ReserveDv = 5;
        const double SettleSeconds = 2;
        const double SeparationGap = 4;  // s from stage-1 cut-off to upper ignition
        const double MinLead = 8;        // s to turn onto the node

        // seconds to burn dv from mass m0 (t) at thrust (kN) and Isp (s)
        public static double BurnTime(double m0, double thrustKN, double isp, double dv)
        {
            if (dv <= 0 || thrustKN <= 0 || isp <= 0) return 0;
            double ve = isp * 9.80665;
            return m0 * ve / thrustKN * (1 - System.Math.Exp(-dv / ve));
        }

        public Stage1Burn(LiftPilot lift, LiftSettings lift_settings)
        {
            current_vessel = FidoPlugin.Instance.current_vessel;
            this.lift = lift;
            this.lift_settings = lift_settings;
            sub_contollers.Add(current_executor);
            burn.end_on_flameout = true;
        }

        public override void Start()
        {
            base.Start();
            finished = false;
            problem = null;
            node = null;
            var vessel = current_vessel?.VesselComponent;
            separator = Stage1Model.FindMarkedSeparator(vessel);
            if (!lift_settings.next_s1_ap_burn.V || vessel == null || separator == null)
            {
                if (lift_settings.next_s1_ap_burn.V && vessel != null && separator == null)
                    logger.LogWarning("[Stage1Burn] no stage-1 separator marked (StageGroup) - skipping the stage-1 apoapsis burn");
                finished = true;
                return;
            }
            // Coasting may have left warp on: stop it and give the game a moment before planning.
            TimeWarpTools.SetRateIndex(0, false);
            current_vessel.SetThrottle(0);
            settle_until = GeneralTools.Current_UT + SettleSeconds;
            mode = Mode.Settle;
            status_line = "Stage 1: settling after warp";
        }

        bool SeparatorAttached()
        {
            var parts = current_vessel.VesselComponent?.SimulationObject?.PartOwner?.Parts;
            if (separator == null || parts == null) return false;
            foreach (var p in parts)
                if (ReferenceEquals(p, separator)) return true;
            return false;
        }

        void CreateNode()
        {
            var vessel = current_vessel.VesselComponent;
            KSP.Sim.IKeplerPatch orbit = vessel.Orbit;
            var body = orbit.referenceBody;
            double now = GeneralTools.Current_UT;
            Vector3d r_now = orbit.GetRelativePositionAtUTZup(now);
            Vector3d v_now = orbit.GetOrbitalVelocityAtUTZup(now);
            LandingTargeting.OrbitalElementsFromStateVectors(r_now, v_now, body.gravParameter,
                out _, out double apR, out double peR);
            double period = LandingTargeting.OrbitalPeriodFromStateVectors(r_now, v_now, body.gravParameter);
            double burn_UT = now + LandingTargeting.TimeToNextApoapsis(r_now, v_now, body.gravParameter, period);

            double cap_km = lift_settings.Stage1CapKm(body.hasAtmosphere ? body.atmosphereDepth / 1000 : 0);
            double capR = System.Math.Min(body.radius + cap_km * 1000.0, apR);
            double v_ap = VisVivaEquation.CalculateVelocity(apR, apR, peR, body.gravParameter);
            double v_cap = VisVivaEquation.CalculateVelocity(apR, apR, capR, body.gravParameter);
            double dv_cap = System.Math.Max(0, v_cap - v_ap);

            // what stage 1 has left (its last burn phase's Isp, down to its end mass)
            double dv_avail = double.PositiveInfinity;
            double m = vessel.totalMass;
            var model = Stage1Model.Build(vessel);
            Stage1Model.BurnPhase last = null, upper = null;
            if (model.valid)
            {
                last = model.phases[model.phases.Count - 1];
                upper = model.upperPhases[0];
                dv_avail = m > last.endMass ? last.ispVac * 9.80665 * System.Math.Log(m / last.endMass) : 0;
            }
            double dv = System.Math.Min(dv_cap, System.Math.Max(0, dv_avail - ReserveDv));

            // Centre the whole apoapsis burn - stage 1 plus whatever the upper stage still has to
            // add to circularise - on apoapsis. BurnManeuver ignites AT the node time, so on
            // 2026-10-20 (polar, stage 1 short: Pe -248 km at burnout) all 40 s of stage 1 burned
            // after apoapsis and the low-TWR upper stage started its 370 m/s falling at 74 km.
            // The node stays ON apoapsis (prograde is horizontal only there) and the engines are lit
            // early instead: moving the node itself early with a pure-prograde Δv plans an
            // eccentric orbit that the burn then steers to (FinalCircularize, 2026-11-13).
            double t1 = 0, t2 = 0;
            ignite_lead_s = 0;
            if (last != null)
            {
                double v_circ = VisVivaEquation.CalculateVelocity(apR, apR, apR, body.gravParameter);
                double dv2 = System.Math.Max(0, v_circ - v_ap - dv);
                t1 = BurnTime(m, last.thrustVac, last.ispVac, dv);
                t2 = BurnTime(upper.startMass, upper.thrustVac, upper.ispVac, dv2);
                ignite_lead_s = System.Math.Max(0, System.Math.Min((t1 + SeparationGap + t2) / 2, burn_UT - now - MinLead));
            }
            burn_UT = System.Math.Max(burn_UT, now + MinLead);
            lift.last_s1_burn_dv = dv;
            logger.LogInfo($"[Stage1Burn] Ap {(apR - body.radius) / 1000:n1} km, Pe {(peR - body.radius) / 1000:n1} km: " +
                           $"{dv_cap:n0} m/s to the {cap_km:n0} km cap, stage 1 has {dv_avail:n0} m/s " +
                           $"-> node {dv:n1} m/s on Ap at T+{burn_UT - now:n0} s, ignition {ignite_lead_s:n0} s early (stage 1 {t1:n0} s + upper {t2:n0} s, centred on Ap)");

            if (dv < 1)
            {
                StartSeparation("Stage 1: nothing to burn - separating");
                return;
            }
            status_line = $"Stage 1 apoapsis burn: {dv:n0} m/s";
            plan_UT = burn_UT;
            plan_prograde = dv;
            plan_normal_zup = 0;
            inc_before = orbit.inclination;
            verify_tries = 0;
            if (PlaneCorrection(orbit, body, burn_UT, dv, out double pro, out double nrm, out double turn_deg))
            {
                plan_prograde = pro;
                plan_normal_zup = nrm;
                logger.LogInfo($"[Stage1Burn] plane: heading {lift_settings.heading.V:n1}° aims for inc {target_inc:n2}° " +
                               $"(now {inc_before:n2}°) - turn {turn_deg:+0.00;-0.00}° at Ap: prograde {pro:n1} m/s, normal {nrm:n1} m/s " +
                               $"(total {System.Math.Sqrt(pro * pro + nrm * nrm):n1} vs {dv:n1} prograde only)");
            }
            PlaceNode();
        }

        void PlaceNode()
        {
            maneuver_creator.Update();
            maneuver_creator.RemoveAllNodesThenCreate(plan_UT, plan_prograde, created_node =>
            {
                node = created_node;
                if (plan_normal_zup != 0)
                {
                    mode = Mode.Verify;  // check the game's prediction before turning onto it
                    verify_since = UnityEngine.Time.unscaledTime;
                    return;
                }
                StartTurn();
            }, normal_sign * plan_normal_zup);
        }

        void StartTurn()
        {
            mode = Mode.Turn;
            current_executor.setController(turn);
            turn.StartManeuver(node);
        }

        // Prograde and normal (Zup orbit-normal r x v) parts of the apoapsis node that leave the
        // horizontal velocity at |v_h| + dv in the target plane's direction at that point. False
        // when there is nothing to correct (no launch latitude, within the deadband).
        bool PlaneCorrection(KSP.Sim.IKeplerPatch orbit, CelestialBodyComponent body, double ut, double dv,
                             out double prograde, out double normal_zup, out double turn_deg)
        {
            prograde = dv; normal_zup = 0; turn_deg = 0;
            target_inc = double.NaN;
            if (double.IsNaN(lift.launch_latitude)) return false;
            const double deg = System.Math.PI / 180.0;
            double v_orbit = Fido.Constellation.OrbitMath.CircularSpeed(body.gravParameter, body.radius + lift_settings.destination_Ap_km.V * 1000.0);
            target_inc = Fido.Constellation.OrbitMath.InclinationForHeading(lift_settings.heading.V, lift.launch_latitude, v_orbit,
                Fido.Constellation.OrbitMath.EquatorialSurfaceSpeed(body));

            Vector3d r = orbit.GetRelativePositionAtUTZup(ut);
            Vector3d v = orbit.GetOrbitalVelocityAtUTZup(ut);
            Vector3d up = r.normalized;
            Vector3d east = Vector3d.Cross(new Vector3d(0, 0, 1), up);   // spin axis is +z in the Zup frame
            if (east.magnitude < 1e-6) return false;                     // over a pole
            east = east.normalized;
            Vector3d north = Vector3d.Cross(up, east);
            Vector3d vh = v - Vector3d.Dot(v, up) * up;
            double vh_mag = vh.magnitude;
            if (vh_mag < 1) return false;

            double lat = System.Math.Asin(System.Math.Max(-1, System.Math.Min(1, up.z)));
            double ratio = System.Math.Cos(target_inc * deg) / System.Math.Max(System.Math.Cos(lat), 1e-6);
            double beta = System.Math.Asin(System.Math.Max(-1, System.Math.Min(1, ratio)));  // azimuth from north
            if (Vector3d.Dot(vh, north) < 0) beta = System.Math.PI - beta;                    // going south
            double cur = System.Math.Atan2(Vector3d.Dot(vh, east), Vector3d.Dot(vh, north));
            double dpsi = beta - cur;
            while (dpsi > System.Math.PI) dpsi -= 2 * System.Math.PI;
            while (dpsi < -System.Math.PI) dpsi += 2 * System.Math.PI;
            turn_deg = dpsi / deg;
            if (System.Math.Abs(turn_deg) < PlaneDeadbandDeg) return false;
            dpsi = System.Math.Max(-PlaneMaxTurnDeg * deg, System.Math.Min(PlaneMaxTurnDeg * deg, dpsi));

            double after = vh_mag + dv;
            prograde = after * System.Math.Cos(dpsi) - vh_mag;
            // +dpsi turns the velocity toward higher azimuth (cross(vh, up)); the orbit normal
            // cross(r, v) points the other way
            normal_zup = -after * System.Math.Sin(dpsi);
            return true;
        }

        // The planned orbit after the node, from the game's own solver: true = use it, false = it
        // was replanned (sign flipped, or the correction dropped), null = not solved yet.
        bool? VerifyPlane()
        {
            var solver = current_vessel?.VesselComponent?.Orbiter?.ManeuverPlanSolver;
            var trajectory = solver?.ManeuverTrajectory;
            if (trajectory == null || trajectory.Count == 0 || node == null) return null;
            var patch = trajectory.OfType<KSP.Sim.IKeplerPatch>()
                .Where(p => p.StartUT >= node.Time - 5)
                .OrderBy(p => p.StartUT)
                .FirstOrDefault();
            if (patch == null) return null;
            double after = patch.inclination;
            bool better = System.Math.Abs(after - target_inc) < System.Math.Abs(inc_before - target_inc);
            logger.LogInfo($"[Stage1Burn] plane: node gives inc {after:n2}° (was {inc_before:n2}°, target {target_inc:n2}°, normal sign {normal_sign:+0;-0}) - {(better ? "OK" : "wrong way")}");
            if (better) return true;
            verify_tries++;
            if (verify_tries == 1) normal_sign = -normal_sign;   // try the other sign
            else
            {
                logger.LogWarning("[Stage1Burn] plane: neither normal sign improves the inclination - burning prograde only");
                plan_prograde = lift.last_s1_burn_dv;
                plan_normal_zup = 0;
            }
            node = null;
            PlaceNode();
            return false;
        }

        // true if any engine left on board is lit; otherwise reports the activation stage of the
        // next engine to fire and whether a decoupler fires before or with it (higher stage index
        // fires first)
        bool UpperEngineIgnited(out int engine_stage, out bool decoupler_first)
        {
            engine_stage = -1;
            decoupler_first = false;
            var parts = current_vessel.VesselComponent?.SimulationObject?.PartOwner?.Parts;
            if (parts == null) return false;
            foreach (var p in parts)
            {
                if (!p.TryGetModule<PartComponentModule_Engine>(out var engine)) continue;
                if (engine.EngineIgnited) return true;
                engine_stage = System.Math.Max(engine_stage, p.ActivationStage);
            }
            foreach (var p in parts)
                if (p.HasModule<PartComponentModule_Decouple>() && p.ActivationStage >= engine_stage)
                    decoupler_first = true;
            return false;
        }

        void StartSeparation(string status)
        {
            var o = current_vessel?.VesselComponent?.Orbit;
            if (o != null)
            {
                lift.last_s1_sep_ap = (o.Apoapsis - o.referenceBody.radius) / 1000;
                lift.last_s1_sep_pe = (o.Periapsis - o.referenceBody.radius) / 1000;
            }
            status_line = status;
            current_vessel.SetThrottle(0);
            mode = Mode.Separate;
            stage_attempts = 0;
            next_stage_ut = GeneralTools.Current_UT + 0.3;
        }

        public override void Update()
        {
            if (finished) return;
            double now = GeneralTools.Current_UT;
            switch (mode)
            {
                case Mode.Settle:
                    maneuver_creator.Update();
                    if (now >= settle_until && node == null)
                    {
                        CreateNode();
                        settle_until = double.PositiveInfinity; // once
                    }
                    return;

                case Mode.Verify:
                    maneuver_creator.Update();
                    if (node == null) return;  // being replanned
                    var ok = VerifyPlane();
                    if (ok == true) StartTurn();
                    else if (ok == null && UnityEngine.Time.unscaledTime - verify_since > 3)
                    {
                        logger.LogInfo("[Stage1Burn] plane: no prediction after 3 s - flying the node unchecked");
                        StartTurn();
                    }
                    return;

                case Mode.Separate:
                    // stage until the marked separator has fired (stage 1 may still have booster stages)
                    if (SeparatorAttached() && stage_attempts < 6)
                    {
                        if (now >= next_stage_ut)
                        {
                            current_vessel.VesselComponent.ActivateNextStage();
                            stage_attempts++;
                            next_stage_ut = now + 0.5;
                        }
                        return;
                    }
                    logger.LogInfo($"[Stage1Burn] separated after {stage_attempts} staging(s)");
                    Fido.Lift.Next.DebrisTracker.RegisterNew();
                    status_line = "Stage 1 separated - lighting the upper stage";
                    mode = Mode.Ignite;
                    stage_attempts = 0;
                    next_stage_ut = now + 0.5;
                    return;

                case Mode.Ignite:
                    // Separation alone leaves the upper engine off unless it shares the separator's
                    // stage; stage on until it lights - but never fire a stage that would also
                    // release a decoupler (e.g. a satellite).
                    if (now < next_stage_ut) return;
                    if (!UpperEngineIgnited(out int engine_stage, out bool decoupler_first) && stage_attempts < 3)
                    {
                        if (engine_stage < 0 || decoupler_first)
                        {
                            logger.LogWarning($"[Stage1Burn] upper engine not lit and not safe to stage " +
                                              $"(engine stage {engine_stage}, decoupler first {decoupler_first}) - light it by hand");
                            status_line = "Upper engine is off - stage it by hand";
                            problem = status_line;
                            finished = true;
                            return;
                        }
                        current_vessel.VesselComponent.ActivateNextStage();
                        stage_attempts++;
                        next_stage_ut = now + 0.5;
                        return;
                    }
                    logger.LogInfo($"[Stage1Burn] upper engine lit after {stage_attempts} staging(s)");
                    status_line = "Stage 1 separated, upper engine lit";
                    finished = true;
                    return;
            }

            if (node == null) return;
            base.Update();

            // TurnTo waits for 0.5° and settled rotation; on 2026-11-13 run 2 that took ~48 s and the
            // burn lit 10 s late, so the upper stage's burn ended up entirely after apoapsis
            // (Ap 110 / Pe 66 km). At the ignition time, close enough is good enough: SAS keeps
            // steering onto the node during the burn.
            if (mode == Mode.Turn && node != null && GeneralTools.Current_UT >= node.Time - ignite_lead_s - 0.5 &&
                turn.angle < LateTurnMaxDeg)
            {
                logger.LogInfo($"[Stage1Burn] ignition time reached while still lining up ({turn.angle:n1}° off) - burning, SAS keeps turning");
                mode = Mode.Burn;
                current_executor.setController(burn);
                burn.StartManeuver(node);
                burn.UT = node.Time - ignite_lead_s;
                return;
            }

            if (!current_executor.finished) return;
            switch (mode)
            {
                case Mode.Turn:
                    mode = Mode.Warp;
                    current_executor.setController(warp);
                    warp.StartManeuver(node);
                    warp.UT = node.Time - ignite_lead_s;
                    break;
                case Mode.Warp:
                    mode = Mode.Burn;
                    current_executor.setController(burn);
                    burn.StartManeuver(node);
                    burn.UT = node.Time - ignite_lead_s;
                    break;
                case Mode.Burn:
                    maneuver_creator.Update();
                    maneuver_creator.RemoveNode(node);
                    node = null;
                    var orbit = current_vessel.VesselComponent.Orbit;
                    logger.LogInfo($"[Stage1Burn] burn complete: Ap {(orbit.Apoapsis - orbit.referenceBody.radius) / 1000:n1} km, " +
                                   $"Pe {(orbit.Periapsis - orbit.referenceBody.radius) / 1000:n1} km, mass {current_vessel.VesselComponent.totalMass:n2} t");
                    StartSeparation("Stage 1 burn complete - separating");
                    break;
            }
        }

        public override void updateUI(VisualElement root_el, FullStatus st)
        {
            st.Status(string.IsNullOrEmpty(status_line) ? "Stage 1 burn" : status_line);
        }

        public override void UpdateInfoRows(System.Action<string, string> addRow)
        {
            addRow("Stage 1", status_line);
            addRow("Step", mode.ToString());
        }
    }
}
