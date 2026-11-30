using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using KSP.Modules;
using KSP.OAB;
using KSP.Sim.DeltaV;
using UnityEngine;

namespace Fido.Lift.Next
{
    /// <summary>
    /// VAB balance check (2026-11-30): for every engine stage, does the thrust line pass through the
    /// centre of mass of what is still attached when that stage burns?
    ///
    /// Found on the R2-2 upper stage: six satellite modules each with one RA-2 dish, all on the same
    /// side, put the CoM ~80 mm off the Terrier's axis. Every circularisation burn twisted the stage
    /// 2.5° in pitch and yaw before the slow gimbal caught it (the flight's ThrustAlignment line
    /// measured 81 mm; the craft file gave ~77 mm, same direction).
    ///
    /// Per engine stage S (stages fire from the highest number down): parts still attached are those
    /// with DecoupleStage &lt; S; engines burning are those already activated (ActivationStage &gt;= S)
    /// and still attached. The resultant thrust line (thrustTransforms, force = -forward, weighted by
    /// the engine's vacuum thrust) is compared with the CoM twice: tanks full and tanks empty (a
    /// bound - an off-centre mass weighs more once the fuel is gone). Reported per stage:
    ///   miss      how far the thrust line passes from the CoM, mm
    ///   needs     the gimbal angle that would put the thrust through the CoM, vs the gimbal range
    ///   from      the parts pulling the CoM off the line, grouped by part type
    /// </summary>
    public static class BalanceCheck
    {
        public const double WarnMm = 20;           // above this the burn starts with a noticeable twist
        public const double CriticalGimbalShare = 1; // needs more than the gimbal has

        public class StageResult
        {
            public int stage;
            public string engines = "";
            public double missMm, missFullMm, missEmptyMm, needDeg, gimbalDeg = double.NaN;
            public string from = "";
            public IObjectAssemblyPart worstPart;
            public bool Warn => missMm > WarnMm;
            public bool Critical => Warn && (double.IsNaN(gimbalDeg) || gimbalDeg <= 0 || needDeg > gimbalDeg * CriticalGimbalShare);
        }

        public class Result
        {
            public string problem;
            public List<StageResult> stages = new();
            public StageResult Worst => stages.OrderByDescending(s => s.missMm).FirstOrDefault();
            public bool Warn => Worst?.Warn == true;
            public bool Critical => Worst?.Critical == true;

            public string Short()
            {
                if (problem != null) return "balance: " + problem;
                var w = Worst;
                if (w == null) return "balance: no engine stages";
                if (!w.Warn) return $"balance OK ({w.missMm:n0} mm)";
                return $"OFF-BALANCE stage {w.stage}: {w.missMm:n0} mm" + (w.from.Length > 0 ? $" ({w.from})" : "");
            }

            public string Title()
            {
                var w = Worst;
                if (w == null) return "";
                string gimbal = double.IsNaN(w.gimbalDeg) || w.gimbalDeg <= 0 ? "no gimbal" : $"needs {w.needDeg:n1}° of {w.gimbalDeg:n1}° gimbal";
                return $"Off balance: stage {w.stage} CoM {w.missMm:n0} mm off the thrust line ({gimbal})" +
                       (w.from.Length > 0 ? $" - {w.from}" : "");
            }

            public string Summary()
            {
                if (problem != null) return "balance: " + problem;
                if (stages.Count == 0) return "balance: no engine stages";
                return "balance: " + string.Join("; ", stages.Select(s =>
                    $"stage {s.stage} [{s.engines}] miss {s.missFullMm:n0} mm full / {s.missEmptyMm:n0} mm empty, needs {s.needDeg:n2}° " +
                    $"(gimbal {(double.IsNaN(s.gimbalDeg) ? "none" : $"{s.gimbalDeg:n1}°")})" + (s.from.Length > 0 ? $", from {s.from}" : "")));
            }
        }

        static readonly FieldInfo GimbalDataField =
            typeof(Module_Gimbal).GetField("dataGimbal", BindingFlags.Instance | BindingFlags.NonPublic);

        struct Mass { public IObjectAssemblyPart part; public Vector3d pos; public double wet, dry; public string name; }
        struct Thrust { public Vector3d pos, force; public double gimbalDeg; public string name; }

        public static Result ForAssembly(IObjectAssembly assembly)
        {
            var r = new Result();
            try
            {
                if (assembly?.Parts == null) { r.problem = "no craft"; return r; }
                var parts = assembly.Parts.Where(p => p != null).ToList();

                // vacuum thrust per engine part from the game's Δv data (weights only)
                var thrust_of = new Dictionary<string, double>();
                var infos = assembly.VesselDeltaV?.EngineInfo;
                if (infos != null)
                    foreach (var e in infos)
                        if (e?.Part != null) thrust_of[e.Part.GlobalId.ToString()] = Math.Max(thrust_of.TryGetValue(e.Part.GlobalId.ToString(), out var t) ? t : 0, e.ThrustVectorVac.magnitude);

                var engines = new List<(IObjectAssemblyPart part, List<Thrust> lines)>();
                foreach (var p in parts)
                {
                    var lines = EngineLines(p, thrust_of);
                    if (lines != null && lines.Count > 0) engines.Add((p, lines));
                }
                if (engines.Count == 0) return r;

                var masses = parts.Select(p => new Mass
                {
                    part = p,
                    pos = PartCoM(p),
                    wet = Math.Max(0, p.TotalMass),
                    dry = Math.Max(0, p.DryMass),
                    name = p.AvailablePart?.PartData?.partName ?? p.PartName ?? "?",
                }).ToList();

                foreach (int S in engines.Select(e => e.part.ActivationStage).Where(s => s >= 0).Distinct().OrderByDescending(s => s))
                {
                    var attached = masses.Where(m => m.part.DecoupleStage < S).ToList();
                    var burning = engines.Where(e => e.part.ActivationStage >= S && e.part.DecoupleStage < S).ToList();
                    if (attached.Count == 0 || burning.Count == 0) continue;

                    var lines = burning.SelectMany(e => e.lines).ToList();
                    Vector3d F = Vector3d.zero;
                    foreach (var l in lines) F += l.force;
                    if (F.magnitude < 1e-9) continue;
                    Vector3d axis = F.normalized;
                    // thrust-weighted point on the resultant line
                    Vector3d P = Vector3d.zero;
                    double fw = 0;
                    foreach (var l in lines) { P += l.pos * l.force.magnitude; fw += l.force.magnitude; }
                    P /= fw;

                    var sr = new StageResult
                    {
                        stage = S,
                        engines = string.Join(", ", burning.GroupBy(e => e.lines[0].name).Select(g => g.Count() > 1 ? $"{g.Count()}× {g.Key}" : g.Key)),
                    };
                    var gimbals = lines.Select(l => l.gimbalDeg).Where(g => g > 0).ToList();
                    sr.gimbalDeg = gimbals.Count > 0 ? gimbals.Min() : double.NaN;

                    Vector3d com_full = CoM(attached, m => m.wet), com_empty = CoM(attached, m => m.dry);
                    Vector3d Lat(Vector3d x) { var d = x - P; return d - axis * Vector3d.Dot(d, axis); }
                    var lat_full = Lat(com_full);
                    var lat_empty = Lat(com_empty);
                    sr.missFullMm = lat_full.magnitude * 1000;
                    sr.missEmptyMm = lat_empty.magnitude * 1000;
                    bool empty_worse = sr.missEmptyMm > sr.missFullMm;
                    sr.missMm = Math.Max(sr.missFullMm, sr.missEmptyMm);
                    var com = empty_worse ? com_empty : com_full;
                    var lat = empty_worse ? lat_empty : lat_full;
                    double along = Math.Max(0.1, Vector3d.Dot(com - P, axis));
                    sr.needDeg = Math.Atan2(lat.magnitude, along) * 180 / Math.PI;

                    if (sr.missMm > 1)
                    {
                        // which parts pull the CoM that way: mass x sideways offset along the miss direction
                        Vector3d u = lat.normalized;
                        Func<Mass, double> w = empty_worse ? (m => m.dry) : (m => m.wet);
                        var score = attached.Select(m => (m, s: w(m) * Vector3d.Dot(Lat(m.pos), u))).ToList();
                        double total = score.Where(x => x.s > 0).Sum(x => x.s);
                        var groups = score.Where(x => x.s > 0).GroupBy(x => x.m.name)
                            .Select(g => (name: g.Key, n: g.Count(), s: g.Sum(x => x.s)))
                            .OrderByDescending(g => g.s).Take(2)
                            .Where(g => total > 0 && g.s > 0.2 * total).ToList();
                        sr.from = string.Join(", ", groups.Select(g => $"{(g.n > 1 ? $"{g.n}× " : "")}{g.name}"));
                        sr.worstPart = score.OrderByDescending(x => x.s).First().m.part;
                    }
                    r.stages.Add(sr);
                }
            }
            catch (Exception e) { r.problem = "failed: " + e.Message; }
            return r;
        }

        static Vector3d CoM(List<Mass> ms, Func<Mass, double> mass)
        {
            Vector3d sum = Vector3d.zero;
            double total = 0;
            foreach (var m in ms) { double k = mass(m); sum += m.pos * k; total += k; }
            return total > 0 ? sum / total : Vector3d.zero;
        }

        static Vector3d PartCoM(IObjectAssemblyPart p)
        {
            try
            {
                var off = p.AvailablePart?.PartData?.coMassOffset ?? Vector3.zero;
                if (p.PartTransform != null) return (Vector3d)p.PartTransform.TransformPoint(off);
            }
            catch (Exception) { }
            return (Vector3d)p.WorldPosition;
        }

        // thrust lines of one engine part in the VAB (null if it isn't an engine)
        static List<Thrust> EngineLines(IObjectAssemblyPart p, Dictionary<string, double> thrust_of)
        {
            Module_Engine engine = null;
            Module_Gimbal gimbal = null;
            if (p.Modules != null)
                foreach (var m in p.Modules.Values)
                {
                    if (m is Module_Engine me && engine == null) engine = me;
                    if (m is Module_Gimbal mg && gimbal == null) gimbal = mg;
                }
            if (engine == null) return null;

            double range = double.NaN;
            try { if (gimbal != null && GimbalDataField?.GetValue(gimbal) is Data_Gimbal dg && dg.isEnabled.GetValue()) range = dg.gimbalRange * dg.gimbalLimiter.GetValue() / 100.0; }
            catch (Exception) { }

            var transforms = new List<Transform>();
            try { var tt = engine.currentEngineModeData?.ThrustTransforms; if (tt != null) transforms.AddRange(tt.Where(t => t != null)); }
            catch (Exception) { }
            if (transforms.Count == 0 && p.PartTransform != null)
                transforms.AddRange(p.PartTransform.GetComponentsInChildren<Transform>(true)
                    .Where(t => t != null && t.name.IndexOf("thrustTransform", StringComparison.OrdinalIgnoreCase) >= 0));
            if (transforms.Count == 0 && p.PartTransform != null) transforms.Add(p.PartTransform);

            double thrust = thrust_of.TryGetValue(((IDeltaVPart)p).GlobalId.ToString(), out var t0) && t0 > 0 ? t0 : 1;
            string name = p.AvailablePart?.PartData?.partName ?? p.PartName ?? "engine";
            var lines = new List<Thrust>();
            foreach (var t in transforms)
            {
                Vector3d f = -(Vector3d)t.forward;
                if (Vector3d.Dot(f, Vector3d.up) < 0) f = -f; // rockets stand up in the VAB; push is upward
                lines.Add(new Thrust { pos = t.position, force = f.normalized * (thrust / transforms.Count), gimbalDeg = range, name = name });
            }
            return lines;
        }
    }
}
