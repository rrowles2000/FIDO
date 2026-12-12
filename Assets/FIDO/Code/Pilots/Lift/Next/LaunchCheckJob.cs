using System;
using System.Diagnostics;
using System.Threading.Tasks;
using Fido.Lift.Stage1;
using KTools;
using ILogger = SpaceWarp2.API.Logging.ILogger;

namespace Fido.Lift.Next
{
    /// <summary>
    /// The pad's launch check off the main thread (2026-12-01, research 03): training (~200 simulated flights,
    /// 28-89 ms) plus the final simulated flight used to freeze the game for 79-164 ms on the pad. Now:
    ///   Begin (main thread)   reads everything from the game: craft memory (start / flown weights), a private copy
    ///                         of the calibration, and LaunchCheck.Env (planet, atmosphere tables, drag settings)
    ///   Work  (worker thread) BehaviourTrainer.Train + LaunchCheck.Run on that data only - no game objects, no
    ///                         Unity calls, no logging, no files
    ///   Finish (main thread)  the [Train] log lines, CraftMemory.SaveTraining, and hands back ctx with the weights
    /// The same inputs and the same RNG seed give the same weights as the old same-thread path, which still runs
    /// when the setting perf.worker_threads is off (Begin then does the work at once). The model must not change
    /// while a job runs: callers build a fresh Stage1Model for each check and leave it alone until Finish.
    /// </summary>
    public sealed class LaunchCheckJob
    {
        public static Setting<bool> worker_threads = new("perf.worker_threads", true);
        // the first worker check of each game session is also trained the old way on the main thread (from the game's
        // live data) and compared: "[FIDO.Perf] worker check matches" - proof that the worker path changes nothing
        public static Setting<bool> verify_first = new("perf.verify_first_worker_check", true);
        static bool verified;

        public readonly Stage1Model model;
        readonly PolicyContext ctxIn;
        readonly double headingDeg, targetApKm, capKm;
        readonly LaunchCheck.Calibration calibration;
        readonly BehaviourWeights start;
        readonly BehaviourWeights? anchor;
        readonly LaunchCheck.Env env;
        readonly Task task;

        public BehaviourTrainer.Outcome trained;
        public LaunchCheck.Result check;
        public PolicyContext ctx;         // ctxIn with the trained weights
        public Exception error;
        public long workMs;               // CPU time of Work (on whichever thread ran it)
        public bool onWorker;
        readonly Stopwatch wall = Stopwatch.StartNew();

        public bool Done => task == null || task.IsCompleted;
        public long WallMs => wall.ElapsedMilliseconds;

        LaunchCheckJob(Stage1Model model, PolicyContext ctx, double headingDeg, double targetApKm,
                       LaunchCheck.Calibration calibration, double capKm)
        {
            this.model = model;
            ctxIn = ctx;
            this.headingDeg = headingDeg;
            this.targetApKm = targetApKm;
            this.capKm = capKm;
            this.calibration = calibration?.Clone() ?? new LaunchCheck.Calibration();
            start = CraftMemory.GetWeights(model) ?? BehaviourWeights.Default;
            anchor = CraftMemory.GetFlownWeights(model);
            env = LaunchCheck.Env.From(model, targetApKm);
            onWorker = worker_threads.V;
            if (onWorker) task = Task.Run(Work);
            else Work();
        }

        /// <summary>Main thread. Null if the model can't be simulated (the caller falls back to LaunchCheck.Run's problem).</summary>
        public static LaunchCheckJob Begin(Stage1Model model, PolicyContext ctx, double headingDeg, double targetApKm,
                                           LaunchCheck.Calibration calibration, double capKm)
        {
            if (model == null || !model.valid) return null;
            return new LaunchCheckJob(model, ctx, headingDeg, targetApKm, calibration, capKm);
        }

        void Work()
        {
            var sw = Stopwatch.StartNew();
            try
            {
                trained = BehaviourTrainer.Train(model, ctxIn, headingDeg, targetApKm, calibration, start, capKm, null, anchor,
                                                 BehaviourTrainer.TrustRadius, env);
                ctx = ctxIn;
                ctx.weights = trained.weights;
                check = LaunchCheck.Run(model, ctx, headingDeg, targetApKm, calibration, env);
            }
            catch (Exception e) { error = e; }
            workMs = sw.ElapsedMilliseconds;
        }

        /// <summary>Main thread, once Done: logs, stores the trained weights for the design. False if Work failed
        /// (the caller then runs the old same-thread path).</summary>
        public bool Finish(string vesselName, ILogger log)
        {
            if (error != null)
            {
                log?.LogWarning($"[FIDO.Perf] launch check on the worker thread failed ({error.GetType().Name}: {error.Message}) - running it here instead");
                return false;
            }
            BehaviourTrainer.LogOutcome(trained, log);
            if (onWorker && verify_first.V && !verified)
            {
                verified = true;
                var sw = Stopwatch.StartNew();
                var same = BehaviourTrainer.Train(model, ctxIn, headingDeg, targetApKm, calibration.Clone(), start, capKm, null, anchor);
                var w1 = trained.weights; var w2 = same.weights;
                bool match = same.score == trained.score && same.sims == trained.sims && w1.qScale == w2.qScale && w1.k == w2.k &&
                             w1.Kp == w2.Kp && w1.vMid == w2.vMid && w1.maxAoA == w2.maxAoA;
                if (match) log?.LogInfo($"[FIDO.Perf] worker check matches the same-thread training exactly (score {same.score:R}, {same.sims} flights; " +
                                        $"verified once per session, {sw.ElapsedMilliseconds} ms)");
                else log?.LogWarning($"[FIDO.Perf] worker check DIFFERS from the same-thread training: worker score {trained.score:R} weights {w1}, " +
                                     $"same-thread score {same.score:R} weights {w2} - using the same-thread result; set perf.worker_threads off and report this");
                if (!match)
                {
                    trained = same;
                    ctx = ctxIn; ctx.weights = same.weights;
                    check = LaunchCheck.Run(model, ctx, headingDeg, targetApKm, calibration);
                }
            }
            CraftMemory.SaveTraining(model, vesselName, trained.weights, trained.score);
            log?.LogInfo($"[FIDO.Perf] launch check: {workMs} ms of work {(onWorker ? "on a worker thread" : "on the main thread")}, " +
                         $"ready after {WallMs} ms ({trained.sims} simulated flights)");
            return true;
        }
    }
}
