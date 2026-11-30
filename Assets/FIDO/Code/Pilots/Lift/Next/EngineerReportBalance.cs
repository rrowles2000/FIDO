using System;
using System.Collections.Generic;
using System.Reflection;
using KSP.Game;
using KSP.OAB;
using KSP.Sim.Definitions;
using ILogger = ReduxLib.Logging.ILogger;

namespace Fido.Lift.Next
{
    /// <summary>
    /// Adds FIDO's balance check (BalanceCheck) to the game's own Engineer's Report in the VAB, so a
    /// design change that puts the CoM off an engine's thrust line shows up there as a concern, and
    /// clears when it is fixed. Hovering the line outlines the part pulling the CoM furthest off.
    ///
    /// The report keeps its checkers in a private List&lt;EngineeringReportFlawItem&gt; "checklist" built
    /// once per VAB session (ObjectAssemblyEngineerReport.BuildChecklist) and runs every item's
    /// Check on each update - so one extra item is appended there by reflection. Its title and
    /// severity are DataContext properties set at construction; they are updated by reflection on
    /// each check so the line can say what is wrong.
    /// </summary>
    public static class EngineerReportBalance
    {
        static readonly ILogger logger = ReduxLib.ReduxLib.GetLogger("FIDO.VabBalance");
        const BindingFlags Priv = BindingFlags.Instance | BindingFlags.NonPublic;

        static readonly FieldInfo ReportField = typeof(OABSessionInformation).GetField("engineerReport", Priv);
        static readonly FieldInfo ChecklistField = typeof(ObjectAssemblyEngineerReport).GetField("checklist", Priv);
        static readonly FieldInfo TitleField = typeof(EngineeringReportFlawItem).GetField("_flawTitleProperty", Priv);
        static readonly FieldInfo SeverityField = typeof(EngineeringReportFlawItem).GetField("_flawSeverity", Priv);
        static readonly FieldInfo MainAssemblyField = typeof(OABSessionInformation).GetField("mainAssembly", Priv);

        static object injected_into;
        static bool failed_logged;

        class Checker : EngineeringReportFlawListCheckerBase
        {
            public EngineeringReportFlawItem item;
            string last_summary;

            public override EngineeringReportFlawListCheckResult Check(OABSessionInformation sessionInfo)
            {
                try
                {
                    var assembly = MainAssemblyField?.GetValue(sessionInfo) as IObjectAssembly;
                    var r = BalanceCheck.ForAssembly(assembly);
                    string summary = r.Summary();
                    if (summary != last_summary)
                    {
                        last_summary = summary;
                        logger.LogInfo("[VAB] " + summary);
                    }
                    if (!r.Warn) return new EngineeringReportFlawListCheckResult(false, null);

                    Severity = r.Critical ? EngineerReportSeverity.Critical : EngineerReportSeverity.Minimal;
                    TitleLocalizationTerm = Term(r.Title());
                    SetProperty(TitleField, TitleLocalizationTerm);
                    SetProperty(SeverityField, Severity);
                    return new EngineeringReportFlawListCheckResult(true, r.Worst?.worstPart);
                }
                catch (Exception e)
                {
                    logger.LogWarning("[VAB] balance check failed: " + e.Message);
                    return new EngineeringReportFlawListCheckResult(false, null);
                }
            }

            void SetProperty(FieldInfo field, object value)
            {
                try
                {
                    var prop = field?.GetValue(item);
                    prop?.GetType().GetMethod("SetObject", new[] { typeof(object) })?.Invoke(prop, new[] { value });
                }
                catch (Exception) { }
            }
        }

        // The report row shows its title through I2 localisation: the title is a TERM, and an
        // unknown term draws as an empty line (30 Nov: the check ran and was active, but nothing
        // showed). So each title text is registered as a term whose translation, in every
        // language, is the text itself.
        static string Term(string text)
        {
            string key = "FIDO/EngineerReport/" + text;
            try
            {
                if (I2.Loc.LocalizationManager.GetTermData(key) != null) return key;
                var sources = I2.Loc.LocalizationManager.Sources;
                if (sources == null || sources.Count == 0) return text;
                var src = sources[0];
                var td = src.AddTerm(key);
                int n = src.mLanguages?.Count ?? 0;
                for (int i = 0; i < n; i++) td.SetTranslation(i, text);
                src.UpdateDictionary(true);
                return key;
            }
            catch (Exception e)
            {
                logger.LogWarning("[VAB] could not register the report text: " + e.Message);
                return text;
            }
        }

        /// <summary>Called while in the VAB: appends the balance item once per Engineer's Report.</summary>
        public static void Update()
        {
            try
            {
                var stats = GameManager.Instance?.Game?.OAB?.Current?.Stats;
                if (stats == null) return;
                var report = ReportField?.GetValue(stats);
                if (report == null || ReferenceEquals(report, injected_into)) return;
                if (!(ChecklistField?.GetValue(report) is List<EngineeringReportFlawItem> list)) return;

                var checker = new Checker
                {
                    TitleLocalizationTerm = Term("Off balance: CoM off the thrust line"),
                    Severity = EngineerReportSeverity.Minimal,
                    FlawCategory = PartCategories.none,
                };
                var item = new EngineeringReportFlawItem(checker);
                checker.item = item;
                list.Add(item);
                injected_into = report;
                logger.LogInfo("[VAB] balance check added to the Engineer's Report");
            }
            catch (Exception e)
            {
                if (!failed_logged) logger.LogWarning("[VAB] could not add the balance check to the Engineer's Report: " + e.Message);
                failed_logged = true;
            }
        }
    }
}
