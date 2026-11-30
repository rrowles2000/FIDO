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
        static EngineeringReportFlawItem our_item;
        static string current_title = "";
        static float next_row_fix;
        static bool row_logged;
        static int rows_seen_logged;
        static readonly FieldInfo RowPartField = typeof(ObjectAssemblyUIEngineeringReportFlawItem).GetField("_flawedPart", Priv);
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
                    current_title = r.Title();
                    TitleLocalizationTerm = Term(current_title);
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

        // 30 Nov: even with the term registered, the row kept the text of the row it was recycled
        // from ("TWR less than 1"). So the row's title text is also written directly: every 0.5 s,
        // find the report rows bound to our item and set their text if it differs. The first time,
        // log what the row holds (components and texts) in case this needs more work.
        static void FixRows()
        {
            if (our_item == null || UnityEngine.Time.unscaledTime < next_row_fix) return;
            next_row_fix = UnityEngine.Time.unscaledTime + 0.5f;
            try
            {
                var rows = UnityEngine.Object.FindObjectsOfType<ObjectAssemblyUIEngineeringReportFlawItem>();
                // first few passes with rows on screen: log every row, matched or not
                if (rows.Length > 0 && rows_seen_logged < 3)
                {
                    rows_seen_logged++;
                    var all = new List<string>();
                    foreach (var r0 in rows)
                    {
                        if (r0 == null) continue;
                        var t0 = new List<string>();
                        foreach (var t in r0.GetComponentsInChildren<TMPro.TMP_Text>(true)) t0.Add($"'{t.text}'");
                        bool ctx = r0.ContextBindRoot != null && ReferenceEquals(r0.ContextBindRoot.Context, our_item.DataContext);
                        var part = RowPartField?.GetValue(r0);
                        all.Add($"[{(r0.isActiveAndEnabled ? "on" : "off")}, ctx {(ctx ? "ours" : "other")}, part {(part == null ? "none" : ReferenceEquals(part, our_item.FlawedPart) ? "ours" : "other")}: {string.Join(" ", t0)}]");
                    }
                    logger.LogInfo($"[VAB] report rows ({rows.Length}), our item active {our_item.FlawedPart != null}: {string.Join(" ", all)}");
                }
                foreach (var row in rows)
                {
                    if (row == null || !row.isActiveAndEnabled || row.ContextBindRoot == null) continue;
                    // ours: bound to our item's context, or (the binding may wrap the context) showing our flawed part
                    bool mine = ReferenceEquals(row.ContextBindRoot.Context, our_item.DataContext) ||
                                (our_item.FlawedPart != null && ReferenceEquals(RowPartField?.GetValue(row), our_item.FlawedPart));
                    if (!mine) continue;
                    var texts = row.GetComponentsInChildren<TMPro.TMP_Text>(true);
                    if (!row_logged)
                    {
                        row_logged = true;
                        var comps = new List<string>();
                        foreach (var c in row.GetComponentsInChildren<UnityEngine.Component>(true))
                            if (c != null) comps.Add(c.GetType().Name);
                        var tx = new List<string>();
                        foreach (var t in texts) tx.Add($"'{t.text}'");
                        string tr = "?";
                        try { tr = I2.Loc.LocalizationManager.GetTranslation(our_item.TitleLocalizationTerm) ?? "null"; } catch (Exception e) { tr = "error " + e.Message; }
                        logger.LogInfo($"[VAB] report row: texts {string.Join(", ", tx)} | translation of our term: '{tr}' | components: {string.Join(", ", comps)}");
                    }
                    if (string.IsNullOrEmpty(current_title)) continue;
                    // the title is the text box the height handler sizes; else the first text
                    TMPro.TMP_Text title = row.TitleTextHeightHandler != null ? row.TitleTextHeightHandler.GetComponentInChildren<TMPro.TMP_Text>(true) : null;
                    if (title == null && texts.Length > 0) title = texts[0];
                    if (title == null || title.text == current_title) continue;
                    // stop I2 putting the old text back
                    foreach (var loc in title.GetComponents<I2.Loc.Localize>()) loc.enabled = false;
                    title.text = current_title;
                    try { row.TitleTextHeightHandler?.AlignTextBoxHeight(); } catch (Exception) { }
                }
            }
            catch (Exception e)
            {
                if (!row_logged) logger.LogWarning("[VAB] report row fix failed: " + e.Message);
                row_logged = true;
            }
        }

        /// <summary>Called while in the VAB: appends the balance item once per Engineer's Report.</summary>
        public static void Update()
        {
            FixRows();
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
                    FlawCategory = PartCategories.Engine, // the row icon keeps the old sprite for "none"
                };
                var item = new EngineeringReportFlawItem(checker);
                checker.item = item;
                our_item = item;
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
