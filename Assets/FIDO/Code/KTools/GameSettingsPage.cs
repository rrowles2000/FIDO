using System;
using System.Collections.Generic;
using KSP.Api.CoreTypes;
using KSP.Game;
using Redux.UI.Settings;
using UnityEngine;
using UnityEngine.UIElements;

namespace KTools
{
    /// <summary>
    /// A page in the game's own settings menu (Mods section, main menu and pause menu) bound to FIDO Setting&lt;T&gt;s
    /// (fido_settings.json) - 2026-12-01, after Kaizen's page. Used by FIDO, INCO and MER (they reference Fido.dll).
    ///   new GameSettingsPage("FIDO").Section("Training").Toggle("...", "...", () => some_setting).Register();
    /// The getters are read when the page opens (OnShow), so a setting created later is still found; a change on the
    /// page sets Setting.V, which saves the file and fires the setting's listeners (FIDO's own tabs follow).
    /// Register() queues the page; FidoPlugin.Update calls Tick() until the game's settings menu exists.
    /// </summary>
    public class GameSettingsPage : UitkSettingsSubMenu
    {
        static readonly List<GameSettingsPage> pending = new();

        readonly string title;
        readonly List<Action<SettingsSubMenuBuilder>> items = new();
        readonly List<Action> loads = new();
        readonly List<Action> resets = new();
        readonly List<(Label label, Func<string> text)> notes = new();
        bool loading;

        public GameSettingsPage(string title) { this.title = title; }

        public override string TitleLocalizationKey => title;
        public override string ResetKey => "Reset " + title;

        // ---------------------------------------------------------------- building

        public GameSettingsPage Section(string name) { items.Add(b => b.StartSection(name)); return this; }
        public GameSettingsPage SubSection(string name) { items.Add(b => b.StartSubSection(name)); return this; }

        public GameSettingsPage Toggle(string label, string description, Func<Setting<bool>> setting)
        {
            resets.Add(() => setting()?.Reset());
            items.Add(b =>
            {
                var p = new Property<bool>(false);
                loads.Add(() => { var s = setting(); if (s != null) p.SetValue(s.V); });
                p.OnChangedValue += v => { if (loading) return; var s = setting(); if (s != null) s.V = v; };
                b.AddToggle(label, description, p);
            });
            return this;
        }

        public GameSettingsPage Slider(string label, string description, Func<Setting<int>> setting, int low, int high)
        {
            resets.Add(() => setting()?.Reset());
            items.Add(b =>
            {
                var p = new Property<float>(low);
                loads.Add(() => { var s = setting(); if (s != null) p.SetValue(Mathf.Clamp(s.V, low, high)); });
                p.OnChangedValue += v => { if (loading) return; var s = setting(); if (s != null) s.V = Mathf.RoundToInt(v); };
                b.AddNumericSlider(label, description, p, (float)low, (float)high, Math.Max(1, high - low), "{0:0}");
            });
            return this;
        }

        /// <summary>A read-only line, refreshed each time the page opens.</summary>
        public GameSettingsPage Note(Func<string> text)
        {
            items.Add(b =>
            {
                var l = new Label { style = { color = new Color(0.86f, 0.88f, 0.9f), whiteSpace = WhiteSpace.Normal, marginLeft = 12, marginTop = 4, marginBottom = 8, fontSize = 16 } };
                notes.Add((l, text));
                b.AddElement(l);
            });
            return this;
        }

        // ---------------------------------------------------------------- the game's calls

        public override void BuildForView(SettingsLocations location, SettingsSubMenuBuilder builder)
        {
            foreach (var item in items)
            {
                try { item(builder); }
                catch (Exception e) { Debug.LogWarning($"[{title}] settings page item failed: {e.Message}"); }
            }
            Refresh();
        }

        public override void OnShow(SettingsLocations location)
        {
            base.OnShow(location);
            Refresh();
        }

        public override void RevertChanges()
        {
            foreach (var r in resets) { try { r(); } catch (Exception) { } }
            Refresh();
        }

        void Refresh()
        {
            loading = true;
            try { foreach (var l in loads) l(); }
            catch (Exception e) { Debug.LogWarning($"[{title}] settings page: {e.Message}"); }
            finally { loading = false; }
            foreach (var (label, text) in notes)
            {
                try { label.text = text(); } catch (Exception e) { label.text = e.Message; }
            }
        }

        // ---------------------------------------------------------------- registration

        public void Register() => pending.Add(this);

        /// <summary>FidoPlugin.Update: hands queued pages to the game's settings menu once it exists.</summary>
        public static void Tick()
        {
            if (pending.Count == 0) return;
            var mgr = GameManager.Instance?.Game?.SettingsMenuManager;
            if (mgr == null) return;
            foreach (var page in pending)
            {
                try { mgr.RegisterMenu(page); Debug.Log($"[{page.title}] settings page registered"); }
                catch (Exception e) { Debug.LogWarning($"[{page.title}] settings page failed: {e.Message}"); }
            }
            pending.Clear();
        }
    }
}
