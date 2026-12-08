using System.Collections.Generic;
using Fido.Controller;
using K2UI;
using K2UI.Tabs;
using KSP.UI.Binding;
using UitkForKsp2.API;
using UnityEngine;
using UnityEngine.UIElements;

namespace Fido.UI
{
    /// <summary>
    /// Controller for the FidoWindow UI.
    /// </summary>
    public class FidoWindow : MonoBehaviour
    {
        // The PanelRenderer component of the window game object. UitkForKsp2.API.Window.Create(...)
        // in FidoPlugin.cs returns a PanelRenderer (UIDocument's successor under Redux), which
        // doesn't expose .rootVisualElement directly - the root VisualElement is obtained via
        // RegisterUIReloadCallback instead, which fires once immediately (the UI is already loaded
        // synchronously by the time Create returns) and again on any later live UI reload. Same
        // pattern KerbalAutopilot's MainAppWindow.cs uses for this Redux API.
        // Redux stable 0.2.8.5: Window.Create returns a UIDocument (PanelRenderer is a 0.2.9 / Unity 6000.5+ type).
        private UIDocument _panel;

        // The elements of the window that we need to access
        private VisualElement _rootElement;

        // Guards the one-time wiring in OnUiReload against running twice if the callback fires again later
        // (e.g. a live UI reload during development) - re-binding would stack duplicate event handlers.
        private bool _bound;

        // Kept so Update() can call its watchdog Tick() every frame - see ResizeManipulator.cs and
        // the comment where this is created below for why that's necessary.
        private ResizeManipulator _resizeManipulator;

        // The backing field for the IsWindowOpen property
        private bool _isWindowOpen;

        /// <summary>
        /// The state of the window. Setting this value will open or close the window.
        /// </summary>
        public bool IsWindowOpen
        {
            get => _isWindowOpen;
            set
            {
                _isWindowOpen = value;

                // Set the display style of the root element to show or hide the window. Null-conditional
                // because this can in principle be set before OnUiReload has run (it shouldn't happen in
                // practice - see OnEnable - but failing silently beats an NRE if it ever does).
                _rootElement?.Show(value);
                // Alternatively, you can deactivate the window game object to close the window and stop it from updating,
                // which is useful if you perform expensive operations in the window update loop. However, this will also
                // mean you will have to re-register any event handlers on the window elements when re-enabled in OnEnable.
                // gameObject.SetActive(value);

                // Update the Flight AppBar button state
                GameObject.Find(FidoPlugin.ToolbarFlightButtonID)
                    ?.GetComponent<UIValue_WriteBool_Toggle>()
                    ?.SetValue(value);

                // Update the OAB AppBar button state
                // GameObject.Find(FidoPlugin.ToolbarOabButtonID)
                //     ?.GetComponent<UIValue_WriteBool_Toggle>()
                //     ?.SetValue(value);
            }
        }

        TabbedPage tab_page;

        public static FidoWindow Instance { get; private set; }

        /// <summary>Opens a tab by code (the Mission tab's "Manual control").</summary>
        public void SelectTab(string code) => tab_page?.Select(code);

        List<K2Page> all_panels = new();

        // Which tab the info button should return to when clicked again from About - see the
        // info_button click handler in OnUiReload below.
        string _lastTabBeforeAbout = "node";

        /// <summary>
        /// Runs when the window is first created, and every time the window is re-enabled. Gets the
        /// PanelRenderer and registers for its UI-ready callback - see the _panel field's comment.
        ///
        /// Unity swallows exceptions thrown inside MonoBehaviour lifecycle methods like OnEnable (it
        /// logs them but doesn't propagate them or stop the caller), so a failed Q&lt;T&gt;() lookup
        /// inside OnUiReload below (e.g. a UXML element name mismatch) would otherwise fail silently
        /// with no obvious error. The logging below exists to surface exactly which lookup failed.
        /// </summary>
        private void OnEnable()
        {
            L.Log("FidoWindow.OnEnable running");
            Instance = this;

            _panel = GetComponent<UIDocument>();
            if (_panel == null)
            {
                L.Log("FidoWindow.OnEnable: GetComponent<UIDocument>() returned null - the window's " +
                      "GameObject doesn't have a UIDocument component. This should not happen given how " +
                      "Window.Create() is used in FidoPlugin.cs - if you see this, something upstream " +
                      "changed how the window GameObject is constructed.");
                return;
            }

            // No UI-reload callback on stable; Window.Create has already built the tree.
            if (_panel.rootVisualElement != null && _panel.rootVisualElement.childCount > 0)
                OnUiReload(_panel, _panel.rootVisualElement);

            // RegisterUIReloadCallback should invoke OnUiReload synchronously here; log explicitly
            // if it didn't, rather than leaving it to be inferred from nothing happening.
            if (_rootElement == null)
            {
                L.Log("FidoWindow.OnEnable: RegisterUIReloadCallback did not invoke OnUiReload immediately " +
                      "(_rootElement is still null right after registering). Waiting for a later UI reload " +
                      "to fire it instead.");
            }
        }

        /// <summary>
        /// Fires once immediately when OnEnable registers it (the UI is already loaded synchronously by
        /// then) and again on any later live UI reload. All the wiring that needs the real root
        /// VisualElement lives here instead of OnEnable for that reason.
        /// </summary>
        /// <summary>
        /// FIDO identity on the prebuilt bundle's window (its UXML still says "K2-D2" with the K2 icon):
        /// title, the Tile icon in the header, and the avatar state overlay on that icon.
        /// </summary>
        void Brand()
        {
            if (_rootElement is UitkForKsp2.Controls.AppShell shell)
            {
                shell.Title = "FIDO";
                var tex = FidoIcons.Icon;
                if (tex != null) shell.IconTexture = tex;
            }
            var info = _rootElement.Q<Button>("info-toggle");
            if (info != null) info.tooltip = "About FIDO";

            var header_icon = _rootElement.Q("header-icon") ?? _rootElement.Q(className: "header-icon");
            if (header_icon == null)
            {
                L.Log("FidoWindow.Brand: no header-icon element - avatar not shown");
                return;
            }
            FidoAvatar.Attach(header_icon, AvatarReading).hidden = () => !IsWindowOpen && !test_every_frame;
        }

        /// <summary>The avatar's state: worst status line showing in the open tab, and whether any pilot runs.</summary>
        FidoAvatar.Reading AvatarReading()
        {
            var r = new FidoAvatar.Reading { state = FidoAvatar.State.Idle, tooltip = "FIDO: standing by" };
            bool running = FidoPlugin.Instance?.pilots_manager.AnyRunning() ?? false;
            StatusLine worst = null;
            var page = tab_page == null ? null : tab_page.Q<TabPage>(tab_page.CurrentTabCode);
            page?.Query<StatusLine>().ForEach(s =>
            {
                if (s.resolvedStyle.display == DisplayStyle.None || string.IsNullOrEmpty(s.text)) return;
                if (worst == null || s.level > worst.level) worst = s;
            });
            if (worst != null)
            {
                r.message = worst.text;
                r.tooltip = "FIDO: " + worst.text;
            }
            else if (running) r.tooltip = "FIDO: flying";
            if (worst != null && worst.level == StatusLine.Level.Error) r.state = FidoAvatar.State.Error;
            else if (worst != null && worst.level == StatusLine.Level.Warning) r.state = FidoAvatar.State.Warning;
            else if (running) r.state = FidoAvatar.State.Running;
            return r;
        }

        private void OnUiReload(UIDocument panel, VisualElement root)
        {
            L.Log("FidoWindow.OnUiReload running");

            // Since we're cloning the UXML tree from a VisualTreeAsset, the actual root element is a TemplateContainer,
            // so we need to get the first child of the TemplateContainer to get our actual root VisualElement.
            _rootElement = root[0];

            IsWindowOpen = false;

            // Only wire up click handlers/callbacks once - this can fire again on a later live UI reload,
            // and re-running the binding below every time would stack duplicate event subscriptions on top
            // of whatever's still attached from the previous load.
            if (_bound) return;
            _bound = true;

            // From here down: every Q<T>() lookup is explicitly null-checked and logged by name before
            // use, rather than trusting it and letting a bad lookup throw an NRE that Unity would
            // otherwise swallow silently (see the OnEnable doc comment above). If the window fails to
            // wire up, whichever element name gets logged here as missing is the one to check against
            // K2D2_Window.uxml.

            // Get the close button from the window
            var closeButton = _rootElement.Q<Button>("close-button");
            if (closeButton == null)
            {
                L.Log("FidoWindow.OnUiReload: Q<Button>(\"close-button\") returned null - stopping here, " +
                      "the rest of the window's controls will not be wired up.");
                return;
            }
            // Add a click event handler to the close button
            closeButton.clicked += () => IsWindowOpen = false;

            Brand();

            // list all pilot panel
            all_panels.Clear();
            foreach(var pilot in FidoPlugin.Instance.pilots_manager.pilots)
            {
                var panel_ = pilot.page;
                if (panel_ != null)
                    all_panels.Add(panel_);
            }

            all_panels.Add(new AboutUI());

            tab_page = _rootElement.Q<TabbedPage>();
            if (tab_page == null)
            {
                L.Log("FidoWindow.OnUiReload: Q<TabbedPage>() returned null - the custom <k2-ui-tabs--tabbed-page> " +
                      "(or however it's tagged in K2D2_Window.uxml) element wasn't found or didn't instantiate " +
                      "as a TabbedPage. Stopping here, the rest of the window's controls will not be wired up.");
                return;
            }
            // The Sats tab has no UXML in the bundle - add its page before About so the tab bar
            // builds a button for it like the others.
            if (tab_page.Q<TabPage>(Fido.Constellation.ConstellationUI.Code) == null)
            {
                var content = tab_page.contentContainer;
                var about = content.Q<VisualElement>("about");
                int index = about != null ? content.IndexOf(about) : content.childCount;
                var sats = Fido.Constellation.ConstellationUI.CreateTabPage();
                sats.style.display = DisplayStyle.None;
                content.Insert(index < 0 ? content.childCount : index, sats);
                // the Mission tab (also code-built) goes first
                var mission = Fido.Mission.MissionUI.CreateTabPage();
                mission.style.display = DisplayStyle.None;
                content.Insert(0, mission);
                // the Training tab (code-built) goes just before About
                var training = Fido.Training.TrainingUI.CreateTabPage();
                training.style.display = DisplayStyle.None;
                int about_index = about != null ? content.IndexOf(about) : -1;
                content.Insert(about_index < 0 ? content.childCount : about_index, training);

                // The UXML-built pages carry their own stylesheets (K2Toggle, K2Slider,
                // ToggleButton...) on their TemplateContainers; give the code-built page the same set.
                foreach (var page in content.Query<TabPage>().ToList())
                {
                    for (var el = page as VisualElement; el != null && el != content; el = el.parent)
                        for (int i = 0; i < el.styleSheets.count; i++)
                        {
                            var sheet = el.styleSheets[i];
                            if (!sats.styleSheets.Contains(sheet))
                                sats.styleSheets.Add(sheet);
                            if (!mission.styleSheets.Contains(sheet))
                                mission.styleSheets.Add(sheet);
                            if (!training.styleSheets.Contains(sheet))
                                training.styleSheets.Add(sheet);
                        }
                }
            }
            tab_page.Init(all_panels);
            // save the current_tab to settings
            tab_page.Bind("main_page", Fido.Mission.MissionUI.Code);

            // yellow hint / result text becomes hover badges (K2UI.HoverTip)
            K2UI.HoverTip.StartSweeping(_rootElement);

            // the K2 mascot avatar next to each status line is dropped
            _rootElement.Query<K2Avatar>().ForEach(a => a.style.display = DisplayStyle.None);
            PinStatusGroups();

            // Renamed from "title-bar" when the window chrome switched from a hand-built header to
            // UitkForKsp2.Controls.AppShell (which owns its own header - icon/title/close - and has no
            // slot for extra buttons). The settings and staging toggles moved into this new row instead.
            var title_bar = _rootElement.Q("toolbar");
            if (title_bar == null)
            {
                L.Log("FidoWindow.OnUiReload: Q(\"toolbar\") returned null - stopping here, the settings/" +
                      "staging toggle buttons will not be wired up.");
                return;
            }

            // The settings gear/page is gone - this is now a plain "i" button that jumps straight to
            // the About tab via TabbedPage.Select(), instead of toggling the old shared
            // GlobalSetting.settings_visible flag. That flag itself is left in place (see
            // GlobalSettings.cs/K2Page.cs) since every tab's generic onSettingsChanged handler is
            // harmless as long as nothing ever sets it back to true again - not worth the extra risk
            // of ripping out for something that wasn't actually part of this ask.
            var info_button = title_bar.Q<Button>("info-toggle");
            var staging_toggle = title_bar.Q<ToggleButton>("staging-toggle");
            if (info_button == null)
            {
                L.Log("FidoWindow.OnUiReload: title_bar.Q<Button>(\"info-toggle\") returned null.");
            }
            if (staging_toggle == null)
            {
                L.Log("FidoWindow.OnUiReload: title_bar.Q<ToggleButton>(\"staging-toggle\") returned null.");
            }

            // Toggle, not one-way: clicking it while already on About goes back to whichever tab
            // was open before, instead of leaving the only way out being to click another tab
            // button by hand. "node" as the fallback matches tab_page.Bind's own default below.
            info_button?.RegisterCallback<ClickEvent>(evt =>
            {
                if (tab_page.CurrentTabCode == "about")
                {
                    tab_page.Select(_lastTabBeforeAbout);
                }
                else
                {
                    _lastTabBeforeAbout = tab_page.CurrentTabCode;
                    tab_page.Select("about");
                }
            });
            // This used to write to StagingPilot.Instance.Enabled, which only gates BaseController.isActive
            // (tab visibility/availability) - nothing in StagingPilot.Update()/CheckStaging() ever reads it,
            // so toggling it had no effect on whether auto-staging actually ran. The setting that
            // CheckStaging() actually checks is StagingSettings.auto_staging, which had no UI control at
            // all - binding this already-existing title-bar toggle to it directly is both the fix and the
            // toggle's original apparent intent.
            staging_toggle?.Bind(StagingSettings.auto_staging);

            _rootElement.Query<IntegerField>().ForEach(field => field.DisableGameInputOnFocus());
            _rootElement.Query<FloatField>().ForEach(field => field.DisableGameInputOnFocus());
            _rootElement.Query<RepeatButton>().ForEach(field => field.DisableGameInputOnFocus());

            _rootElement.AddManipulator(new DragManipulator(false, "main_window_pos"));

            // Drag-to-resize via the handle added to K2D2_Window.uxml's AppShell (bottom-right
            // corner, stock resize-handle.png). ResizeManipulator resizes _rootElement itself
            // (the AppShell) by attaching its pointer callbacks to the small handle element
            // instead of the whole window - see ResizeManipulator.cs.
            var resize_handle = _rootElement.Q<VisualElement>("resize-handle");
            if (resize_handle == null)
            {
                L.Log("FidoWindow.OnUiReload: Q<VisualElement>(\"resize-handle\") returned null - " +
                      "the window will still open and drag normally, it just won't be resizable.");
            }
            else
            {
                _resizeManipulator = new ResizeManipulator(_rootElement, "main_window_size");
                resize_handle.AddManipulator(_resizeManipulator);
            }

            L.Log("FidoWindow.OnUiReload finished wiring successfully");
        }

        // Each tab's status block (status line, console, progress bar) is moved out of the scroll
        // view into a host pinned above it, so it stays in sight wherever the tab is scrolled to.
        // Only the open tab's block is shown. FullStatus keeps its element references, so the
        // pages keep driving their status as before.
        readonly Dictionary<string, VisualElement> pinned_status = new();
        string pinned_tab;

        void PinStatusGroups()
        {
            var scroll = _rootElement.Q<ScrollView>("tab-scroll-view");
            if (scroll?.parent == null)
            {
                L.Log("FidoWindow.PinStatusGroups: no tab-scroll-view - status stays inside the tabs");
                return;
            }
            var host = new VisualElement { name = "pinned-status" };
            host.style.flexShrink = 0;
            host.style.maxHeight = Length.Percent(40);
            host.style.overflow = Overflow.Hidden;
            host.style.paddingLeft = 6;
            host.style.paddingRight = 6;
            host.style.borderBottomWidth = 1;
            host.style.borderBottomColor = new Color(1, 1, 1, 0.15f);
            scroll.parent.Insert(scroll.parent.IndexOf(scroll), host);

            foreach (var page in all_panels)
            {
                var tab = page.panel;
                var line = tab?.Q<StatusLine>("status_pilot");
                if (line == null) continue;
                var group = tab.Q("status_progress_group") ?? line.parent;
                // the group's USS lives on the page's TemplateContainer - carry it over
                for (var el = group.parent; el != null && el != _rootElement; el = el.parent)
                    for (int i = 0; i < el.styleSheets.count; i++)
                        if (!host.styleSheets.Contains(el.styleSheets[i]))
                            host.styleSheets.Add(el.styleSheets[i]);
                group.style.marginTop = 4;
                group.style.marginBottom = 4;
                var holder = new VisualElement();
                holder.style.display = DisplayStyle.None;
                holder.Add(group);
                host.Add(holder);
                pinned_status[page.code] = holder;
            }
        }

        void SyncPinnedStatus()
        {
            if (tab_page == null || tab_page.CurrentTabCode == pinned_tab) return;
            pinned_tab = tab_page.CurrentTabCode;
            foreach (var kv in pinned_status)
                kv.Value.style.display = kv.Key == pinned_tab ? DisplayStyle.Flex : DisplayStyle.None;
        }

        public static bool test_every_frame, test_open;     // kztest: the page every frame, as before 8 Dec; the window open
        float next_page; bool page_open; string page_tab;

        // The open tab is redrawn 10 times a second, once a second while the window is closed (some pages also keep their pilot's settings in step).
        // Docking every frame: its page places the markers in the scene.
        bool PageDue()
        {
            string tab = tab_page.CurrentTabCode;
            float now = Time.unscaledTime;
            bool all = test_every_frame || IsWindowOpen != page_open || tab != page_tab || (FidoPlugin.Instance?.pilots_manager.AnyRunning() ?? false) && IsDocking(tab);
            if (!all && now < next_page) return false;
            page_open = IsWindowOpen; page_tab = tab; next_page = now + (IsWindowOpen ? 0.1f : 1f);
            return true;
        }

        bool IsDocking(string tab)
        {
            foreach (var p in all_panels) if (p.code == tab) return p is Fido.Controller.Docks.DockingUI;
            return false;
        }

        void Update()
        {
            // tab_page isn't wired up until OnUiReload has run - guard rather than NRE on an early frame.
            if (test_open && !IsWindowOpen) IsWindowOpen = true;
            if (tab_page != null && PageDue()) tab_page.Update();
            SyncPinnedStatus();

            // PointerUpEvent/PointerCaptureOutEvent can fail to reach the resize handle in this
            // game's UI Toolkit embedding, which would leave ResizeManipulator with no event to end
            // the drag and treating every later mouse move as more resizing. Tick() sidesteps the
            // event pipeline: it reads the real OS mouse button state every frame and force-ends
            // the gesture the moment it's no longer held, regardless of what UI Toolkit delivers.
            _resizeManipulator?.Tick();
        }
    }
}
