using Brutal.ImGuiApi;
using Brutal.Numerics;
using System.Collections.Generic;
using HarmonyLib;
using KSA;
using ModMenu;
using StarMap.API;
using Brutal.Enums;

namespace CustomFC;

[StarMapMod]
[HarmonyPatch]
public class CustomFC {
    private static bool _open = true;
    // private static readonly FlightMode Prograde = new("OVEL Prograde", FlightComputerAttitudeTrackTarget.Prograde);
    // private static readonly FlightMode Retrograde = new("OVEL Retrograde", FlightComputerAttitudeTrackTarget.Retrograde);

    private static bool _customAttitudeProfile = false;

    private static bool _customAttitudeOffset = false;

    private static float _customAttitudePitch = 0f;
    private static float _customAttitudeYaw = 0f;
    private static float _customAttitudeRoll = 0f;

    private static bool _showAzimuth = false;
    // Section toggles driven by the SET / NAV / PRE / FC button row at the top of the window.
    private static bool _showSettings = true;
    private static bool _showNav = false;
    private static bool _showPre = false;
    private static bool _showFc = false;
    private static bool _showDock = false;
    // Regions inside the FC section, toggled by the row of buttons under Standby.
    private static bool _fcShowDirection = true;
    private static bool _fcShowRoll = true;
    private static bool _fcShowOffset = true;
    private static bool _fcShowProfile = true;
    private static bool _azimuthByInclination = true;
    private static bool _inclinationEcliptic = false;
    private static float _inclinationDeg = 0f;
    private static float _directAzimuthDeg = 90f;

    // default is red
    internal static float4 _arrowLineColor = new float4(1f, 0f, 0f, 1f);
    // Direction the offset is added to, and the CustomTarget the offset last wrote (null when no offset is applied).
    private static double3? _offsetBase;
    private static double3? _offsetApplied;

    // a string list of FC attitude categories for the buttons
    List<string> FCAttCategories = new() {
        "STAR",
        "OVEL",
        "ORBIT",
        "SURF",
        "ATMO",
        "TGT"
    };

    private static string _selectedFCAttCategory = "STAR";

    // Custom FC Modes save/remove state.
    private static bool _savingMode;
    private static bool _removingMode;
    private static string? _pendingRemoveLabel;
    private static bool _storeWriteFailed;
    private static readonly ImInputString _saveName = new(64);

    [StarMapAllModsLoaded]
    public static void OnFullyLoaded() {
        new Harmony("nanonestor.customfc").PatchAll(typeof(CustomFC).Assembly);

        // Initialize or load saved flightcomputer mode profiles here if needed into a Dict.
        SavedProfilesReadWrite.LoadProfiles();
        CustomFCSettings.Load();
    }

    // Copies the saved window and button state into the statics.
    internal static void ApplySettings(CustomFCSettingsData data) {
        _open = data.WindowOpen;
        _selectedFCAttCategory = data.SelectedCategory is "STAR" or "OVEL" or "ORBIT" or "SURF" or "ATMO" or "TGT"
            ? data.SelectedCategory : "STAR";
        _customAttitudeProfile = data.CustomAttitudeProfile;
        _customAttitudeOffset = data.CustomAttitudeOffset;
        _showAzimuth = data.ShowAzimuth;
        _azimuthByInclination = data.AzimuthByInclination;
        _inclinationEcliptic = data.InclinationEcliptic;
        _inclinationDeg = data.InclinationDeg;
        _directAzimuthDeg = data.DirectAzimuthDeg;
        _arrowLineColor = CustomFCSettings.ToFloat4(data.ArrowLineColor);
        _showSettings = data.ShowSettings;
        _showNav = data.ShowNav && !data.ShowSettings;
        _showPre = data.ShowPre && !(data.ShowSettings || data.ShowNav);
        _showFc = data.ShowFc && !(data.ShowSettings || data.ShowNav || data.ShowPre);
        _showDock = data.ShowDock && !(data.ShowSettings || data.ShowNav || data.ShowPre || data.ShowFc);
        ModeController.MasterEnabled = data.MasterEnabled;
        NavBallControl.ManualOnly = data.NavballFree;
        Helpers.DotsBlink = data.ButtonsBlink;
        if(CustomFCSettings.ToFloat3(data.CrosshairColor) is float3 crosshair) CustomFCDockingCam.CrosshairColor = crosshair;
        if(CustomFCSettings.ToFloat3(data.TransverseArrowColor) is float3 transverse) CustomFCDockingCam.TransverseArrowColor = transverse;
        if(CustomFCSettings.ToFloat3(data.VelocityArrowColor) is float3 velocity) CustomFCDockingCam.VelocityArrowColor = velocity;
        if(CustomFCSettings.ToFloat3(data.ThrusterDotColor) is float3 dots) CustomFCDockingCam.ThrusterDotColor = dots;
        if(data.LineThickness is float thickness) CustomFCDockingCam.ThicknessPx = Math.Clamp(thickness, 0.1f, 4f);
        if(data.DockFovIndex is int fov) CustomFCDockingCam.ZoomIndex = Math.Clamp(fov, 0, CustomFCDockingCam.ZoomFovDegrees.Length - 1);
        if(data.DockSizeIndex is int size) CustomFCDockingCam.SizeIndex = Math.Clamp(size, 0, CustomFCDockingCam.SizeScales.Length - 1);
        if(data.DockUiScaleIndex is int uiScale) CustomFCDockingCam.UiScaleIndex = Math.Clamp(uiScale, 0, CustomFCDockingCam.UiScales.Length - 1);
        if(data.DockDotHoldSeconds is float hold) CustomFCDockingCam.DotHoldSeconds = Math.Clamp(hold, 0.05f, 0.7f);
        if(data.DockShowTransverseArrow is bool transverseOn) CustomFCDockingCam.ShowTransverseArrow = transverseOn;
        if(data.DockShowVelocityArrow is bool velocityOn) CustomFCDockingCam.ShowVelocityArrow = velocityOn;
        if(data.DockShowRotationBars is bool barsOn) CustomFCDockingCam.ShowRotationBars = barsOn;
        if(data.DockReverseThrusterDots is bool reverseOn) CustomFCDockingCam.ReverseThrusterDots = reverseOn;
        if(data.DockShowYShape is bool yShapeOn) CustomFCDockingCam.ShowYShape = yShapeOn;
        if(data.DockShowSettings is bool dockSettingsOn) CustomFCDockingCam.ShowDockSettings = dockSettingsOn;
        if(data.DockShowOffsetArrows is bool offsetOn) CustomFCDockingCam.ShowOffsetArrows = offsetOn;
    }

    private static CustomFCSettingsData CaptureSettings() => new(
        _open,
        _selectedFCAttCategory,
        _customAttitudeProfile,
        _customAttitudeOffset,
        _showAzimuth,
        _azimuthByInclination,
        _inclinationEcliptic,
        _inclinationDeg,
        _directAzimuthDeg,
        CustomFCSettings.ToArray(_arrowLineColor),
        _showSettings,
        _showNav,
        _showPre,
        _showFc,
        _showDock,
        ModeController.MasterEnabled,
        NavBallControl.ManualOnly,
        Helpers.DotsBlink,
        CustomFCSettings.ToArray(CustomFCDockingCam.CrosshairColor),
        CustomFCSettings.ToArray(CustomFCDockingCam.TransverseArrowColor),
        CustomFCSettings.ToArray(CustomFCDockingCam.VelocityArrowColor),
        CustomFCSettings.ToArray(CustomFCDockingCam.ThrusterDotColor),
        CustomFCDockingCam.ThicknessPx,
        CustomFCDockingCam.ZoomIndex,
        CustomFCDockingCam.SizeIndex,
        CustomFCDockingCam.UiScaleIndex,
        CustomFCDockingCam.DotHoldSeconds,
        CustomFCDockingCam.ShowTransverseArrow,
        CustomFCDockingCam.ShowVelocityArrow,
        CustomFCDockingCam.ShowRotationBars,
        CustomFCDockingCam.ReverseThrusterDots,
        CustomFCDockingCam.ShowYShape,
        CustomFCDockingCam.ShowDockSettings,
        CustomFCDockingCam.ShowOffsetArrows);

    // Turns the clicked section on, or off if it was already on, and turns every other section off.
    private static void SelectSection(ref bool section) {
        bool wasOn = section;
        _showSettings = false;
        _showNav = false;
        _showPre = false;
        _showFc = false;
        _showDock = false;
        section = !wasOn;
    }

    [HarmonyPatch(typeof(KSA.Program), nameof(KSA.Program.DrawProgramMenusHook))]
    [HarmonyPostfix]
    private static void DrawProgramMenu() {
        if(!AppDomain.CurrentDomain.GetAssemblies().Any(assembly => assembly.GetName().Name == "ModMenu")) {
            DrawMenu();
        }
    }

    [ModMenuEntry("Custom FC")]
    public static void DrawMenu() {
        if(ImGui.MenuItem("Custom FC")) {
            _open = !_open;
        }
    }

    [StarMapBeforeGui]
    public static void Draw(double dt) {
        CustomFCSettings.SaveIfChanged(CaptureSettings());
        // Runs even while the mod window is closed so the docking viewport stays up.
        CustomFCDockingCam.Update(KSA.Program.ControlledVehicle);
        CustomFCDockingCam.DrawViewportOverlay(KSA.Program.ControlledVehicle);
        AzimuthSolution? azimuthSolution = null;
        if(_showAzimuth && KSA.Program.ControlledVehicle is { } azimuthVehicle) {
            azimuthSolution = SolveAzimuth(azimuthVehicle);
            // SURF shows the rim arrow at the surface heading. In orbit-type frames the inclination
            // target is a plane, so the helper line is drawn instead.
            bool surfFrame = azimuthVehicle.NavBallData.Frame == VehicleReferenceFrame.EnuBody;
            if(_azimuthByInclination && !surfFrame) {
                if(AzimuthSolver.TrySolveInertialDirection(azimuthVehicle, _inclinationDeg, _inclinationEcliptic, out double3 planeDirection, out _))
                    CustomFCNavballDraw.DrawInclinationLine(azimuthVehicle, planeDirection);
            } else if(azimuthSolution is { } solved) {
                CustomFCNavballDraw.DrawAzimuthMarker(azimuthVehicle, solved.AzimuthDeg);
            }
        }

        if(!_open) return;
        ImGui.SetNextWindowSize(new float2(360f, 530f), ImGuiCond.FirstUseEver);
        bool expanded = ImGui.Begin("Custom FC", ref _open, ImGuiWindowFlags.None);
        if(expanded) {
            // Section buttons across the top. Only one section is on at a time; clicking the on section turns it off.
            if(Helpers.DrawSectionToggle("SET", _showSettings)) SelectSection(ref _showSettings);
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Settings");
            ImGui.SameLine();
            if(Helpers.DrawSectionToggle("NAV", _showNav)) SelectSection(ref _showNav);
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Navigation");
            ImGui.SameLine();
            if(Helpers.DrawSectionToggle("PRE", _showPre)) SelectSection(ref _showPre);
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Preset flightcomputer modes (saved).");
            ImGui.SameLine();
            if(Helpers.DrawSectionToggle("FC", _showFc)) SelectSection(ref _showFc);
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Custom flight computer controls.");
            ImGui.SameLine();
            if(Helpers.DrawSectionToggle("DOCK", _showDock)) SelectSection(ref _showDock);
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Docking camera: target port, field of view and arrows.");
            ConsoleWidgets.Rule();

            // Master switch: nothing in this mod takes over the stock flight computer until it is on.
            if(Helpers.DrawSectionToggle("MASTER", ModeController.MasterEnabled)) ModeController.MasterEnabled = !ModeController.MasterEnabled;
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Master switch for the mod flight computer.");
            ImGui.SameLine();
            Helpers.DrawStatusDot(ModeController.MasterEnabled, true);
            // this belongs under the master button
            // Active state of the controlled vehicle, or Off when no vehicle is selected or nothing has taken over.
            FlightMode? activeMode = null;
            bool activeStandby = false;
            if(KSA.Program.ControlledVehicle is { } activeVehicle) {
                var activeState = ModeController.For(activeVehicle.FlightComputer);
                activeMode = activeState.Active;
                activeStandby = activeState.Standby;
            }
            ConsoleWidgets.Readout("Active", ActiveReadout(activeMode) + (activeStandby ? " (standby on)" : ""));
            ConsoleWidgets.Rule();

            // SET group: global navball setting first, so it is available without a vehicle.
            if(_showSettings) {
                if(Helpers.DrawCustomButton("Navball Free", NavBallControl.ManualOnly)) {
                    NavBallControl.ManualOnly = !NavBallControl.ManualOnly;
                }
                if(ImGui.IsItemHovered()) ImGui.SetTooltip("Navball always stays in the mode selected.");
            }

            if(KSA.Program.ControlledVehicle is { } vehicle) {
                var state = ModeController.For(vehicle.FlightComputer);
                // SET group: vehicle settings, then vehicle front.
                if(_showSettings) {
                    if(Helpers.DrawCustomButton("RCS always available", state.CombinedControl)) {
                        state.CombinedControl = !state.CombinedControl;
                    }
                    if(ImGui.IsItemHovered()) ImGui.SetTooltip("RCS keepsalways available regardless of active engines, etc.");
                    if(Helpers.DrawCustomButton("Buttons Blink", Helpers.DotsBlink)) {
                        Helpers.DotsBlink = !Helpers.DotsBlink;
                    }
                    if(ImGui.IsItemHovered()) ImGui.SetTooltip("Blink the status dots. When off they stay solid.");

                    ImGui.NewLine();

                    ConsoleWidgets.RegionHeader("Vehicle front (click again for stock)");
                    foreach(var front in VehicleFront.Options) {
                        if(front != VehicleFront.Options[0]) ImGui.SameLine();
                        bool selected = state.Front == front;
                        if(Helpers.DrawCustomButton(front.Label, selected)) {
                            state.Front = selected ? null : front;
                        }
                    }

                    ImGui.NewLine();
                    ConsoleWidgets.Rule();
                }

            if(_showNav) {
            ConsoleWidgets.RegionHeader("Navball Azimuth Indicator");
            if(Helpers.DrawCustomButton("Show Azimuth", _showAzimuth)) {
                _showAzimuth = !_showAzimuth;
                if(_showAzimuth) {
                    // The azimuth is a surface heading, so the navball has to show the surface (ENU) frame.
                    vehicle.SetNavBallFrame(VehicleReferenceFrame.EnuBody);
                }
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Useful for getting a launch azimuth heading / heading to reach an inclination target.");
            ConsoleWidgets.Rule();

            // Picks the color of both the rim arrow and the inclination line. Always shown in the NAV section.
            ImGui.ColorEdit4("Color", ref _arrowLineColor, ImGuiColorEditFlags.NoInputs);

            if(_showAzimuth) {
                if(Helpers.DrawCustomButton("By inclination", _azimuthByInclination)) {
                    _azimuthByInclination = true;
                }
                ImGui.SameLine();
                if(Helpers.DrawCustomButton("By azimuth", !_azimuthByInclination)) {
                    _azimuthByInclination = false;
                }
                ConsoleWidgets.Rule();

                if(_azimuthByInclination) {
                    if(Helpers.DrawCustomButton("Equatorial", !_inclinationEcliptic)) {
                        _inclinationEcliptic = false;
                    }
                    ImGui.SameLine();
                    if(Helpers.DrawCustomButton("Ecliptic", _inclinationEcliptic)) {
                        _inclinationEcliptic = true;
                    }
                    ImGui.SliderFloat("Inclination", ref _inclinationDeg, -90f, 90f);
                } else {
                    ImGui.SliderFloat("Azimuth", ref _directAzimuthDeg, 0f, 360f);
                }

                if(azimuthSolution is { } solution) {
                    ConsoleWidgets.Readout("Surface azimuth", $"{solution.AzimuthDeg:F1} deg");
                    if(solution.Clamped) {
                        ConsoleWidgets.Readout("Warning", "Inclination below launch latitude; closest reachable heading");
                    }
                } else {
                    ConsoleWidgets.Readout("Surface azimuth", "No solution");
                }
            }
            ImGui.NewLine();
            ConsoleWidgets.Rule();
            }

                // New section 
                if(_showPre) {
                ConsoleWidgets.RegionHeader("Saved Preset FC Modes");

                // Makes a button to save the current mode, adding it to the list of custom FC modes saved in the json and then displayed as a button after the save button.
                // If the save button is pushed a text box comes up that asks to enter a name for the label or to cancel.
                // On the sameline as the save button is a 'Remove' button to delete a saved custom FC mode.  If the 'Remove' button is pushed, each of the saved modes has next to it on sameline a button with an X that can get clicked to flash a warning which if accepted removes the mode from the list and the json.
                if(Helpers.DrawCustomButton("Save Current", _savingMode)) {
                    _savingMode = !_savingMode;
                    _saveName.Clear();
                }
                ImGui.SameLine();
                if(Helpers.DrawCustomButton("Remove", _removingMode)) {
                    _removingMode = !_removingMode;
                    _pendingRemoveLabel = null;
                }
                ConsoleWidgets.Rule();
                if(_savingMode) DrawSaveName(state, vehicle.FlightComputer);
                DrawSavedModes(state);
                ImGui.NewLine();
                ConsoleWidgets.Rule();
                }

                if(_showDock) {
                    CustomFCDockingCam.DrawDockSection(vehicle);
                }

                // PushID for the AlaCarte section to avoid ID conflicts with other ImGui elements.
                if(_showFc) {
                ConsoleWidgets.RegionHeader("FlightComputer Options");
                ImGui.PushID("AlaCarte");
                DrawAlaCarte(state);
                ImGui.PopID();
                ImGui.NewLine();
                ConsoleWidgets.Rule();
                }
            } else {
                ConsoleWidgets.RegionHeader("Select a vehicle to use Custom FC.");
            }
        }
        ImGui.End();
    }

    // Direct mode uses the typed azimuth; inclination mode solves for the heading that reaches the target inclination.
    private static AzimuthSolution? SolveAzimuth(Vehicle vehicle) {
        if(!_azimuthByInclination)
            return new AzimuthSolution(AzimuthSolver.NormalizeDegrees(_directAzimuthDeg), false);

        if(AzimuthSolver.TrySolveInclination(vehicle, _inclinationDeg, _inclinationEcliptic, out AzimuthSolution solution))
            return solution;

        return null;
    }

    private static void DrawSaveName(ModeController state, FlightComputer computer) {
        ImGui.InputText("Name", _saveName);
        string name = _saveName.ToString().Trim();
        bool canSave = name.Length > 0;
        if(Helpers.DrawCustomButton("OK", false) && canSave) {
            _storeWriteFailed = !SavedProfilesReadWrite.Upsert(SavedProfilesReadWrite.Capture(name, computer, state.Front, state.Active?.Live));
            _savingMode = false;
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Cancel", false)) {
            _savingMode = false;
        }
    }

    private static void DrawSavedModes(ModeController state) {
        if(SavedProfilesReadWrite.LoadError != null) {
            ConsoleWidgets.Readout("Profiles", "Unreadable file, saving disabled");
        }
        if(_storeWriteFailed) {
            ConsoleWidgets.Readout("Profiles", "Could not write CustomFCProfiles.json");
        }

        var modes = SavedProfilesReadWrite.Modes;
        for(int i = 0; i < modes.Count; i++) {
            var mode = modes[i];
            ImGui.PushID(i);
            var flightMode = mode.ToFlightMode();
            if(!_removingMode) {
                if(Helpers.DrawCustomButton(mode.Label, state.Active == flightMode)) {
                    state.Front = mode.FindFront();
                    state.Toggle(flightMode);
                }
                Helpers.DrawSelectionDot(state.IsSelected(flightMode), ModeController.MasterEnabled);
            } else {
                if(Helpers.DrawCustomButton("X", false)) {
                    _pendingRemoveLabel = _pendingRemoveLabel == mode.Label ? null : mode.Label;
                }
                ImGui.SameLine();
                ImGui.Text(mode.Label);
                if(_pendingRemoveLabel == mode.Label) {
                    ImGui.SameLine();
                    ImGui.TextColored(new float4(1f, 0.3f, 0.3f, 1f), "Remove this mode?");
                    ImGui.SameLine();
                    if(Helpers.DrawCustomButton("Confirm", false)) {
                        _storeWriteFailed = !SavedProfilesReadWrite.Remove(mode.Label);
                        _pendingRemoveLabel = null;
                        ImGui.PopID();
                        break;
                    }
                    ImGui.SameLine();
                    if(Helpers.DrawCustomButton("Cancel", false)) {
                        _pendingRemoveLabel = null;
                    }
                }
            }
            ImGui.PopID();
        }
    }

    // The reference direction a button highlights against. While the offset is on, the offset is added to this base, so the highlight stays on the base instead of the offset result.
    private static double3? ReferenceTarget(FlightMode mode) => _customAttitudeOffset ? _offsetBase : mode.CustomTarget;

    // Reference direction of the mode Standby is holding, captured when Standby turns on.
    private static double3? _standbyRef;

    // True when the held mode matches. Null held (Standby off, or nothing applied) never matches.
    private static bool Held(AlaCarteMode? held, Func<AlaCarteMode, bool> match) => held != null && match(held);

    // One sub-option button under ALA CARTE / STAR. Selected says whether it is the picked mode, Match is what Standby halos compare against
    // (null for buttons without a halo), and Apply does what pressing the button does.
    private sealed record SubOption(string Key, string Label, Func<ModeController, AlaCarteMode, bool> Selected, Func<AlaCarteMode, bool>? Match, Action<ModeController, AlaCarteMode> Apply);

    private static SubOption LiveOption(LiveDirection direction, string label) {
        bool Match(AlaCarteMode m) => m.Live == direction;
        return new($"Live{direction}", label, (s, m) => Match(m) && !s.RateSelected && !s.HoldSelected && !s.FixSelected, Match,
            (s, m) => s.Configure(m with { Target = FlightComputerAttitudeTrackTarget.None, CustomTarget = null, Live = direction }));
    }

    private static SubOption AtmoOption(string label, FlightComputerAttitudeTrackTarget target) {
        bool Match(AlaCarteMode m) => m.Live == null && m.Target == target;
        return new($"Atmo{target}", label, (s, m) => Match(m) && !s.RateSelected && !s.HoldSelected && !s.FixSelected, Match, (s, m) => s.Configure(StockDirection(m, target)));
    }

    // Every sub-option button. Order is the priority used when more than one could read as selected.
    // RATE and HOLD are options like the others: picking one replaces whichever other option was picked.
    private static readonly SubOption[] SubOptions = {
        new("Hold", "HOLD", (s, _) => s.HoldSelected, null, (s, _) => s.SelectHold()),
        new("Fix", "FIX", (s, _) => s.FixSelected, null, (s, _) => s.SelectFix()),
        new("Rate", "RATE", (s, _) => s.RateSelected, null, (s, _) => s.SelectRate()),
        LiveOption(LiveDirection.Prograde, "PRO"),
        LiveOption(LiveDirection.Retrograde, "RET"),
        LiveOption(LiveDirection.Normal, "NML"),
        LiveOption(LiveDirection.AntiNormal, "ANML"),
        LiveOption(LiveDirection.Inward, "RI"),
        LiveOption(LiveDirection.Outward, "RO"),
        LiveOption(LiveDirection.Ahead, "AHEAD"),
        LiveOption(LiveDirection.Behind, "BEHIND"),
        LiveOption(LiveDirection.RadialIn, "RI"),
        LiveOption(LiveDirection.RadialOut, "RO"),
        LiveOption(LiveDirection.Forward, "FWD"),
        LiveOption(LiveDirection.Backward, "BACK"),
        LiveOption(LiveDirection.Up, "UP"),
        LiveOption(LiveDirection.Down, "DOWN"),
        LiveOption(LiveDirection.Toward, "TOWARD"),
        LiveOption(LiveDirection.Away, "AWAY"),
        LiveOption(LiveDirection.Align, "ALIGN"),
        LiveOption(LiveDirection.Antivel, "RETRO"),
        LiveOption(LiveDirection.Vel, "PRO"),
        AtmoOption("Atmo Prograde", FlightComputerAttitudeTrackTarget.Forward),
        AtmoOption("Atmo Retrograde", FlightComputerAttitudeTrackTarget.Backward),
    };

    // The button pressed this frame. Only the holder is written during the button code; ApplySubPick runs it afterwards.
    private static SubOption? _subPick;

    // Draws a sub-option button. Its highlight and Standby halo come from its table entry.
    private static void DrawSub(ModeController state, AlaCarteMode? held, string key) {
        var option = SubOptions.First(o => o.Key == key);
        if(Helpers.DrawCustomButton(option.Label, option.Selected(state, state.AlaCarte), option.Match is { } match && Held(held, match), option.Key)) {
            _subPick = option;
        }
    }

    // Runs the sub-option pressed this frame, once, after the buttons have been drawn.
    // Pressing the option that is already picked does nothing.
    // The category's navball frame is stored with the pick; the navball switches when the option becomes active (see ModeController).
    private static void ApplySubPick(ModeController state) {
        if(_subPick is not { } pick) return;
        _subPick = null;
        if(pick.Selected(state, state.AlaCarte)) return;
        pick.Apply(state, state.AlaCarte);
        state.NavballFrame = CategoryNavballFrame(_selectedFCAttCategory);
    }

    // Navball frame for each attitude category, matching the stock GetNavballReferenceFrame mapping. ATMO has none.
    private static VehicleReferenceFrame? CategoryNavballFrame(string category) => category switch {
        "STAR" => VehicleReferenceFrame.EclBody,
        "SURF" => VehicleReferenceFrame.EnuBody,
        "ORBIT" => VehicleReferenceFrame.Lvlh,
        "OVEL" => VehicleReferenceFrame.VlfBody,
        "TGT" => VehicleReferenceFrame.Dock,
        _ => null
    };

    // Stock flight-path targets (ATMO, TGT). They replace any custom offset or custom target, so none is left behind.
    private static AlaCarteMode StockDirection(AlaCarteMode mode, FlightComputerAttitudeTrackTarget target) {
        ClearOffset();
        return mode with { Target = target, CustomTarget = null, Live = null, LiveOffset = null };
    }

    // Turns the custom attitude offset off and forgets the value it last wrote.
    private static void ClearOffset() {
        _customAttitudeOffset = false;
        _offsetApplied = null;
    }

    private static void ToggleStandby(ModeController state) {
        if(state.Standby) {
            state.Standby = false;
            _standbyRef = null;
            return;
        }
        state.Standby = true;
        _standbyRef = state.Active is AlaCarteMode applied ? ReferenceTarget(applied) : null;
    }

    // Button text of the picked mode in the ALA CARTE / STAR group. Null when none is.
    private static string? SelectedSubLabel(ModeController state) => SubOptions.FirstOrDefault(o => o.Selected(state, state.AlaCarte))?.Label;

    // Category each sub-option button is drawn under, keyed by SubOption.Key.
    private static string? SubCategory(string key) => key switch {
        "Rate" or "Hold" or "Fix" => "STAR",
        "LivePrograde" or "LiveRetrograde" or "LiveNormal" or "LiveAntiNormal" or "LiveInward" or "LiveOutward" => "OVEL",
        "LiveAhead" or "LiveBehind" or "LiveRadialIn" or "LiveRadialOut" => "ORBIT",
        "LiveForward" or "LiveBackward" or "LiveUp" or "LiveDown" => "SURF",
        "AtmoForward" or "AtmoBackward" => "ATMO",
        "LiveToward" or "LiveAway" or "LiveAlign" or "LiveAntivel" or "LiveVel" => "TGT",
        _ => null
    };

    // Readout text for the applied mode: CATEGORY-OPTION for ALA CARTE options (e.g. STAR-HOLD), the saved label for presets, Off when none.
    private static string ActiveReadout(FlightMode? active) {
        if(active == null) return "Off";
        if(active is HoldMode hold) return $"STAR-{hold.Label.ToUpperInvariant()}";
        if(active is AlaCarteMode applied) {
            var option = SubOptions.FirstOrDefault(o => o.Match is { } match && match(applied));
            if(option != null && SubCategory(option.Key) is { } category) return $"{category}-{option.Label}";
        }
        return active.Label;
    }

    private static void DrawAlaCarte(ModeController state) {
        var mode = state.AlaCarte;
        // The mode Standby is holding. Halos mark the selections that match it while the pending selection changes.
        var held = state.Standby ? state.Active as AlaCarteMode : null;
        // Enable for the ala carte selections below. Selecting options does nothing until this is on.
        if(Helpers.DrawCustomButton(mode.Label, state.AlaSelected)) {
                    state.ToggleAla();
        }
        // adds tooltip / hover text to the alacarte button
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Enable the Custom mode settings below. Pick options first; they apply when this is on (and MASTER is on).");
        }
        // Label of the sub-option picked under ALA CARTE, shown right after the button; the dot follows it.
        var subLabel = SelectedSubLabel(state);
        if(subLabel != null) {
            ImGui.SameLine();
            ImGui.Text(subLabel);
        }
        Helpers.DrawSelectionDot(state.AlaSelected, ModeController.MasterEnabled);
        
        
        if(Helpers.DrawCustomButton("Standby", state.Standby)) {
            ToggleStandby(state);
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Hold current FlightComputer mode regardless of buttons.  Buttons can be reassigned while current mode his held.  When standby disabled buttons apply.");
        }
        if(state.Standby) {
            ImGui.SameLine();
            Helpers.DrawStatusDot(true, true, 1f, new float4(1f, 0.85f, 0.1f, 1f));
        }
        ConsoleWidgets.RegionHeader("Categories");
        if(Helpers.DrawSectionToggle("DIRECTION", _fcShowDirection)) _fcShowDirection = !_fcShowDirection;
        ImGui.SameLine();
        if(Helpers.DrawSectionToggle("ROLL", _fcShowRoll)) _fcShowRoll = !_fcShowRoll;
        ImGui.SameLine();
        if(Helpers.DrawSectionToggle("OFFSET", _fcShowOffset)) _fcShowOffset = !_fcShowOffset;
        ImGui.SameLine();
        if(Helpers.DrawSectionToggle("PROFILE", _fcShowProfile)) _fcShowProfile = !_fcShowProfile;
        ConsoleWidgets.Rule();
        if(_fcShowDirection) {
        ConsoleWidgets.RegionHeader("Direction");


        // Makes a row of buttons to control which category of attitude targets to display as buttons to select - STAR / OVEL / ORBIT / SURF / ATMO / TGT:
        if(Helpers.DrawCustomButton("STAR", _selectedFCAttCategory == "STAR")) {
            _selectedFCAttCategory = "STAR";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Ecliptic relative");
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("OVEL", _selectedFCAttCategory == "OVEL")) {
            _selectedFCAttCategory = "OVEL";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Orbital velocity");
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("ORBIT", _selectedFCAttCategory == "ORBIT")) {
            _selectedFCAttCategory = "ORBIT";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Orbital position");
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("SURF", _selectedFCAttCategory == "SURF")) {
            _selectedFCAttCategory = "SURF";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Surface relative");
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("ATMO", _selectedFCAttCategory == "ATMO")) {
            _selectedFCAttCategory = "ATMO";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Atmospheric relative");
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("TGT", _selectedFCAttCategory == "TGT")) {
            _selectedFCAttCategory = "TGT";
        }
        if(ImGui.IsItemHovered()) {
            ImGui.SetTooltip("Target relative");
        }

        ConsoleWidgets.Rule();
        ImGui.NewLine();

        // Display the attitude targets based on the selected category.  STAR only has one mode for now which is RATE
        if(_selectedFCAttCategory == "STAR") {
            // RATE is a sub-option like the others. It is the selected mode, and it takes over only while ALA CARTE is on.
            DrawSub(state, held, "Rate");
            if(ImGui.IsItemHovered()) {
                ImGui.SetTooltip("Damp body rates but they're never perfectly cancelled - like standard RATE.");
            }
            ImGui.SameLine();
            DrawSub(state, held, "Hold");
            if(ImGui.IsItemHovered()) {
                ImGui.SetTooltip("Hold full attitude relative to ECL by damping body rates until settled and zeroing.");
            }
            ImGui.SameLine();
            DrawSub(state, held, "Fix");
            if(ImGui.IsItemHovered()) {
                ImGui.SetTooltip("Fix the attitude at the point the body rates settle, then keep that target.");
            }
        }


        if(_selectedFCAttCategory == "OVEL") {
            DrawSub(state, held, "LivePrograde");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Prograde");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveRetrograde");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Retrograde");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveNormal");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Normal");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveAntiNormal");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Anti-Normal");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveInward");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Radial In");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveOutward");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Radial Out");}
        }

        if(_selectedFCAttCategory == "ORBIT") {
            DrawSub(state, held, "LiveAhead");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Ahead");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveBehind");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Behind");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveRadialIn");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Radial In");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveRadialOut");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Radial Out");}
        }

        if(_selectedFCAttCategory == "SURF") {
            DrawSub(state, held, "LiveForward");
            ImGui.SameLine();
            DrawSub(state, held, "LiveBackward");
            ImGui.SameLine();
            DrawSub(state, held, "LiveUp");
            ImGui.SameLine();
            DrawSub(state, held, "LiveDown");
        }

        // .Ahead and .Behind are for the local vertical frame of the vehicle.

        // KSA's flight path targets subtract the atmosphere's co-rotation from inertial velocity.
        // .Forward and .Backward are for the atmosphere-relative frame.

        if(_selectedFCAttCategory == "ATMO") {
            DrawSub(state, held, "AtmoForward");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Atmosphere velocity-relative forward"); }
            ImGui.SameLine();
            DrawSub(state, held, "AtmoBackward");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Atmosphere velocity-relative backward");}
        }

        if(_selectedFCAttCategory == "TGT") {
            DrawSub(state, held, "LiveToward");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Directly toward the target");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveAway");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Directly away from the target");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveVel");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Relative velocity prograde");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveAntivel");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Relative velocity retrograde");}
            ImGui.SameLine();
            DrawSub(state, held, "LiveAlign");
            if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Orient the vehicle with the target's same orientation");}
        }
        ApplySubPick(state);
        }

        ImGui.NewLine();

        if(_fcShowRoll) {
        ConsoleWidgets.RegionHeader("Roll");

        if(Helpers.DrawCustomButton("Free", mode.Roll == null, Held(held, h => h.Roll == null))) {
            state.UpdatePending(mode with { Roll = null });
        }
        if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Free roll around the forward axis");}
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Damp", mode.Roll == FlightComputerRollMode.Decoupled, Held(held, h => h.Roll == FlightComputerRollMode.Decoupled))) {
            state.UpdatePending(mode with { Roll = FlightComputerRollMode.Decoupled });
        }
        if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Roll around the forward axis is damped to zero");}
        ImGui.SameLine();
        // Up is with respect to the local vertical direction of the parent body
        if(Helpers.DrawCustomButton("Up", mode.Roll == FlightComputerRollMode.Up, Held(held, h => h.Roll == FlightComputerRollMode.Up))) {
            state.UpdatePending(mode with { Roll = FlightComputerRollMode.Up });
        }
        if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Roll aligned vertical up");}
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Down", mode.Roll == FlightComputerRollMode.Down, Held(held, h => h.Roll == FlightComputerRollMode.Down))) {
            state.UpdatePending(mode with { Roll = FlightComputerRollMode.Down });
        }
        if(ImGui.IsItemHovered()) {ImGui.SetTooltip("Roll aligned vertical down");}


        ImGui.NewLine();

        }

        if(_fcShowOffset) {
        ConsoleWidgets.RegionHeader("Offset");

        // in the button draws "None" when custom offset is not active, otherwise shows "Custom Offset'
        if(Helpers.DrawCustomButton(_customAttitudeOffset ? "Custom Offset" : "None", _customAttitudeOffset)) {
            _customAttitudeOffset = !_customAttitudeOffset;
            // Start from the current direction so the highlight is right on the frame the offset turns on.
            if(_customAttitudeOffset) _offsetBase = state.AlaCarte.CustomTarget;
            if(!_customAttitudeOffset && _offsetApplied != null) {
                // Turning the offset off returns the direction to the one it was added to.
                var current = state.AlaCarte;
                if(current.Live != null) {
                    state.UpdatePending(current with { LiveOffset = null });
                } else if(current.CustomTarget == _offsetApplied) {
                    state.UpdatePending(current with {
                        Target = _offsetBase == null ? FlightComputerAttitudeTrackTarget.None : FlightComputerAttitudeTrackTarget.Custom,
                        CustomTarget = _offsetBase
                    });
                }
                _offsetApplied = null;
            }
        }
        ImGui.NewLine();

        if(_customAttitudeOffset) {
            // A direction picked since the last frame becomes the new base, and the sliders start again from zero.
            var current = state.AlaCarte;
            // A live direction is the base the offset is rotated from, so its base is zero. A stock direction's base is its custom target.
            bool live = current.Live != null;
            double3? applied = live ? current.LiveOffset : current.CustomTarget;
            if(_offsetApplied == null || applied != _offsetApplied) {
                _offsetBase = live ? null : current.CustomTarget;
                _customAttitudePitch = _customAttitudeYaw = _customAttitudeRoll = 0f;
            }

            // Draws 3 sliders each with a reset button to the right to set to zero.  the range of each slider is -90 to 90 degrees.
            // Applies the custom attitude offset values to the mode.CustomTarget


            if(ImGui.SliderFloat("Pitch", ref _customAttitudePitch, -90f, 90f)) {
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Reset##Pitch", false)) {
                _customAttitudePitch = 0f;
            }

            if(ImGui.SliderFloat("Yaw", ref _customAttitudeYaw, -90f, 90f)) {
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Reset##Yaw", false)) {
                _customAttitudeYaw = 0f;
            }

            // Roll only has a reference direction in Up or Down mode, so the roll offset is ignored otherwise.
            bool rollAvailable = current.Roll is FlightComputerRollMode.Up or FlightComputerRollMode.Down;
            if(rollAvailable) {
                if(ImGui.SliderFloat("Roll", ref _customAttitudeRoll, -90f, 90f)) {
                }
                ImGui.SameLine();
                if(Helpers.DrawCustomButton("Reset##Roll", false)) {
                    _customAttitudeRoll = 0f;
                }
            } else {
                ImGui.Text("< Roll unavailable unless in Up or Down mode >");
                ImGui.NewLine();
            }

            // Euler order is roll (X), pitch (Y), yaw (Z), matching the XZY conversion in VehicleReferenceFrameEx. The offset is added to the base direction.
            float rollDeg = rollAvailable ? _customAttitudeRoll : 0f;
            var offset = new double3(MathF.PI / 180f * rollDeg, MathF.PI / 180f * _customAttitudePitch, MathF.PI / 180f * _customAttitudeYaw);
            var target = (_offsetBase ?? new double3(0, 0, 0)) + offset;
            _offsetApplied = target;
            if(live) {
                // ModeController rotates the solved live direction by this offset each tick.
                if(current.LiveOffset != target) state.UpdatePending(current with { LiveOffset = target });
            } else if(current.CustomTarget != target) {
                state.UpdatePending(current with { Target = FlightComputerAttitudeTrackTarget.Custom, CustomTarget = target });
            }

        }










        }

        if(_fcShowProfile) {
        ConsoleWidgets.RegionHeader("Attitude profile");

        // First makes a button that toggles between the predefined attitude profiles and custom settings, determining which row of further buttons get displayed and used.
        // button shows "Custom" when custom settings are active, otherwise "Preset Modes"
        if(Helpers.DrawCustomButton(_customAttitudeProfile ? "Custom" : "Preset Modes", false)) {
            _customAttitudeProfile = !_customAttitudeProfile;
        }

        ImGui.NewLine();

        if(!_customAttitudeProfile) {
            if(Helpers.DrawCustomButton("Strict", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Strict, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Strict))) {
                state.UpdatePending(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Strict } });
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Balanced", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Balanced, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Balanced))) {
                state.UpdatePending(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Balanced } });
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Relaxed", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Relaxed, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Relaxed))) {
                state.UpdatePending(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Relaxed } });
            }
        } // End of !_customAttitudeProfile check

        if(_customAttitudeProfile) {
            // Sliders always show. Unset values display the default, and the mode only changes when a slider moves.
            var overrides = mode.Overrides ?? new FlightComputerOverrides();
            var angleDeadband = overrides.AngleDeadband ?? 0.0035f;
            var rateLimit = overrides.RateLimit ?? 0.0873f;
            bool angleChanged = ImGui.SliderFloat("Angle Deadband", ref angleDeadband, 0.001f, 0.1f);
            ImGui.SameLine(); ImGui.Text("deg");
            
            bool rateChanged = ImGui.SliderFloat("Rate Limit", ref rateLimit, 0.01f, 1f);
            if(angleChanged || rateChanged) {
                state.UpdatePending(mode with { Overrides = overrides with { AngleDeadband = angleDeadband, RateLimit = rateLimit } });
            }

            if(Helpers.DrawCustomButton("Reset", false)) {
                state.UpdatePending(mode with { Overrides = overrides with { AngleDeadband = null, RateLimit = null } });
            }
        } // End of _customAttitudeProfile check
        }




    }
}
