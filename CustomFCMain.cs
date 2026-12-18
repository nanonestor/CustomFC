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
    private static bool _azimuthByInclination = true;
    private static bool _inclinationEcliptic = false;
    private static float _inclinationDeg = 90f;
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
        CustomFCSettings.ToArray(_arrowLineColor));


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
            if(Helpers.DrawCustomButton("Navball FC Independent", NavBallControl.ManualOnly)) {
                NavBallControl.ManualOnly = !NavBallControl.ManualOnly;
            }
            ConsoleWidgets.Rule();
            if(KSA.Program.ControlledVehicle is { } vehicle) {
                var state = ModeController.For(vehicle.FlightComputer);
                if(Helpers.DrawCustomButton("Always RCS available", state.CombinedControl)) {
                    state.CombinedControl = !state.CombinedControl;
                }

            ConsoleWidgets.RegionHeader("Navball Azimuth Indicator");
            if(Helpers.DrawCustomButton("Show Azimuth", _showAzimuth)) {
                _showAzimuth = !_showAzimuth;
                if(_showAzimuth) {
                    // The azimuth is a surface heading, so the navball has to show the surface (ENU) frame.
                    vehicle.SetNavBallFrame(VehicleReferenceFrame.EnuBody);
                }
            }

            if(_showAzimuth) {
                ImGui.SameLine();
                // Picks the color of both the rim arrow and the inclination line.


                ImGui.ColorEdit4("Color", ref _arrowLineColor, ImGuiColorEditFlags.NoInputs);

                if(Helpers.DrawCustomButton("By inclination", _azimuthByInclination)) {
                    _azimuthByInclination = true;
                }
                ImGui.SameLine();
                if(Helpers.DrawCustomButton("By azimuth", !_azimuthByInclination)) {
                    _azimuthByInclination = false;
                }

                if(_azimuthByInclination) {
                    if(Helpers.DrawCustomButton("Equatorial", !_inclinationEcliptic)) {
                        _inclinationEcliptic = false;
                    }
                    ImGui.SameLine();
                    if(Helpers.DrawCustomButton("Ecliptic", _inclinationEcliptic)) {
                        _inclinationEcliptic = true;
                    }
                    ImGui.SliderFloat("Inclination", ref _inclinationDeg, 0f, 180f);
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















                ConsoleWidgets.RegionHeader("Vehicle front (click again for stock)");
                foreach(var front in VehicleFront.Options) {
                    if(front != VehicleFront.Options[0]) ImGui.SameLine();
                    bool selected = state.Front == front;
                    if(Helpers.DrawCustomButton(front.Label, selected)) {
                        state.Front = selected ? null : front;
                    }
                }
                ConsoleWidgets.Rule();
                ConsoleWidgets.Readout("Active", state.Active?.Label ?? "Off");

                ImGui.NewLine();


                // ConsoleWidgets.RegionHeader("Free roll");


                // // Custom OVEL Retrograde with Roll free
                // if(Helpers.DrawCustomButton(CustomFCModes.OvelRetrogradeRoll.Label, state.Active == CustomFCModes.OvelRetrogradeRoll)) {
                //     state.Toggle(CustomFCModes.OvelRetrogradeRoll);
                // }

                // // Same as above, with its own AngleDeadband and RateLimit
                // if(Helpers.DrawCustomButton(CustomFCModes.OvelRetrogradeRollWithDeadbands.Label, state.Active == CustomFCModes.OvelRetrogradeRollWithDeadbands)) {
                //     state.Toggle(CustomFCModes.OvelRetrogradeRollWithDeadbands);
                // }

                // // Custom OVEL Retrograde Pitch Up (30 degrees)
                // if(Helpers.DrawCustomButton(CustomFCModes.OvelRetrogradePitchUp.Label, state.Active == CustomFCModes.OvelRetrogradePitchUp)) {
                //     state.Toggle(CustomFCModes.OvelRetrogradePitchUp);
                // }
                
                // // Custom OVEL Prograde Pitch Up (30 degrees)
                // if(Helpers.DrawCustomButton(CustomFCModes.OvelProgradePitchUp.Label, state.Active == CustomFCModes.OvelProgradePitchUp)) {
                //     state.Toggle(CustomFCModes.OvelProgradePitchUp);
                // }

                // // Custom SURF Forward Roll (30 degrees pitch up)
                // if(Helpers.DrawCustomButton(CustomFCModes.SurfForwardRoll.Label, state.Active == CustomFCModes.SurfForwardRoll)) {
                //     state.Toggle(CustomFCModes.SurfForwardRoll);
                // }

                // New section 
                ConsoleWidgets.RegionHeader("Custom FC Modes");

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
                if(_savingMode) DrawSaveName(state, vehicle.FlightComputer);
                DrawSavedModes(state);










                ImGui.NewLine();

                // PushID for the AlaCarte section to avoid ID conflicts with other ImGui elements.
                ImGui.PushID("AlaCarte");
                DrawAlaCarte(state);
                ImGui.PopID();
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

    // Live direction button. Highlights when the mode holds this direction, and halos when Standby holds it.
    private static void DrawLiveButton(ModeController state, AlaCarteMode mode, AlaCarteMode? held, string label, LiveDirection direction) {
        if(Helpers.DrawCustomButton(label, mode.Live == direction, Held(held, h => h.Live == direction))) {
            state.Configure(mode with { Target = FlightComputerAttitudeTrackTarget.None, CustomTarget = null, Live = direction });
        }
    }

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

    private static void DrawAlaCarte(ModeController state) {
        var mode = state.AlaCarte;
        // The mode Standby is holding. Halos mark the selections that match it while the pending selection changes.
        var held = state.Standby ? state.Active as AlaCarteMode : null;
        if(Helpers.DrawCustomButton(mode.Label, state.Active is AlaCarteMode)) {
            state.Toggle(mode);
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Standby", state.Standby)) {
            ToggleStandby(state);
        }
        ConsoleWidgets.RegionHeader("Direction");



        // Makes a row of buttons to control which category of attitude targets to display as buttons to select - STAR / OVEL / ORBIT / SURF / ATMO / TGT:
        if(Helpers.DrawCustomButton("STAR", _selectedFCAttCategory == "STAR")) {
            _selectedFCAttCategory = "STAR";
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("OVEL", _selectedFCAttCategory == "OVEL")) {
            _selectedFCAttCategory = "OVEL";
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("ORBIT", _selectedFCAttCategory == "ORBIT")) {
            _selectedFCAttCategory = "ORBIT";
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("SURF", _selectedFCAttCategory == "SURF")) {
            _selectedFCAttCategory = "SURF";
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("ATMO", _selectedFCAttCategory == "ATMO")) {
            _selectedFCAttCategory = "ATMO";
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("TGT", _selectedFCAttCategory == "TGT")) {
            _selectedFCAttCategory = "TGT";
        }

        ImGui.NewLine();

        // Display the attitude targets based on the selected category.  STAR only has one mode for now which is RATE
        if(_selectedFCAttCategory == "STAR") {
            if(Helpers.DrawCustomButton("RATE", mode.Target == FlightComputerAttitudeTrackTarget.None && mode.Live == null && ReferenceTarget(mode) == null,
                   Held(held, h => h.Target == FlightComputerAttitudeTrackTarget.None && h.Live == null && _standbyRef == null))) {
                // Rate mode: no track target and no live direction.
                state.Configure(mode with { Target = FlightComputerAttitudeTrackTarget.None, CustomTarget = null, Live = null });
            }
        }


        if(_selectedFCAttCategory == "OVEL") {



            DrawLiveButton(state, mode, held, "PRO", LiveDirection.Prograde);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RET", LiveDirection.Retrograde);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "NML", LiveDirection.Normal);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "ANML", LiveDirection.AntiNormal);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RI", LiveDirection.Inward);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RO", LiveDirection.Outward);
        }



        if(_selectedFCAttCategory == "ORBIT") {
            DrawLiveButton(state, mode, held, "AHEAD", LiveDirection.Ahead);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "BEHIND", LiveDirection.Behind);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RI", LiveDirection.RadialIn);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RO", LiveDirection.RadialOut);
        }



        if(_selectedFCAttCategory == "SURF") {
            DrawLiveButton(state, mode, held, "FWD", LiveDirection.Forward);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "BACK", LiveDirection.Backward);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "UP", LiveDirection.Up);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "DOWN", LiveDirection.Down);
        }

        // .Ahead and .Behind are for the local vertical frame of the vehicle.

        // KSA's flight path targets subtract the atmosphere's co-rotation from inertial velocity.
        // .Forward and .Backward are for the atmosphere-relative frame.

        if(_selectedFCAttCategory == "ATMO") {
            if(Helpers.DrawCustomButton("Atmo Prograde", mode.Live == null && mode.Target == FlightComputerAttitudeTrackTarget.Forward, Held(held, h => h.Live == null && h.Target == FlightComputerAttitudeTrackTarget.Forward))) {
                state.Configure(StockDirection(mode, FlightComputerAttitudeTrackTarget.Forward));
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Atmo Retrograde", mode.Live == null && mode.Target == FlightComputerAttitudeTrackTarget.Backward, Held(held, h => h.Live == null && h.Target == FlightComputerAttitudeTrackTarget.Backward))) {
                state.Configure(StockDirection(mode, FlightComputerAttitudeTrackTarget.Backward));
            }
        }

        if(_selectedFCAttCategory == "TGT") {
            DrawLiveButton(state, mode, held, "TOWARD", LiveDirection.Toward);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "AWAY", LiveDirection.Away);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "ALIGN", LiveDirection.Align);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "RETRO", LiveDirection.Antivel);
            ImGui.SameLine();
            DrawLiveButton(state, mode, held, "PRO", LiveDirection.Vel);
        }

        ImGui.NewLine();

        ConsoleWidgets.RegionHeader("Roll");









        if(Helpers.DrawCustomButton("Free", mode.Roll == null, Held(held, h => h.Roll == null))) {
            state.Configure(mode with { Roll = null });
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Damp", mode.Roll == FlightComputerRollMode.Decoupled, Held(held, h => h.Roll == FlightComputerRollMode.Decoupled))) {
            state.Configure(mode with { Roll = FlightComputerRollMode.Decoupled });
        }
        ImGui.SameLine();
        // Up is with respect to the local vertical direction of the parent body
        if(Helpers.DrawCustomButton("Up", mode.Roll == FlightComputerRollMode.Up, Held(held, h => h.Roll == FlightComputerRollMode.Up))) {
            state.Configure(mode with { Roll = FlightComputerRollMode.Up });
        }
        ImGui.SameLine();
        if(Helpers.DrawCustomButton("Down", mode.Roll == FlightComputerRollMode.Down, Held(held, h => h.Roll == FlightComputerRollMode.Down))) {
            state.Configure(mode with { Roll = FlightComputerRollMode.Down });
        }


        ImGui.NewLine();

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
                    state.Configure(current with { LiveOffset = null });
                } else if(current.CustomTarget == _offsetApplied) {
                    state.Configure(current with {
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
            }

            // Euler order is roll (X), pitch (Y), yaw (Z), matching the XZY conversion in VehicleReferenceFrameEx. The offset is added to the base direction.
            float rollDeg = rollAvailable ? _customAttitudeRoll : 0f;
            var offset = new double3(MathF.PI / 180f * rollDeg, MathF.PI / 180f * _customAttitudePitch, MathF.PI / 180f * _customAttitudeYaw);
            var target = (_offsetBase ?? new double3(0, 0, 0)) + offset;
            _offsetApplied = target;
            if(live) {
                // ModeController rotates the solved live direction by this offset each tick.
                if(current.LiveOffset != target) state.Configure(current with { LiveOffset = target });
            } else if(current.CustomTarget != target) {
                state.Configure(current with { Target = FlightComputerAttitudeTrackTarget.Custom, CustomTarget = target });
            }

        }










        ConsoleWidgets.RegionHeader("Attitude profile");

        // First makes a button that toggles between the predefined attitude profiles and custom settings, determining which row of further buttons get displayed and used.
        // button shows "Custom" when custom settings are active, otherwise "Preset Modes"
        if(Helpers.DrawCustomButton(_customAttitudeProfile ? "Custom" : "Preset Modes", false)) {
            _customAttitudeProfile = !_customAttitudeProfile;
        }

        ImGui.NewLine();

        if(!_customAttitudeProfile) {
            if(Helpers.DrawCustomButton("Strict", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Strict, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Strict))) {
                state.Configure(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Strict } });
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Balanced", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Balanced, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Balanced))) {
                state.Configure(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Balanced } });
            }
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Relaxed", mode.Overrides?.Profile == FlightComputerAttitudeProfile.Relaxed, Held(held, h => h.Overrides?.Profile == FlightComputerAttitudeProfile.Relaxed))) {
                state.Configure(mode with { Overrides = (mode.Overrides ?? new()) with { Profile = FlightComputerAttitudeProfile.Relaxed } });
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
                state.Configure(mode with { Overrides = overrides with { AngleDeadband = angleDeadband, RateLimit = rateLimit } });
            }

            if(Helpers.DrawCustomButton("Reset", false)) {
                state.Configure(mode with { Overrides = overrides with { AngleDeadband = null, RateLimit = null } });
            }
        } // End of _customAttitudeProfile check




    }
}
