using System.Runtime.CompilerServices;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace CustomFC;

internal sealed record VehicleFront(string Label, doubleQuat Helm2Body) {
    // Yaw keeps body Z fixed; pitch keeps body Y fixed for vertical noses.
    public static readonly VehicleFront[] Options = [
        new("+X", doubleQuat.Identity),
        new("-X", doubleQuat.CreateFromAxisAngle(double3.UnitZ, Math.PI)),
        new("+Y", doubleQuat.CreateFromAxisAngle(double3.UnitZ, Math.PI / 2)),
        new("-Y", doubleQuat.CreateFromAxisAngle(double3.UnitZ, -Math.PI / 2)),
        new("+Z", doubleQuat.CreateFromAxisAngle(double3.UnitY, -Math.PI / 2)),
        new("-Z", doubleQuat.CreateFromAxisAngle(double3.UnitY, Math.PI / 2))
    ];
}

// FlightComputer inputs a mode can override. Null leaves the game's value alone.
// Identity fields (AttitudeMode, AttitudeTrackTarget, AttitudeFrame, RollMode, CustomAttitudeTarget) are
// set by FlightMode's Target, Frame, Roll and CustomTarget, because Matches depends on them.
// Per-tick outputs (AttitudeTarget, ConservativeFlipTime, DetumbleRateLimit, torque, error and mass fields)
// are recomputed every update, so overriding them has no lasting effect and they are not listed here.
internal sealed record FlightComputerOverrides(
    FlightComputerBurnMode? BurnMode = null,
    FlightComputerManualThrustMode? ManualThrustMode = null,
    FlightComputerAttitudeProfile? Profile = null,
    float? AngleDeadband = null,
    float? RateLimit = null) {
    public bool Any => BurnMode != null || ManualThrustMode != null || Profile != null || AngleDeadband != null || RateLimit != null;

    // Writes the set values and returns the values they replaced. Applying the returned record restores them.
    public FlightComputerOverrides Apply(FlightComputer computer) {
        var replaced = new FlightComputerOverrides(
            BurnMode: BurnMode == null ? null : computer.BurnMode,
            ManualThrustMode: ManualThrustMode == null ? null : computer.ManualThrustMode,
            AngleDeadband: Profile != null || AngleDeadband != null ? computer.AngleDeadband : null,
            RateLimit: Profile != null || RateLimit != null ? computer.RateLimit : null);
        if(BurnMode is { } burnMode) computer.BurnMode = burnMode;
        if(ManualThrustMode is { } thrustMode) computer.ManualThrustMode = thrustMode;
        if(Profile is { } profile) computer.SetAttitudeProfile(profile);
        // Explicit deadband and rate limit win over the profile.
        if(AngleDeadband is { } angleDeadband) computer.AngleDeadband = angleDeadband;
        if(RateLimit is { } rateLimit) computer.RateLimit = rateLimit;
        return replaced;
    }
}

internal record FlightMode(string Label, FlightComputerAttitudeTrackTarget Target,
    FlightComputerRollMode? Roll = null, double3? CustomTarget = null, FlightComputerOverrides? Overrides = null,
    LiveDirection? Live = null, double3? LiveOffset = null) {
    public FlightComputerRollMode StockRoll => Roll ?? FlightComputerRollMode.Decoupled;
    public bool HasOverrides => Overrides?.Any == true;
    public VehicleReferenceFrame Frame => Live is { } direction ? direction.NavballFrame()
        : EffectiveTrackTarget.GetNavballReferenceFrame(VehicleReferenceFrame.VlfBody);
    // The game reads CustomTarget as an attitude only under the Custom track target; under None it is a body rate.
    // A None target with a CustomTarget (Ala carte PRO/RET) therefore runs as Custom.
    // A Live direction also runs as Custom; its doubleQuat is written by the UpdateAttitudeTarget postfix.
    public FlightComputerAttitudeTrackTarget EffectiveTrackTarget =>
        Live != null || (Target == FlightComputerAttitudeTrackTarget.None && CustomTarget != null)
            ? FlightComputerAttitudeTrackTarget.Custom : Target;

    public bool Matches(FlightComputer computer) =>
        computer.AttitudeMode == FlightComputerAttitudeMode.Auto &&
        computer.AttitudeTrackTarget == EffectiveTrackTarget &&
        computer.AttitudeFrame == Frame &&
        computer.RollMode == StockRoll;

    public void AdjustControl(FlightComputer computer) {
        // Stock decoupled roll still brakes spin. A null roll selection leaves X free.
        if(Roll == null && computer.ManualTargetRates.X == 0f) {
            computer.ActiveControlSystem.X = AttitudeControlSystem.None;
            computer.ErrorAngleIntegrals.X = 0;
        }
    }
}

internal sealed record AlaCarteMode() : FlightMode("Custom FC Mode ON",
    FlightComputerAttitudeTrackTarget.None, Overrides: new(Profile: FlightComputerAttitudeProfile.Balanced));

// Holds full attitude (coupled roll) against the inertial frame. The target is written by ModeController, not by the stock game.
// Custom track target keeps the stock RATE light off, since IsRateHolding needs None.
// Damp rebases every update, so the angle error is zero and the controller only damps body rate to zero (RATE).
// Damp (RATE and HOLD) rebases every update. Latch (FIX) rebases until the rates settle, then freezes the target.
// Stabilize (HOLD) also zeroes the body rates once each axis is close to zero, as Oh My Stars' stabilize does.
internal sealed record HoldMode(bool Damp = false, bool Latch = false, bool Stabilize = false) : FlightMode(Latch ? "Fix" : Stabilize ? "Hold" : "Rate", FlightComputerAttitudeTrackTarget.Custom,
    Roll: FlightComputerRollMode.Up, Overrides: new(Profile: FlightComputerAttitudeProfile.Balanced));

[HarmonyPatch]
internal sealed class ModeController {
    // CopyFrom shares this identity between the live computer and its solver copy.
    private static readonly ConditionalWeakTable<BurnPlan, ModeController> States = new();
    // The one selected mode: a saved preset, or the AlaCarteMode when ALA CARTE is selected. Null when none is.
    private FlightMode? _selected;
    // RATE, HOLD and FIX are options under ALA CARTE, exclusive with each other and with the other ALA CARTE options.
    // They only change what ALA CARTE applies, never which mode is selected.
    private bool _rate;
    private bool _hold;
    private bool _fix;
    private FlightComputerAttitudeMode _previousMode;
    private FlightComputerAttitudeTrackTarget _previousTarget;
    private VehicleReferenceFrame _previousFrame;
    private FlightComputerRollMode _previousRoll;
    private double3 _previousCustom;
    // Values replaced when the active mode's overrides were applied.
    private FlightComputerOverrides _stock = new();
    // HOLD target in the control-to-CCI frame, rebased while rates are high and frozen once they have settled.
    private doubleQuat _holdTarget = doubleQuat.Identity;
    private bool _holdLatched;
    private double _holdQuiet;

    public FlightMode? Active { get; private set; }
    // While true, the applied mode is held and requests are only stored until Standby is turned off.
    public bool Standby { get; set; }
    public volatile VehicleFront? Front;
    public bool CombinedControl { get; set; }
    private bool _combined;
    private PerAxisAttitudeControlSystem _rcsAxes;
    // Default pending ALA CARTE roll is DAMP. The stock ALA CARTE record has no roll, so it is set here.
    public AlaCarteMode AlaCarte { get; private set; } = new() { Roll = FlightComputerRollMode.Decoupled };

    // Default selection is STAR > RATE: ALA CARTE selected with RATE as its option.
    public ModeController() {
        _rate = true;
        _selected = AlaCarte;
    }
    // Navball frame of the last ALA CARTE sub-option picked. Null for ATMO, which leaves the navball alone.
    // It is applied when that sub-option becomes active, not when it is picked.
    public VehicleReferenceFrame? NavballFrame { get; set; }

    // Picks an ala carte option from a button click. It replaces RATE, HOLD and FIX, since only one option can be picked.
    public void Configure(AlaCarteMode mode) {
        ClearOptions();
        UpdatePending(mode);
    }

    private void ClearOptions() {
        _rate = false;
        _hold = false;
        _fix = false;
    }

    // Stores the ala carte option without changing the selection. Sliders call this every frame, so it must not clear RATE.
    public void UpdatePending(AlaCarteMode mode) {
        AlaCarte = mode;
        if(AlaSelected) _selected = mode;
    }

    // ALA CARTE is selected when its record is the selected mode. Its dot follows this.
    public bool AlaSelected => _selected is AlaCarteMode;

    public void ToggleAla() {
        _selected = AlaSelected ? null : AlaCarte;
    }

    // RATE damps spin with zero body rate command. It is applied only while ALA CARTE is selected.
    public bool RateSelected => _rate;

    // HOLD keeps the attitude it is at and zeroes settled body rates. It is applied only while ALA CARTE is selected.
    public bool HoldSelected => _hold;

    // FIX keeps the attitude it settles at and freezes it there. It is applied only while ALA CARTE is selected.
    public bool FixSelected => _fix;

    // Picking RATE, HOLD or FIX replaces the other ALA CARTE options. Picking the one already picked changes nothing.
    public void SelectRate() {
        ClearOptions();
        _rate = true;
    }

    public void SelectHold() {
        ClearOptions();
        _hold = true;
    }

    public void SelectFix() {
        ClearOptions();
        _fix = true;
    }

    private static readonly HoldMode RateMode = new(Damp: true);

    public static readonly HoldMode Fix = new(Latch: true);

    public static readonly HoldMode Hold = new(Damp: true, Stabilize: true);

    // Body rate (rad/s) under which FIX counts as settled, and how long it must stay under it before FIX latches.
    private const double HoldRateThreshold = 0.005;
    private const double HoldSettleTime = 0.5;

    // HOLD only corrects residual drift, mirroring Oh My Stars: a spin above StabilizeMaxRate is deliberate, and a rate still changing
    // faster than StabilizeSettleDelta per tick is player input or a manoeuvre.
    private const double StabilizeMaxRate = 0.01;      // rad/s
    private const double StabilizeSettleDelta = 1e-4;  // rad/s change per tick
    private double _lastStabilizeRate;

    private static readonly System.Reflection.MethodInfo BodyRatesSetter =
        typeof(Vehicle).GetProperty(nameof(Vehicle.BodyRates))!.GetSetMethod(true)!;

    public static ModeController For(FlightComputer computer) =>
        States.GetValue(computer.BurnPlan, static _ => new ModeController());

    // Master switch set from the window and saved in settings. While off, no mode takes over the stock flight computer.
    internal static bool MasterEnabled { get; set; }

    // The selected mode, shown with a status dot. Only one exists at a time.
    public bool IsSelected(FlightMode mode) => _selected == mode;

    // Picking a preset replaces ALA CARTE, since only one mode can be selected.
    public void Toggle(FlightMode mode) => _selected = _selected == mode ? null : mode;

    // The mode to apply while MASTER is on. HOLD or RATE stands in for ALA CARTE when one of them is picked.
    private FlightMode? Requested => _selected is AlaCarteMode ? (_fix ? Fix : _hold ? Hold : _rate ? RateMode : _selected) : _selected;

    [HarmonyPostfix]
    [HarmonyPatch(typeof(Vehicle), nameof(Vehicle.Helm2Body), MethodType.Getter)]
    private static void OverrideHelm(Vehicle __instance, ref doubleQuat __result) {
        if(__instance.FlightComputer?.BurnPlan is { } plan &&
           States.TryGetValue(plan, out var state) && state.Front is { } front) {
            __result = front.Helm2Body;
        }
    }

    [HarmonyPostfix]
    [HarmonyPatch(typeof(FlightComputer), "GetDesiredControlFrame")]
    private static void SelectControlFrame(FlightComputer __instance, ref ControlFrame __result) {
        // Preserve stock thrust alignment for planned burns and delta-v tracking.
        if((__instance.BurnMode == FlightComputerBurnMode.Auto && __instance.Burn != null) ||
           __instance.AttitudeTrackTarget is FlightComputerAttitudeTrackTarget.PositiveDv or FlightComputerAttitudeTrackTarget.NegativeDv) return;

        if(States.TryGetValue(__instance.BurnPlan, out var state) && state.Front != null) {
            __result = ControlFrame.Helm;
        }
    }

    [HarmonyPrefix]
    [HarmonyPatch(typeof(Vehicle), nameof(Vehicle.PrepareWorker))]
    private static void BeforePrepareWorker(Vehicle __instance) {
        var computer = __instance.FlightComputer;
        if(States.TryGetValue(computer.BurnPlan, out var state)) {
            // Only a sub-option turning active switches the navball, and NAVBALL FREE keeps it where the player set it.
            if(state.ApplyRequest(computer) is { } navball && !NavBallControl.ManualOnly) __instance.SetNavBallFrame(navball);
            if(state.Active is HoldMode { Stabilize: true }) state.StabilizeRotation(__instance);
        }
    }

    private void StabilizeRotation(Vehicle vehicle) {
        double rate = vehicle.BodyRates.Length();
        bool settled = Math.Abs(rate - _lastStabilizeRate) < StabilizeSettleDelta;
        _lastStabilizeRate = rate;
        if(settled && rate > 0 && rate <= StabilizeMaxRate) ZeroRotationRates(vehicle);
    }

    // Same write Oh My Stars uses: the physics state and the cached Vehicle.BodyRates must both be zeroed,
    // because the freefall step re-derives angular velocity from the cache.
    private static void ZeroRotationRates(Vehicle vehicle) {
        PhysicsStates states = vehicle.GetPhysicsStatesMutable();
        states.SetBodyRates(double3.Zero);
        BodyRatesSetter.Invoke(vehicle, new object[] { states.GetBodyRates() });
    }

    // Writes the live direction's doubleQuat and rates over the stock result, using the nav the game just built.
    [HarmonyPostfix]
    [HarmonyPatch(typeof(FlightComputer), "UpdateAttitudeTarget")]
    private static void OverrideAttitudeTarget(FlightComputer __instance, in FlightComputerNavigation nav) {
        if(!States.TryGetValue(__instance.BurnPlan, out var state)) return;
        if(state.Active is HoldMode hold && hold.Matches(__instance)) {
            // Same control-to-CCI frame the game uses for its error, so the target is the current attitude when rebased.
            state.HoldAttitude(hold, doubleQuat.Concatenate(__instance.Ctrl2Asmb, nav.Body2Cci), nav.BodyRates, __instance.SteeringInterval);
            __instance.AttitudeTarget.Target2Cci = state._holdTarget;
            __instance.AttitudeTarget.RatesCci = double3.Zero;
            return;
        }
        if(state.Active is { Live: { } direction } mode && mode.Matches(__instance) &&
           direction.Solve(in nav) is { } target) {
            // The offset is an euler rotation in the live frame, placed in front of the direction as the stock Custom target does.
            if(mode.LiveOffset is { } offset) {
                target.Target2Cci = doubleQuat.Concatenate(mode.Frame.EulerAnglesToQuaternion(offset), target.Target2Cci);
            }
            __instance.AttitudeTarget = target;
        }
    }

    // Rebases the target onto the current attitude, so the angle error is zero and only body rate is damped.
    // Tracks how long the body rate has stayed under the threshold. FIX latches the target once that has lasted long enough.
    private void HoldAttitude(HoldMode mode, doubleQuat ctrl2Cci, double3 bodyRates, double dt) {
        if(_holdLatched) return;
        _holdTarget = ctrl2Cci;
        bool settled = double3.Dot(bodyRates, bodyRates) <= HoldRateThreshold * HoldRateThreshold;
        _holdQuiet = settled ? Math.Min(_holdQuiet + dt, HoldSettleTime) : 0;
        if(mode.Latch && _holdQuiet >= HoldSettleTime) _holdLatched = true;
    }

    // Applies the requested mode. Returns the navball frame to switch to when an ALA CARTE sub-option has just become active; otherwise null.
    internal VehicleReferenceFrame? ApplyRequest(FlightComputer computer) {
        _combined = CombinedControl;
        // The master switch gates all takeover. The selection is kept, so turning it back on resumes it.
        var requested = MasterEnabled ? Requested : null;
        if(Active != null && !Active.Matches(computer)) {
            // A stock command or another mod took over. Never restore over its selection.
            if(computer.RollMode == Active.StockRoll) {
                computer.RollMode = _previousRoll;
            }
            if(Active.CustomTarget != null && computer.AttitudeTrackTarget != FlightComputerAttitudeTrackTarget.Custom) {
                computer.CustomAttitudeTarget = _previousCustom;
            }
            RestoreTuning(computer);
            // The selection follows what is applied, so it clears with the mode.
            Active = _selected = null;
            return null;
        }
        if(Active == requested || (Standby && MasterEnabled)) return null;

        // Put back the previous mode's overrides before applying anything new.
        if(Active?.HasOverrides == true) RestoreTuning(computer);
        if(requested == null) {
            computer.AttitudeMode = _previousMode;
            computer.AttitudeTrackTarget = _previousTarget;
            computer.AttitudeFrame = _previousFrame;
            computer.RollMode = _previousRoll;
            computer.CustomAttitudeTarget = _previousCustom;
        } else {
            if(requested is HoldMode && Active != requested) {
                // A fresh HOLD or RATE starts unlatched, rebases to the current attitude, and drops any windup the
                // stock controller built up while another mode was steering.
                _holdLatched = false;
                _holdQuiet = 0;
                computer.ErrorAngleIntegrals = double3.Zero;
            }
            if(Active == null) {
                _previousMode = computer.AttitudeMode;
                _previousTarget = computer.AttitudeTrackTarget;
                _previousFrame = computer.AttitudeFrame;
                _previousRoll = computer.RollMode;
                _previousCustom = computer.CustomAttitudeTarget;
            }
            if(requested.Overrides is { Any: true } overrides) {
                _stock = overrides.Apply(computer);
            }
            computer.TrackTarget(requested.EffectiveTrackTarget);
            // CustomAttitudeTarget doubles as the rate command when the track target is None. Rate mode (None with no custom target)
            // commands zero rate, as stock SetNullRot does, rather than reusing a stale attitude.
            computer.CustomAttitudeTarget = requested.CustomTarget ??
                (requested.EffectiveTrackTarget == FlightComputerAttitudeTrackTarget.None ? double3.Zero : _previousCustom);
            computer.AttitudeFrame = requested.Frame;
            computer.RollMode = requested.StockRoll;
        }

        Active = requested;
        return _selected is AlaCarteMode ? NavballFrame : null;
    }

    private void RestoreTuning(FlightComputer computer) {
        if(Active?.HasOverrides == true) {
            _stock.Apply(computer);
        }
    }

    [HarmonyPrefix]
    [HarmonyPatch(typeof(FlightComputer), "UpdateActiveControlSystems")]
    private static void SelectRcsAxes(FlightComputer __instance, out (float3 Authority, double3 Integrals) __state) {
        __state = (__instance.TvcTorqueAuthority, __instance.ErrorAngleIntegrals);
        if(States.TryGetValue(__instance.BurnPlan, out var state) && state._combined) {
            // Let stock select fueled RCS axes without comparing them to the gimbals.
            __instance.TvcTorqueAuthority = float3.Zero;
        }
    }

    [HarmonyPostfix]
    [HarmonyPatch(typeof(FlightComputer), "UpdateActiveControlSystems")]
    private static void AdjustAxes(FlightComputer __instance, (float3 Authority, double3 Integrals) __state) {
        if(!States.TryGetValue(__instance.BurnPlan, out var state)) return;
        if(state._combined) {
            __instance.TvcTorqueAuthority = __state.Authority;
            state._rcsAxes = __instance.ActiveControlSystem;
            ref var axes = ref __instance.ActiveControlSystem;
            ref var integrals = ref __instance.ErrorAngleIntegrals;
            if(__state.Authority.X > 0f) {
                axes.X = AttitudeControlSystem.Tvc;
                integrals.X = __state.Integrals.X;
            }
            if(__state.Authority.Y > 0f) {
                axes.Y = AttitudeControlSystem.Tvc;
                integrals.Y = __state.Integrals.Y;
            }
            if(__state.Authority.Z > 0f) {
                axes.Z = AttitudeControlSystem.Tvc;
                integrals.Z = __state.Integrals.Z;
            }
        }
        if(state.Active is { } mode && mode.Matches(__instance)) {
            mode.AdjustControl(__instance);
            if(__instance.ActiveControlSystem.X == AttitudeControlSystem.None) {
                state._rcsAxes.X = AttitudeControlSystem.None;
            }
        }
    }

    [HarmonyPrefix]
    [HarmonyPatch(typeof(FlightComputer), "ComputeRcsControl")]
    private static void BeginRcs(FlightComputer __instance, out (PerAxisAttitudeControlSystem Axes, double Interval)? __state) {
        __state = null;
        if(States.TryGetValue(__instance.BurnPlan, out var state) && state._combined) {
            __state = (__instance.ActiveControlSystem, __instance.SteeringInterval);
            __instance.ActiveControlSystem = state._rcsAxes;
            // Stock skips automatic RCS commands at longer TVC steering intervals.
            __instance.SteeringInterval = Math.Min(__instance.SteeringInterval, 0.1);
        }
    }

    [HarmonyFinalizer]
    [HarmonyPatch(typeof(FlightComputer), "ComputeRcsControl")]
    private static void EndRcs(FlightComputer __instance, (PerAxisAttitudeControlSystem Axes, double Interval)? __state) {
        if(__state is { } saved) {
            __instance.ActiveControlSystem = saved.Axes;
            __instance.SteeringInterval = saved.Interval;
        }
    }
}
