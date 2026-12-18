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

internal sealed record AlaCarteMode() : FlightMode("Custom Ala Carte",
    FlightComputerAttitudeTrackTarget.None, Overrides: new(Profile: FlightComputerAttitudeProfile.Balanced));

[HarmonyPatch]
internal sealed class ModeController {
    // CopyFrom shares this identity between the live computer and its solver copy.
    private static readonly ConditionalWeakTable<BurnPlan, ModeController> States = new();
    private FlightMode? _requested;
    private FlightComputerAttitudeMode _previousMode;
    private FlightComputerAttitudeTrackTarget _previousTarget;
    private VehicleReferenceFrame _previousFrame;
    private FlightComputerRollMode _previousRoll;
    private double3 _previousCustom;
    // Values replaced when the active mode's overrides were applied.
    private FlightComputerOverrides _stock = new();

    public FlightMode? Active { get; private set; }
    // While true, the applied mode is held and requests are only stored until Standby is turned off.
    public bool Standby { get; set; }
    public volatile VehicleFront? Front;
    public bool CombinedControl { get; set; }
    private bool _combined;
    private PerAxisAttitudeControlSystem _rcsAxes;
    public AlaCarteMode AlaCarte { get; private set; } = new();

    // Any Ala carte button engages the mode when pressed.
    public void Configure(AlaCarteMode mode) {
        _requested = mode;
        AlaCarte = mode;
    }

    public static ModeController For(FlightComputer computer) =>
        States.GetValue(computer.BurnPlan, static _ => new ModeController());

    public void Toggle(FlightMode mode) => _requested = _requested == mode ? null : mode;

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
            state.ApplyRequest(computer);
        }
    }

    // Writes the live direction's doubleQuat and rates over the stock result, using the nav the game just built.
    [HarmonyPostfix]
    [HarmonyPatch(typeof(FlightComputer), "UpdateAttitudeTarget")]
    private static void OverrideAttitudeTarget(FlightComputer __instance, in FlightComputerNavigation nav) {
        if(!States.TryGetValue(__instance.BurnPlan, out var state)) return;
        if(state.Active is { Live: { } direction } mode && mode.Matches(__instance) &&
           direction.Solve(in nav) is { } target) {
            // The offset is an euler rotation in the live frame, placed in front of the direction as the stock Custom target does.
            if(mode.LiveOffset is { } offset) {
                target.Target2Cci = doubleQuat.Concatenate(mode.Frame.EulerAnglesToQuaternion(offset), target.Target2Cci);
            }
            __instance.AttitudeTarget = target;
        }
    }

    internal void ApplyRequest(FlightComputer computer) {
        _combined = CombinedControl;
        if(Active != null && !Active.Matches(computer)) {
            // A stock command or another mod took over. Never restore over its selection.
            if(computer.RollMode == Active.StockRoll) {
                computer.RollMode = _previousRoll;
            }
            if(Active.CustomTarget != null && computer.AttitudeTrackTarget != FlightComputerAttitudeTrackTarget.Custom) {
                computer.CustomAttitudeTarget = _previousCustom;
            }
            RestoreTuning(computer);
            Active = _requested = null;
            return;
        }
        if(Standby || Active == _requested) return;

        // Put back the previous mode's overrides before applying anything new.
        if(Active?.HasOverrides == true) RestoreTuning(computer);
        if(_requested == null) {
            computer.AttitudeMode = _previousMode;
            computer.AttitudeTrackTarget = _previousTarget;
            computer.AttitudeFrame = _previousFrame;
            computer.RollMode = _previousRoll;
            computer.CustomAttitudeTarget = _previousCustom;
        } else {
            if(Active == null) {
                _previousMode = computer.AttitudeMode;
                _previousTarget = computer.AttitudeTrackTarget;
                _previousFrame = computer.AttitudeFrame;
                _previousRoll = computer.RollMode;
                _previousCustom = computer.CustomAttitudeTarget;
            }
            if(_requested.Overrides is { Any: true } overrides) {
                _stock = overrides.Apply(computer);
            }
            computer.TrackTarget(_requested.EffectiveTrackTarget);
            // CustomAttitudeTarget doubles as the rate command when the track target is None, so never leave it behind.
            computer.CustomAttitudeTarget = _requested.CustomTarget ?? _previousCustom;
            computer.AttitudeFrame = _requested.Frame;
            computer.RollMode = _requested.StockRoll;
        }

        Active = _requested;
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
