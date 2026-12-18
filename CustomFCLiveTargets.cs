using Brutal.Numerics;
using KSA;

namespace CustomFC;

// Track targets whose frame depends on the vehicle's state (Flp, Tail, LVLH), so the stock quaternion changes every tick.
// They run as Custom and CustomAttitudeTarget is recomputed each tick from the stock target.
// Prograde, Retrograde, Normal, Anti-Normal, Inward and Outward use the VLF frame, so the stock enum is used directly.
internal static class LiveTargets {
    public static bool IsLive(FlightComputerAttitudeTrackTarget target) => target is
        FlightComputerAttitudeTrackTarget.Forward or FlightComputerAttitudeTrackTarget.Backward or
        FlightComputerAttitudeTrackTarget.Up or FlightComputerAttitudeTrackTarget.Down or
        FlightComputerAttitudeTrackTarget.RadialIn or FlightComputerAttitudeTrackTarget.RadialOut;

    // VlfBody euler that makes the Custom target reproduce the stock target this tick.
    // Null when the stock target or the VlfBody frame is unavailable.
    public static double3? CustomEuler(FlightComputerAttitudeTrackTarget target, in FlightComputerNavigation nav) {
        if (target.GetTarget(in nav, null) is not { } stock) return null;
        if (VehicleReferenceFrameEx.GetVlfBody2Cci(nav.PositionCci, nav.VelocityCci) is not { } vlf2Cci) return null;
        // Custom computes Concatenate(euler, VlfBody2Cci), so solve for the euler that gives the stock quaternion.
        var euler2Vlf = doubleQuat.Concatenate(stock.Target2Cci, doubleQuat.Inverse(vlf2Cci));
        return VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(euler2Vlf);
    }
}
