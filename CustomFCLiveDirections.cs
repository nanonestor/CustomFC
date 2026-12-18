using Brutal.Numerics;
using KSA;

namespace CustomFC;

// Directions the mod holds with a live doubleQuat target. Each one solves the same quaternion and rates as the
// matching stock FlightComputerAttitudeTrackTarget, but every tick from VehicleReferenceFrameEx, so the mod never
// uses the stock enum or a euler angle for them.
// OVEL uses the velocity-frame set (Prograde..Outward); ORBIT uses the local vertical set (Ahead..RadialOut).
// TGT uses the target set (Toward, Away, Align, Antivel), which needs a selected navigation target.
internal enum LiveDirection {
    Prograde, Retrograde, Normal, AntiNormal, Inward, Outward,
    Ahead, Behind, RadialIn, RadialOut,
    Forward, Backward, Up, Down,
    Toward, Away, Align, Antivel, Vel
}

internal static class LiveDirections {
    // The navball frame the direction is shown against, matching the stock GetNavballReferenceFrame mapping.
    public static VehicleReferenceFrame NavballFrame(this LiveDirection direction) => direction switch {
        LiveDirection.Forward or LiveDirection.Backward or LiveDirection.Up or LiveDirection.Down => VehicleReferenceFrame.EnuBody,
        LiveDirection.Ahead or LiveDirection.Behind or LiveDirection.RadialIn or LiveDirection.RadialOut => VehicleReferenceFrame.Lvlh,
        LiveDirection.Toward or LiveDirection.Away or LiveDirection.Align or LiveDirection.Antivel or LiveDirection.Vel => VehicleReferenceFrame.Dock,
        _ => VehicleReferenceFrame.VlfBody
    };

    // Returns null when the frame is unavailable this tick. The caller then keeps the stock target.
    public static AttitudeTarget? Solve(this LiveDirection direction, in FlightComputerNavigation nav) {
        var parent = nav.Parent;
        var pos = nav.PositionCci;
        var vel = nav.VelocityCci;
        var (target2Cci, rates) = direction switch {
            LiveDirection.Forward => (VehicleReferenceFrameEx.GetFlp2Cci(parent, pos, vel),
                VehicleReferenceFrameEx.GetFlpFrameRatesCci(parent, pos, vel)),
            LiveDirection.Backward => (Flip(VehicleReferenceFrameEx.GetFlp2Cci(parent, pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_FLIP),
                VehicleReferenceFrameEx.GetFlpFrameRatesCci(parent, pos, vel)),
            LiveDirection.Up => (VehicleReferenceFrameEx.GetTail2Cci(parent, pos, vel),
                VehicleReferenceFrameEx.GetTailFrameRatesCci(parent, pos, vel)),
            LiveDirection.Down => (Flip(VehicleReferenceFrameEx.GetTail2Cci(parent, pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_FLIP),
                VehicleReferenceFrameEx.GetTailFrameRatesCci(parent, pos, vel)),
            LiveDirection.Ahead => (VehicleReferenceFrameEx.GetLvlh2Cci(pos, vel),
                VehicleReferenceFrameEx.GetLvlhFrameRatesCci(pos, vel)),
            LiveDirection.Behind => (Flip(VehicleReferenceFrameEx.GetLvlh2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.YAW_FLIP),
                VehicleReferenceFrameEx.GetLvlhFrameRatesCci(pos, vel)),
            LiveDirection.RadialOut => (Flip(VehicleReferenceFrameEx.GetLvlh2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_UP),
                VehicleReferenceFrameEx.GetLvlhFrameRatesCci(pos, vel)),
            LiveDirection.RadialIn => (Flip(VehicleReferenceFrameEx.GetLvlh2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_DOWN),
                VehicleReferenceFrameEx.GetLvlhFrameRatesCci(pos, vel)),
            LiveDirection.Prograde => (VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.Retrograde => (Flip(VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.YAW_FLIP),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.Normal => (Flip(VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.YAW_LEFT),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.AntiNormal => (Flip(VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.YAW_RIGHT),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.Outward => (Flip(VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_UP),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.Inward => (Flip(VehicleReferenceFrameEx.GetVlfBody2Cci(pos, vel), FlightComputerAttitudeTrackTargetEx.PITCH_DOWN),
                VehicleReferenceFrameEx.GetVlfFrameRatesCci(parent.Mass, pos, vel)),
            LiveDirection.Toward => (VehicleReferenceFrameEx.GetTgt2Cci(pos, nav.Target),
                VehicleReferenceFrameEx.GetTgtFrameRatesCci(pos, vel, nav.Target)),
            LiveDirection.Away => (Flip(VehicleReferenceFrameEx.GetTgt2Cci(pos, nav.Target), FlightComputerAttitudeTrackTargetEx.PITCH_FLIP),
                VehicleReferenceFrameEx.GetTgtFrameRatesCci(pos, vel, nav.Target)),
            LiveDirection.Align => (VehicleReferenceFrameEx.GetDock2Cci(nav.Target),
                VehicleReferenceFrameEx.GetDockFrameRatesCci(nav.Target)),
            LiveDirection.Antivel => (Flip(VehicleReferenceFrameEx.GetTvel2Cci(pos, vel, nav.Target), FlightComputerAttitudeTrackTargetEx.PITCH_FLIP),
                double3.Zero),
            LiveDirection.Vel => (VehicleReferenceFrameEx.GetTvel2Cci(pos, vel, nav.Target),
                double3.Zero),
            _ => ((doubleQuat?)null, double3.Zero)
        };
        if(target2Cci is not { } q) return null;
        return new AttitudeTarget { Target2Cci = q, RatesCci = rates };
    }

    // Same order as the stock ConcatIfNotNull: the flip is applied in the frame's own axes.
    private static doubleQuat? Flip(doubleQuat? frame2Cci, doubleQuat flip) =>
        frame2Cci is { } frame ? doubleQuat.Concatenate(flip, frame) : null;
}
