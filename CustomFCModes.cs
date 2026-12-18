using Brutal.Numerics;
using KSA;
using KSA.Kfs.Host;
using System.Numerics;


namespace CustomFC;

/* Preset modes kept for reference only. Not compiled or loaded.
// Retrograde using the Custom track target. Matches stock Retrograde (YAW_FLIP in the VlfBody frame)
// but goes through CustomAttitudeTarget. Roll is left free (Roll = null), like Prograde/Retrograde.
static class CustomFCModes
{
    // All possible FlightComputer overrides are:
    // - AngleDeadband: The angular deadband for attitude control. - values in radians
    // - RateLimit: The maximum rate of change for attitude control. - values in radians per second
    // - Profile: The attitude profile (Strict, Balanced, Relaxed) - these are preset configurations of angledeadband and rate limit.
    // - BurnMode: The burn mode for the flight computer (e.g., Normal, Retrograde, Prograde).
    // - ManualThrustMode: The manual thrust mode for the flight computer.

    // - CustomTarget: The custom target orientation for the flight computer when using the Custom track target.


    // VehicleReferenceFrame types:
    // - EclBody: The ecliptic body frame.
    // - EnuBody: The equatorial body frame.
    // - Lvlh: Frame aligned with the local vertical and horizontal directions of the parent body.
    // - VlfBody: The vehicle's local frame (body frame) - used for custom attitude targets relative to the vehicle itself.
    // - BurnBody: The burn frame of reference for the flight computer.
    // - Dock: The docking frame of reference for the flight computer.

    // To modify, adjust the corresponding component of the double3 returned by QuaternionToEulerAngles (roll, pitch, yaw). Values are in radians.
    // in radians 180 degrees is MathF.PI



    public static readonly FlightMode OvelRetrogradeRoll = new("OVEL Retrograde Roll (Custom)",
        FlightComputerAttitudeTrackTarget.Custom,
        CustomTarget: VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP));
        
    public static readonly FlightMode OvelRetrogradePitchUp = new("OVEL Retrograde Pitch Up 30 degrees",
        FlightComputerAttitudeTrackTarget.Custom,
        CustomTarget: VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP) + new double3(0, -MathF.PI / 6, 0));

    // 180 degrees in radians is MathF.PI
    // euler angles are in the order of roll, pitch, yaw and the units are radians
    public static readonly FlightMode OvelProgradePitchUp = new("OVEL Prograde Pitch Up 30 degrees",
        FlightComputerAttitudeTrackTarget.Custom,
        CustomTarget: VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP) + new double3(0, (MathF.PI / 6)-MathF.PI, 0));
    
       
    // Same as OvelRetrogradeRoll, but with its own AngleDeadband and RateLimit (example values, tune as needed)
    public static readonly FlightMode OvelRetrogradeRollWithDeadbands = new("OVEL Retrograde Roll with tight deadbands",
        FlightComputerAttitudeTrackTarget.Custom,
        Overrides: new(AngleDeadband: 0.002f, RateLimit: 0.2f),
        CustomTarget: VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP));

    // Custom SURF forward with roll free but 30 degrees pitch up
    public static readonly FlightMode SurfForwardRoll = new("SURF Forward Roll (Custom)",
        FlightComputerAttitudeTrackTarget.Custom,
        CustomTarget: VehicleReferenceFrame.Lvlh.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP) + new double3(0, (MathF.PI / 6)-MathF.PI, 0));


    public static readonly FlightMode STAR_Rate = new("RATE",
        FlightComputerAttitudeTrackTarget.Custom,
        CustomTarget: VehicleReferenceFrame.EclBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP));






















*/