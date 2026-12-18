// Reads and writes to saved flightcomputer mode profiles.  File format is JSON, with each profile represented as an object containing the mode settings, and the label name to use.

using System.Collections.Generic;
using System.IO;
using System.Text.Json;
using System.Text.Json.Serialization;
using Brutal.Numerics;
using KSA;

namespace CustomFC;

// Full FlightComputer state for one saved mode. Null CustomAttitudeTarget means no custom attitude, which is also how rate modes are stored.
// AttitudeFrame is written for reference only. It is derived from AttitudeTrackTarget when the mode is applied.
// Front is the VehicleFront label, or null for stock.
internal sealed record SavedMode(
    string Label,
    FlightComputerAttitudeTrackTarget AttitudeTrackTarget,
    VehicleReferenceFrame AttitudeFrame,
    FlightComputerRollMode RollMode,
    double[]? CustomAttitudeTarget,
    FlightComputerBurnMode BurnMode,
    FlightComputerManualThrustMode ManualThrustMode,
    float AngleDeadband,
    float RateLimit,
    string? Front) {

    // Methods, not properties, so the JSON serializer does not write them out.
    public FlightMode ToFlightMode() => new(Label, AttitudeTrackTarget, RollMode,
        CustomAttitudeTarget is { Length: 3 } c ? new double3(c[0], c[1], c[2]) : null,
        new FlightComputerOverrides(BurnMode, ManualThrustMode, null, AngleDeadband, RateLimit));

    public VehicleFront? FindFront() => Front == null ? null : VehicleFront.Options.FirstOrDefault(f => f.Label == Front);
}

// Reads and writes saved flightcomputer modes as CustomFCProfiles.json next to the mod DLL.
// The file is a JSON array of SavedMode. Labels are unique.
internal static class SavedProfilesReadWrite {
    private static readonly string ProfilesFilePath = Path.Combine(
        Path.GetDirectoryName(typeof(SavedProfilesReadWrite).Assembly.Location) ?? AppContext.BaseDirectory,
        "CustomFCProfiles.json");

    private static readonly JsonSerializerOptions Options = new() {
        WriteIndented = true,
        Converters = { new JsonStringEnumConverter() }
    };

    private static List<SavedMode> _modes = new();

    // Set when the file exists but can't be parsed. Saves are refused so the user's file is not overwritten.
    public static string? LoadError { get; private set; }

    public static IReadOnlyList<SavedMode> Modes => _modes;

    public static void LoadProfiles() {
        if(!File.Exists(ProfilesFilePath)) {
            Commit([SeedTestMode()]);
            return;
        }
        try {
            _modes = JsonSerializer.Deserialize<List<SavedMode>>(File.ReadAllText(ProfilesFilePath), Options) ?? new();
            LoadError = null;
        } catch(Exception ex) when(ex is JsonException or IOException) {
            _modes = new();
            LoadError = ex.Message;
        }
    }

    // Adds the mode, or replaces the one with the same label in place. Returns false if the file could not be written.
    public static bool Upsert(SavedMode mode) {
        if(LoadError != null) return false;
        var next = new List<SavedMode>(_modes);
        int index = next.FindIndex(m => m.Label == mode.Label);
        if(index >= 0) next[index] = mode;
        else next.Add(mode);
        return Commit(next);
    }

    public static bool Remove(string label) {
        if(LoadError != null) return false;
        var next = new List<SavedMode>(_modes);
        next.RemoveAll(m => m.Label == label);
        return Commit(next);
    }

    // Copies the live FlightComputer state. Custom attitude is kept only under the Custom track target,
    // because the game reads CustomAttitudeTarget as a body rate under None.
    public static SavedMode Capture(string label, FlightComputer computer, VehicleFront? front) {
        var target = computer.AttitudeTrackTarget;
        double[]? custom = target == FlightComputerAttitudeTrackTarget.Custom
            ? [computer.CustomAttitudeTarget.X, computer.CustomAttitudeTarget.Y, computer.CustomAttitudeTarget.Z]
            : null;
        return new SavedMode(label, target, computer.AttitudeFrame, computer.RollMode, custom,
            computer.BurnMode, computer.ManualThrustMode, computer.AngleDeadband, computer.RateLimit, front?.Label);
    }

    private static bool Commit(List<SavedMode> next) {
        try {
            File.WriteAllText(ProfilesFilePath, JsonSerializer.Serialize(next, Options));
        } catch(Exception ex) when(ex is IOException or UnauthorizedAccessException) {
            return false;
        }
        _modes = next;
        return true;
    }

    // Seeded on first run so the saved mode path can be tested. It uses the PRO attitude from the OVEL row in CustomFCMain.
    private static SavedMode SeedTestMode() {
        var pro = VehicleReferenceFrame.VlfBody.QuaternionToEulerAngles(FlightComputerAttitudeTrackTargetEx.YAW_FLIP) + new double3(0, MathF.PI, 0);
        return new SavedMode("Test PRO", FlightComputerAttitudeTrackTarget.Custom, VehicleReferenceFrame.VlfBody,
            FlightComputerRollMode.Decoupled, [pro.X, pro.Y, pro.Z],
            FlightComputerBurnMode.Manual, FlightComputerManualThrustMode.Direct,
            FlightComputerAttitudeProfile.Balanced.GetDeadband(), FlightComputerAttitudeProfile.Balanced.GetRateLimit(), null);
    }
}   