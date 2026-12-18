using Brutal.Numerics;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace CustomFC;

// Window and button state that survives restarts. Stored as CustomFCSettings.json next to the mod DLL.
internal sealed record CustomFCSettingsData(
    bool WindowOpen,
    string SelectedCategory,
    bool CustomAttitudeProfile,
    bool CustomAttitudeOffset,
    bool ShowAzimuth,
    bool AzimuthByInclination,
    bool InclinationEcliptic,
    float InclinationDeg,
    float DirectAzimuthDeg,
    float[] ArrowLineColor);

internal static class CustomFCSettings {
    private static readonly string SettingsFilePath = Path.Combine(
        Path.GetDirectoryName(typeof(CustomFCSettings).Assembly.Location) ?? AppContext.BaseDirectory,
        "CustomFCSettings.json");

    private static readonly JsonSerializerOptions Options = new() { WriteIndented = true };

    // Serialized text of the last state written or loaded. Compared as text because the record holds an array.
    private static string? _lastSavedJson;

    // Applies the saved values to the window state. A missing or unreadable file keeps the defaults.
    public static void Load() {
        if(!File.Exists(SettingsFilePath)) return;
        try {
            string json = File.ReadAllText(SettingsFilePath);
            var data = JsonSerializer.Deserialize<CustomFCSettingsData>(json, Options);
            if(data == null) return;
            CustomFC.ApplySettings(data);
            _lastSavedJson = json;
        } catch(Exception ex) when(ex is JsonException or IOException) {
            // Keep the defaults; the next change will overwrite the unreadable file.
        }
    }

    // Writes only when the state differs from the last saved state, so this is cheap to call every frame.
    public static void SaveIfChanged(CustomFCSettingsData current) {
        string json = JsonSerializer.Serialize(current, Options);
        if(json == _lastSavedJson) return;
        _lastSavedJson = json;
        try {
            File.WriteAllText(SettingsFilePath, json);
        } catch(Exception ex) when(ex is IOException or UnauthorizedAccessException) {
            // A failed write is retried on the next change.
        }
    }

    public static float[] ToArray(float4 color) => [color.X, color.Y, color.Z, color.W];

    public static float4 ToFloat4(float[] color) => color.Length == 4
        ? new float4(color[0], color[1], color[2], color[3])
        : new float4(1f, 0f, 0f, 1f);
}
