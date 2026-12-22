using Brutal.ImGuiApi;
using Brutal.ImGuiApi.Extensions;
using Brutal.Numerics;
using KSA;

namespace CustomFC;

internal static class Helpers {
    // Color of the ring drawn around buttons that hold a Standby value.
    public static float4 HaloColor = new(1f, 0.41f, 0.71f, 1f);

    private static uint ToU32(float4 c) =>
        ((uint)(c.W * 255f) << 24) | ((uint)(c.Z * 255f) << 16) | ((uint)(c.Y * 255f) << 8) | (uint)(c.X * 255f);

    // halo draws a ring just outside the button.
    // id (optional) keeps the ImGui widget id unique when two buttons show the same label.
    public static bool DrawCustomButton(string label, bool enabled, bool halo = false, string? id = null) {
        // Text after "##" is only an ImGui id suffix, so it is not drawn.
        string text_ = label.Split("##")[0];
        ConsoleStyle.PushLabelFont();
        float2 textSize = ImGui.CalcTextSize(text_);
        float fontSize = ImGui.GetFontSize();
        ConsoleStyle.PopFont();

        float2 size = new(textSize.X + ConsoleWidgets.ButtonHorizontalPaddingPx * 2f,
            fontSize + ConsoleWidgets.ButtonVerticalPaddingPx * 2f);
        float2 pMin = ImGui.GetCursorScreenPos();
        float2 pMax = pMin + size;
        bool clicked = ImGui.InvisibleButton(new ImString(id ?? label), in size, ImGuiButtonFlags.None);
        uint text = enabled ? ConsoleStyle.PositiveU32 : ConsoleStyle.TextLabelU32;
        uint border = enabled || ImGui.IsItemHovered() ? text : ConsoleStyle.FrameU32;

        ImDrawListPtr drawList = ImGui.GetWindowDrawList();
        drawList.AddRect(in pMin, in pMax, ConsoleStyle.ApplyAlpha(border), ConsoleStyle.FrameRoundingPx,
            ImDrawFlags.None, ConsoleStyle.WindowBorderThicknessPx);
        if(halo) {
            const float gap = 3f;
            float2 haloMin = pMin - new float2(gap, gap);
            float2 haloMax = pMax + new float2(gap, gap);
            drawList.AddRect(in haloMin, in haloMax, ToU32(HaloColor), ConsoleStyle.FrameRoundingPx + gap,
                ImDrawFlags.None, 2f);
        }
        ConsoleStyle.PushLabelFont();
        drawList.AddText(pMin + (size - textSize) * 0.5f, ConsoleStyle.ApplyAlpha(text), text_);
        ConsoleStyle.PopFont();
        return clicked;
    }

    // When false, blinking dots are drawn continuously instead. Set from the Buttons Blink button and saved with the window settings.
    public static bool DotsBlink { get; set; } = true;

    // Status dot centered vertically on the text line it is drawn in. Red stays steady; green blinks with 1 s on and 1 s off when blink is set.
    // scale multiplies the dot radius. A color overrides the green/red choice and blinks the same way as green when blink is set.
    public static void DrawStatusDot(bool green, bool blink, float scale = 1f, float4? color = null) {
        float lineHeight = ImGui.GetTextLineHeight();
        float radius = ImGui.GetFontSize() * 0.3f * scale;
        float2 pos = ImGui.GetCursorScreenPos();
        float2 center = pos + new float2(radius, lineHeight * 0.5f);
        float2 size = new(radius * 2f, lineHeight);
        ImGui.Dummy(in size);
        if(DotsBlink && blink && (green || color != null) && ImGui.GetTime() % 2.0 >= 1.0) return;

        uint dotColor = color is { } custom
            ? ImGui.ColorConvertFloat4ToU32(custom)
            : green
                ? ConsoleStyle.PositiveU32
                : ImGui.ColorConvertFloat4ToU32(new float4(1f, 0.2f, 0.2f, 1f));
        ImGui.GetWindowDrawList().AddCircleFilled(in center, radius, ConsoleStyle.ApplyAlpha(dotColor));
    }

    // Dot after a selectable button: nothing when not selected, red when selected and MASTER is off, blinking green when applied.
    public static void DrawSelectionDot(bool selected, bool masterOn, float scale = 1f) {
        if(!selected) return;
        ImGui.SameLine();
        DrawStatusDot(masterOn, true, scale);
    }

    // Toggle button for the section tabs. When on it is filled with the window title bar color and
    // white text, matching the Oh My Stars tab buttons; when off it is the regular outlined button.
    public static bool DrawSectionToggle(string label, bool on) {
        if(!on) return DrawCustomButton(label, false);

        ConsoleStyle.PushLabelFont();
        float2 textSize = ImGui.CalcTextSize(label);
        float fontSize = ImGui.GetFontSize();
        ConsoleStyle.PopFont();

        float2 size = new(textSize.X + ConsoleWidgets.ButtonHorizontalPaddingPx * 2f,
            fontSize + ConsoleWidgets.ButtonVerticalPaddingPx * 2f);
        float2 pMin = ImGui.GetCursorScreenPos();
        float2 pMax = pMin + size;
        bool clicked = ImGui.InvisibleButton(new ImString($"##Section_{label}"), in size, ImGuiButtonFlags.None);
        bool hovered = ImGui.IsItemHovered();

        float4 titleBarColor = ImGui.GetStyleColorVec4(ImGuiCol.TitleBgActive);
        uint fill = ImGui.ColorConvertFloat4ToU32(new float4(titleBarColor.X, titleBarColor.Y, titleBarColor.Z, 1f));
        uint textColor = ImGui.ColorConvertFloat4ToU32(new float4(1f, 1f, 1f, 1f));

        ImDrawListPtr drawList = ImGui.GetWindowDrawList();
        drawList.AddRectFilled(in pMin, in pMax, ConsoleStyle.ApplyAlpha(fill), ConsoleStyle.FrameRoundingPx);
        if(hovered) {
            drawList.AddRectFilled(in pMin, in pMax, ConsoleStyle.ApplyAlpha(ConsoleStyle.ButtonHoverLightenU32), ConsoleStyle.FrameRoundingPx);
        }
        drawList.AddRect(in pMin, in pMax, ConsoleStyle.ApplyAlpha(ConsoleStyle.FrameU32), ConsoleStyle.FrameRoundingPx,
            ImDrawFlags.None, ConsoleStyle.WindowBorderThicknessPx);

        ConsoleStyle.PushLabelFont();
        drawList.AddText(pMin + (size - textSize) * 0.5f, ConsoleStyle.ApplyAlpha(textColor), label);
        ConsoleStyle.PopFont();
        return clicked;
    }

    // takes in a brutal.numerics.doublequat and converts it to Euler angles (roll, pitch, yaw) in radians.
    public static double3 QuatToEuler(doubleQuat quat) {
        double3 euler;
        double sinr_cosp = 2 * (quat.W * quat.X + quat.Y * quat.Z);
        double cosr_cosp = 1 - 2 * (quat.X * quat.X + quat.Y * quat.Y);
        euler.X = Math.Atan2(sinr_cosp, cosr_cosp);

        double sinp = 2 * (quat.W * quat.Y - quat.Z * quat.X);
        if (Math.Abs(sinp) >= 1)
            euler.Y = Math.CopySign(Math.PI / 2, sinp);
        else
            euler.Y = Math.Asin(sinp);

        double siny_cosp = 2 * (quat.W * quat.Z + quat.X * quat.Y);
        double cosy_cosp = 1 - 2 * (quat.Y * quat.Y + quat.Z * quat.Z);
        euler.Z = Math.Atan2(siny_cosp, cosy_cosp);

        return euler;
    }
}