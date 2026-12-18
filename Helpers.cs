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
    public static bool DrawCustomButton(string label, bool enabled, bool halo = false) {
        ConsoleStyle.PushLabelFont();
        float2 textSize = ImGui.CalcTextSize(label);
        float fontSize = ImGui.GetFontSize();
        ConsoleStyle.PopFont();

        float2 size = new(textSize.X + ConsoleWidgets.ButtonHorizontalPaddingPx * 2f,
            fontSize + ConsoleWidgets.ButtonVerticalPaddingPx * 2f);
        float2 pMin = ImGui.GetCursorScreenPos();
        float2 pMax = pMin + size;
        bool clicked = ImGui.InvisibleButton(new ImString(label), in size, ImGuiButtonFlags.None);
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
        drawList.AddText(pMin + (size - textSize) * 0.5f, ConsoleStyle.ApplyAlpha(text), label);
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