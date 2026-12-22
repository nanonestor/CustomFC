// Custom docking camera: a secondary viewport in fixed docking mode, with an overlay drawn on top.
// Overlay: a white crosshair, a blue arrow from the center toward the target port's transverse direction
// (length scales with the transverse distance), orange up/down and left/right arrows for the relative velocity
// (length scales with speed), and RCS dots on the crosshair ends for transverse thrusters that are firing.

using Brutal.ImGuiApi;
using Brutal.ImGuiApi.Internal;
using Brutal.Numerics;
using KSA;
using System.Collections.Generic;

namespace CustomFC {
    internal static class CustomFCDockingCam {
        private sealed class DockingCamOwner : IViewportOwner { }

        private static readonly IViewportOwner Owner = new DockingCamOwner();

        private const string ViewportName = "Docking Cam";
        private static readonly int2 ViewportSize = new int2(500, 500);
        internal static readonly float[] ZoomFovDegrees = { 30f, 60f, 90f };

        // Index into ZoomFovDegrees, set by the FOV buttons in the DOCK section.
        internal static int ZoomIndex { get; set; } = 1;

        // Window size presets, as multiples of ViewportSize. Index into this, set by the DOCK section.
        internal static readonly float[] SizeScales = { 1f, 1.5f, 2f, 2.5f, 3f };
        internal static int SizeIndex { get; set; } = 1;

        // The docking cam is on while Enabled. The DOCK section sets it; the viewport closing clears it.
        internal static bool Enabled { get; set; }

        internal static bool ShowTransverseArrow { get; set; } = true;
        internal static bool ShowVelocityArrow { get; set; }
        // Swaps which side of the crosshair each thruster dot is drawn on, for users who read the direction the other way.
        internal static bool ReverseThrusterDots { get; set; }

        // Overlay sizes in pixels at ViewportSize. They scale with the window (see DrawViewportOverlay).
        // Crosshair half-length. Arrows are at most twice this long.
        private const float ArmPx = 40f;
        private const float MaxArrowPx = 2f * ArmPx;
        // Line and arrow thickness in pixels at 1x UI scale. Set by the DOCK slider and saved in settings.
        internal static float ThicknessPx = 1f;
        private const float DotRadiusPx = 4f;
        // Rotation bars: linear scale. The line reaches the end at RotBarFullScaleDeg.
        private const float RotBarFullScaleDeg = 20f;
        internal static bool ShowRotationBars { get; set; } = true;
        private const float RotBarHalfLengthPx = 100f;
        private const float RotBarInsetPx = 8f;
        // Separation readout colors: a rate above FastRateMps is red; within CloseWarningDistanceM a rate above CloseWarningRateMps is red and blinks a warning.
        private const double FastRateMps = 5.0;
        private const double CloseWarningDistanceM = 20.0;
        private const double CloseWarningRateMps = 0.75;
        // How long a thruster dot stays on after its thruster last fired.
        internal static float DotHoldSeconds = 0.3f;
        // Thruster flags for right, left, up, down, matching the dot positions in DrawViewportOverlay.
        private static readonly ThrusterMapFlags[] DotFlags = {
            ThrusterMapFlags.TranslateRight, ThrusterMapFlags.TranslateLeft, ThrusterMapFlags.TranslateUp, ThrusterMapFlags.TranslateDown,
        };
        // Time (seconds, from Environment.TickCount64) each dot direction last saw its thruster firing.
        private static readonly double[] _dotLastFiredSec = { double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity };
        private const float ArrowHeadPx = 5f;
        // Transverse target arrow: zero length at zero transverse distance, full length from ArrowFullScaleDistanceM up.
        private const float ArrowFullScaleDistanceM = 10f;
        // Relative velocity arrows: zero length at zero speed, full length from ArrowFullScaleSpeedMps up.
        private const float ArrowFullScaleSpeedMps = 1f;
        // Target docking ports offered in the dropdown must be within this range (meters), as in the stock target menu.
        private const double TargetRangeM = 500.0;

        // Colors picked in the DOCK section (RGB, 0-1). Saved in the settings file.
        internal static float3 CrosshairColor = new float3(1f, 1f, 1f);
        internal static float3 TransverseArrowColor = new float3(60f / 255f, 140f / 255f, 1f);
        internal static float3 VelocityArrowColor = new float3(1f, 170f / 255f, 40f / 255f);
        internal static float3 ThrusterDotColor = new float3(1f, 1f, 0f);

        // Y shape: 3 male spokes on the host port and 3 female spokes on the target port.
        // Spokes are white while the directions are misaligned, then red or green for the rotational state.
        internal static bool ShowYShape { get; set; } = true;
        // Draws the direction and velocity arrows from up-right of center instead of from the center.
        internal static bool ShowOffsetArrows { get; set; }
        // Whether the Settings dropdown in the DOCK section is expanded. Not saved.
        internal static bool ShowDockSettings;
        // Crosshair and Y shape share one choice: exactly one is shown at a time.
        internal static bool ShowCrosshair { get => !ShowYShape; set => ShowYShape = !value; }
        private const float SpokeLengthPx = 30f;
        // The target's crosshair and Y shrink linearly from full size at 0 m to TargetMinScale at TargetScaleFarM and beyond.
        private const double TargetScaleFarM = 100.0;
        private const float TargetMinScale = 0.25f;
        // Largest boresight twist still counted as rotationally aligned.
        private const float MatingToleranceDeg = 2.5f;
        private const float DirectionToleranceDeg = 2.5f;

        // Multiplier on top of the window-size scale for everything drawn. Index into UiScales.
        // The default (2x) is twice the size these overlays were first drawn at.
        internal static readonly float[] UiScales = { 1f, 1.5f, 2f, 2.5f, 3f, 4f };
        internal static int UiScaleIndex { get; set; } = 2;

        private static PortFrame? _hostFrame;
        private static PortFrame? _targetFrame;
        private static double3? _relVelocityEcl;

        // Scale from ViewportSize to the current window, set at the start of each overlay draw.
        private static float _overlayScale = 1f;

        // True once the window has been given its preset size since it was claimed.
        private static bool _initialSizeSet;

        // Runs every frame. Claims the viewport while Enabled and a host port is set, and releases it otherwise.
        internal static void Update(Vehicle? vehicle) {
            if(!Enabled || vehicle == null || GetDockingPorts(vehicle).Count == 0) {
                // No docking ports (or the toggle is off): the toggle does nothing.
                ReleaseViewport();
                Enabled = false;
                return;
            }

            DockingPort? host = FindHostPort(vehicle);
            if(host == null || !IsUsableConnector(host)) {
                // No port is set to command from here yet. Stay on and open once one is selected.
                ReleaseViewport();
                return;
            }

            if(!ViewportRegistry.TryGetOwned(Owner, out IGameViewport? viewport)) {
                if(!ViewportRegistry.TryClaimSecondaryViewport(Owner, out viewport) || viewport == null) {
                    Enabled = false;
                    return;
                }
                ConfigureViewport(viewport);
                // A freshly claimed viewport follows the Sun (ResetToDefaults). Follow the vehicle in the same
                // call so no frame renders with the Sun as the follow target.
                viewport.GetCamera().SetFollow(vehicle, tidalLocking: true, changeControl: false, alert: false);
            }

            if(!viewport.Visible) {
                // The user closed the viewport window.
                ReleaseViewport();
                Enabled = false;
                return;
            }

            KeepWindowSquare();

            Camera camera = viewport.GetCamera();
            if(camera.Following != vehicle) {
                camera.SetFollow(vehicle, tidalLocking: true, changeControl: false, alert: false);
            }
            // The stock FixedController puts the camera on this connector's frame when DockingConnector is set.
            viewport.FixedController.DockingConnector = host.Connector;
            camera.SetFieldOfView(ZoomFovDegrees[ZoomIndex]);

            _targetFrame = GetTargetPortFrame(vehicle);
            _relVelocityEcl = GetRelativeVelocityEcl(vehicle);
            _hostFrame = GetPortFrame(vehicle, host);
        }

        internal static void DrawViewportOverlay(Vehicle? vehicle) {
            if(vehicle == null || !ViewportRegistry.TryGetOwned(Owner, out IGameViewport? viewport) || !viewport.Visible) {
                return;
            }

            float2 origin = viewport.Position;
            float2 size = new float2(viewport.Size.X, viewport.Size.Y);
            if(!(size.X > 0f && size.Y > 0f)) {
                return;
            }
            float2 center = origin + size * 0.5f;
            // Overlay sizes are authored for ViewportSize; scale them to the current window (uniform, so arrows stay inside).
            _overlayScale = MathF.Min(size.X, size.Y) / ViewportSize.X * UiScales[UiScaleIndex];
            uint crosshairColor = ToU32(CrosshairColor);
            uint transverseColor = ToU32(TransverseArrowColor);
            uint velocityColor = ToU32(VelocityArrowColor);
            uint dotColor = ToU32(ThrusterDotColor);
            float arm = ArmPx * _overlayScale;
            float dotRadius = DotRadiusPx * _overlayScale;
            float maxArrow = MaxArrowPx * _overlayScale;
            float thickness = ThicknessPx * _overlayScale;

            ImDrawListPtr drawList = ImGui.GetForegroundDrawList();
            float2 left = center + new float2(-arm, 0f);
            float2 right = center + new float2(arm, 0f);
            float2 top = center + new float2(0f, -arm);
            float2 bottom = center + new float2(0f, arm);

            // Text line pitch is in unscaled pixels: the ImGui font is not scaled with the overlay.
            float linePitch = ImGui.GetTextLineHeight() + 2f;
            if(ShowCrosshair) {
                ImDrawListExtensions.AddLine(drawList, left, right, crosshairColor, thickness);
                ImDrawListExtensions.AddLine(drawList, top, bottom, crosshairColor, thickness);

                // A matching crosshair on the target connector, scaled by its distance.
                if(_hostFrame is PortFrame crossHost && _targetFrame is PortFrame crossTarget) {
                    float2 targetCross = viewport.GetCamera().EclToScreen(crossTarget.Position);
                    if(!float.IsNaN(targetCross.X) && !float.IsNaN(targetCross.Y)) {
                        float targetArm = arm * TargetScaleFor(crossHost, crossTarget);
                        float2 tc = origin + targetCross;
                        if(IsInsideViewport(targetCross, size)) {
                            ImDrawListExtensions.AddLine(drawList, tc + new float2(-targetArm, 0f), tc + new float2(targetArm, 0f), crosshairColor, thickness);
                            ImDrawListExtensions.AddLine(drawList, tc + new float2(0f, -targetArm), tc + new float2(0f, targetArm), crosshairColor, thickness);
                        } else {
                            DrawOffscreenTargetArrow(drawList, origin, size, targetCross, crosshairColor, thickness, _overlayScale);
                        }
                    }
                }
            }

            if(ShowYShape) {
                Camera spokeCamera = viewport.GetCamera();
                float spokeLength = SpokeLengthPx * _overlayScale;
                // Both connectors use the same spoke layout (0/120/240 from up), each in its own connector face.
                // Every Y is projected onto the screen basis (right = connector +Y, up = connector -Z), so a rotated target shows its true orientation.
                if(_hostFrame is PortFrame hostFrame) {
                    uint spokeColor = crosshairColor;
                    float2 targetScreen = default;
                    bool targetVisible = false;
                    if(_targetFrame is PortFrame targetPortFrame) {
                        // EclToScreen is relative to the viewport's top-left corner; NaN when the target is behind the camera.
                        targetScreen = spokeCamera.EclToScreen(targetPortFrame.Position);
                        targetVisible = !float.IsNaN(targetScreen.X) && !float.IsNaN(targetScreen.Y);

                        // White until the boresights face each other; then green when rotationally aligned, red when not.
                        byte4 green = new byte4(0, 255, 0, 255);
                        byte4 red = new byte4(255, 0, 0, 255);
                        float2 statusBase = origin + new float2(10f, size.Y - 30f * _overlayScale);
                        bool directionAligned = IsDirectionAligned(hostFrame, targetPortFrame);
                        ImGuiHelper.DrawTextOnScreen(drawList, statusBase, directionAligned ? "direction aligned" : "direction misaligned", directionAligned ? green : red);
                        if(!directionAligned) {
                            spokeColor = ToU32(new float3(1f, 1f, 1f));
                        } else {
                            float twistDeg = (float)GetBoresightTwistDeg(hostFrame, targetPortFrame);
                            bool rotAligned = MathF.Abs(twistDeg) <= MatingToleranceDeg;
                            string rotText = (rotAligned ? "rot. aligned" : "rot misaligned") + $" ({twistDeg:0.0} deg)";
                            ImGuiHelper.DrawTextOnScreen(drawList, statusBase - new float2(0f, linePitch), rotText, rotAligned ? green : red);
                            spokeColor = rotAligned ? ToU32(new float3(0f, 1f, 0f)) : ToU32(new float3(1f, 0f, 0f));
                        }
                    }

                    DrawPortSpokes(drawList, center, hostFrame, hostFrame, 0f, spokeColor, spokeLength, thickness);
                    if(_targetFrame is PortFrame targetSpokeFrame && targetVisible) {
                        if(IsInsideViewport(targetScreen, size)) {
                            DrawPortSpokes(drawList, origin + targetScreen, targetSpokeFrame, hostFrame, 0f, spokeColor, spokeLength * TargetScaleFor(hostFrame, targetSpokeFrame), thickness);
                        } else {
                            DrawOffscreenTargetArrow(drawList, origin, size, targetScreen, spokeColor, thickness, _overlayScale);
                        }
                    }
                }
            }


            // Connector separation (target minus host) and its rate of change. When directionally aligned, shown per host
            // connector axis; otherwise as total distance and total relative speed.
            if(_hostFrame is PortFrame sepHost && _targetFrame is PortFrame sepTarget && _relVelocityEcl is double3 relToTarget) {
                double3 separation = sepTarget.Position - sepHost.Position;
                // The rate of change of the separation is the target's velocity relative to ours, the negation of relToTarget.
                double3 separationRate = relToTarget * -1.0;
                byte4 white = new byte4(255, 255, 255, 255);
                byte4 red = new byte4(255, 0, 0, 255);
                double totalDistance = separation.Length();
                bool blinkOn = (Environment.TickCount64 / 500) % 2 == 0;
                if(IsDirectionAligned(sepHost, sepTarget)) {
                    double3[] axes = { sepHost.XAxis, sepHost.YAxis, sepHost.ZAxis };
                    string[] axisNames = { "X", "Y", "Z" };
                    for(int i = 0; i < axes.Length; i++) {
                        double rate = double3.Dot(separationRate, axes[i]);
                        double absRate = Math.Abs(rate);
                        bool closeAndFast = totalDistance < CloseWarningDistanceM && absRate > CloseWarningRateMps;
                        bool fast = absRate > FastRateMps;
                        string line = $"{axisNames[i]}: {double3.Dot(separation, axes[i]):0.00} m   {rate:+0.00;-0.00;0.00} m/s";
                        if(closeAndFast && blinkOn) {
                            line += "  WARNING";
                        }
                        ImGuiHelper.DrawTextOnScreen(drawList, origin + new float2(10f, 10f * _overlayScale + linePitch * i), line, fast || closeAndFast ? red : white);
                    }
                } else {
                    double totalSpeed = separationRate.Length();
                    bool closeAndFast = totalDistance < CloseWarningDistanceM && totalSpeed > CloseWarningRateMps;
                    bool fast = totalSpeed > FastRateMps;
                    string distLine = $"Distance: {totalDistance:0.00} m";
                    string speedLine = $"Velocity: {totalSpeed:0.00} m/s";
                    if(closeAndFast && blinkOn) {
                        speedLine += "  WARNING";
                    }
                    ImGuiHelper.DrawTextOnScreen(drawList, origin + new float2(10f, 10f * _overlayScale), distLine, white);
                    ImGuiHelper.DrawTextOnScreen(drawList, origin + new float2(10f, 10f * _overlayScale + linePitch), speedLine, fast || closeAndFast ? red : white);
                }
            }

            // Non-boresight rotation misalignment: left bar is about the host Y axis, bottom bar about the host Z axis.
            if(ShowRotationBars && _hostFrame is PortFrame barHost && _targetFrame is PortFrame barTarget) {
                (double yDeg, double zDeg) = GetSwingDegrees(barHost, barTarget);
                DrawRotationBars(drawList, origin, size, yDeg, zDeg);
            }

            // Arrows start from the center, or from up-right by the active mode's center-to-end length when offset.
            float2 arrowCenter = center;
            if(ShowOffsetArrows) {
                float offset = (ShowCrosshair ? ArmPx : SpokeLengthPx) * _overlayScale;
                arrowCenter = center + new float2(offset, -offset);
            }

            // Blue: direction toward the target port. Orange: relative velocity with the line-of-sight part removed.
            if(_hostFrame is PortFrame boresightFrame && _targetFrame is PortFrame targetFrame) {
                Camera camera = viewport.GetCamera();
                double3 toTarget = targetFrame.Position - boresightFrame.Position;
                // Screen-plane components of the offset (the boresight is the view axis, so these are transverse).
                float2 transverse = ScreenComponents(camera, toTarget);
                float transverseM = transverse.Length();
                if(ShowTransverseArrow && transverseM > 0f) {
                    float length = maxArrow * MathF.Min(1f, transverseM / ArrowFullScaleDistanceM);
                    DrawCenterArrow(drawList, arrowCenter, transverse / transverseM, length, transverseColor);
                }

                double distance = toTarget.Length();
                if(ShowVelocityArrow && _relVelocityEcl is double3 relVel && distance > 1e-6) {
                    double3 lineOfSight = toTarget * (1.0 / distance);
                    double3 transverseVel = relVel - lineOfSight * double3.Dot(relVel, lineOfSight);
                    DrawVelocityComponentArrows(drawList, arrowCenter, ScreenComponents(camera, transverseVel), velocityColor);
                }
            }

            // Dots mark thrusters firing on each transverse axis (command direction). Each stays lit for
            // DotHoldSeconds after its thruster last fired, since burns are too short to see otherwise.
            double now = Environment.TickCount64 / 1000.0;
            ThrusterMapFlags flags = vehicle.GetThrusterFlags();
            float2[] dotPositions = { right, left, top, bottom };
            for(int i = 0; i < DotFlags.Length; i++) {
                if((flags & DotFlags[i]) != 0) {
                    _dotLastFiredSec[i] = now;
                }
                if(now - _dotLastFiredSec[i] < DotHoldSeconds) {
                    // Pairs are (0,1) right/left and (2,3) top/bottom, so i ^ 1 is the opposite side.
                    int pos = ReverseThrusterDots ? i ^ 1 : i;
                    ImDrawListExtensions.AddCircleFilled(drawList, dotPositions[pos], dotRadius, dotColor, 0);
                }
            }
        }

        // Draws a stemless V on the window edge, pointing toward a target that lies outside the viewport.
        private static void DrawOffscreenTargetArrow(ImDrawListPtr drawList, float2 origin, float2 size, float2 targetRel, uint color, float thickness, float overlayScale) {
            float2 half = size * 0.5f;
            float2 d = targetRel - half;
            float len = MathF.Sqrt(d.X * d.X + d.Y * d.Y);
            if(!(len > 0f)) {
                return;
            }
            float2 dir = d * (1f / len);

            // Pin the tip to the window edge, inset so the whole V stays inside.
            float margin = 20f * overlayScale;
            float tx = MathF.Abs(dir.X) > 1e-6f ? (half.X - margin) / MathF.Abs(dir.X) : float.MaxValue;
            float ty = MathF.Abs(dir.Y) > 1e-6f ? (half.Y - margin) / MathF.Abs(dir.Y) : float.MaxValue;
            float t = MathF.Max(0f, MathF.Min(tx, ty));
            float2 tip = half + dir * t;

            // Two arms trailing back from the tip, 25 degrees either side of the reverse direction.
            float2 back = dir * -1f;
            float armLen = 28f * overlayScale;
            float angle = 25f * MathF.PI / 180f;
            for(int s = -1; s <= 1; s += 2) {
                float c = MathF.Cos(angle);
                float sn = MathF.Sin(angle) * s;
                float2 rot = new float2(back.X * c - back.Y * sn, back.X * sn + back.Y * c);
                ImDrawListExtensions.AddLine(drawList, origin + tip, origin + tip + rot * armLen, color, thickness);
            }
        }

        private static bool IsInsideViewport(float2 p, float2 size) {
            return p.X >= 0f && p.X <= size.X && p.Y >= 0f && p.Y <= size.Y;
        }

        // DOCK section: on/off, target dropdown, FOV buttons, and arrow toggles.
        internal static void DrawDockSection(Vehicle vehicle) {
            if(Helpers.DrawCustomButton("Docking Cam", Enabled, id: "dockCamToggle")) {
                Enabled = !Enabled;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Toggle the custom docking camera viewport.");

            ConsoleWidgets.RegionHeader("Host docking port");
            List<DockingPort> ownPorts = GetDockingPorts(vehicle);
            DockingPort? host = FindHostPort(vehicle);
            if(ownPorts.Count == 0) {
                ImGui.TextDisabled("No docking ports on this vehicle.");
            }
            else if(ImGui.BeginCombo("##dockHost", host != null ? host.Connector.Id : "Select a port")) {
                foreach(DockingPort port in ownPorts) {
                    // Same as "Control From Here" on the port's context menu.
                    if(ImGui.Selectable(port.Connector.Id, port == host)) {
                        InputEvents.ChangeControlPartBuffer.Add(new InputEvents.ChangeControlPartData {
                            Vehicle = vehicle,
                            ControlPart = port.Parent.FullPart,
                            ControlConnector = port.Connector
                        });
                    }
                }
                ImGui.EndCombo();
            }
            ImGui.NewLine();
            ConsoleWidgets.Rule();

            ConsoleWidgets.RegionHeader("Target docking port");
            if(ImGui.BeginCombo("##dockTarget", CurrentTargetLabel(vehicle))) {
                if(ImGui.Selectable("None", vehicle.TargetPart == null)) {
                    InputEvents.ChangeTargetBuffer.Add(new InputEvents.ChangeTargetData { Vehicle = vehicle, Target = null });
                }
                foreach(TargetOption option in GetTargetOptions(vehicle)) {
                    Part part = option.Port.Parent.FullPart;
                    if(ImGui.Selectable(PortLabel(option.Vehicle, option.Port), vehicle.TargetPart == part)) {
                        InputEvents.ChangeTargetBuffer.Add(new InputEvents.ChangeTargetData { Vehicle = vehicle, Target = option.Vehicle, TargetPart = part });
                    }
                }
                ImGui.EndCombo();
            }
            ImGui.NewLine();
            ConsoleWidgets.Rule();

            if(Helpers.DrawCustomButton("Transverse arrow", ShowTransverseArrow, id: "dockTransverseArrow")) {
                ShowTransverseArrow = !ShowTransverseArrow;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Blue arrow: direction toward the target port, transverse to the boresight. Longer when the target is farther off-axis.");
            if(Helpers.DrawCustomButton("Velocity arrow", ShowVelocityArrow, id: "dockVelocityArrow")) {
                ShowVelocityArrow = !ShowVelocityArrow;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Orange arrows: relative velocity to the target, as up/down and left/right components. Longer when faster; none when still.");
            if(Helpers.DrawCustomButton("Rotation bars", ShowRotationBars, id: "dockRotBars")) {
                ShowRotationBars = !ShowRotationBars;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Left and bottom lines: rotation of the target port about the host port's Y and Z axes, from 0 at the center, on a linear scale to ±20 deg.");
            if(Helpers.DrawCustomButton("Reverse dots", ReverseThrusterDots, id: "dockReverseDots")) {
                ReverseThrusterDots = !ReverseThrusterDots;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Swap the sides of the thruster dots: a dot appears opposite the thruster direction it was drawn at before.");
            if(Helpers.DrawCustomButton("Offset Arrows", ShowOffsetArrows, id: "dockOffsetArrows")) {
                ShowOffsetArrows = !ShowOffsetArrows;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Start the blue and orange arrows up and right of the center, by the crosshair or Y arm length, instead of from the center.");

            // Crosshair and Y shape are mutually exclusive; one is always selected.
            if(Helpers.DrawCustomButton("Crosshair", ShowCrosshair, id: "dockCrosshair")) {
                ShowCrosshair = true;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Show the center crosshair. Replaces the Y shape.");
            ImGui.SameLine();
            if(Helpers.DrawCustomButton("Rotation Indicator Y", ShowYShape, id: "dockYShape")) {
                ShowYShape = true;
            }
            if(ImGui.IsItemHovered()) ImGui.SetTooltip("Y shape: male prongs of your port and female segments of the target port, at 0/120/240 degrees from the port's +Y axis.\n"
                + "Spokes are white while misaligned. Direction aligned: the two port boresights face each other within 2.5 deg.\n"
                + "Then spokes are red or green: rot. aligned when the boresight twist is within 2.5 deg of a 0/120/240 deg mating position, shown in degrees.\n"
                + "Replaces the crosshair.");
            ConsoleWidgets.Rule();

            if(ImGui.ArrowButton("##dockSettingsArrow", ShowDockSettings ? ImGuiDir.Down : ImGuiDir.Right)) {
                ShowDockSettings = !ShowDockSettings;
            }
            ImGui.SameLine();
            ImGui.Text("Settings");

            if(ShowDockSettings) {
                ConsoleWidgets.RegionHeader("Field of view");
                for(int i = 0; i < ZoomFovDegrees.Length; i++) {
                    if(i > 0) ImGui.SameLine();
                    if(Helpers.DrawCustomButton($"{ZoomFovDegrees[i]:0}", ZoomIndex == i, id: $"dockFov{i}")) {
                        ZoomIndex = i;
                    }
                }
                ConsoleWidgets.Rule();

                ConsoleWidgets.RegionHeader("Window size");
                if(ImGui.BeginCombo("##dockSize", $"{SizeScales[SizeIndex]:0.##}x")) {
                    for(int i = 0; i < SizeScales.Length; i++) {
                        if(ImGui.Selectable($"{SizeScales[i]:0.##}x", SizeIndex == i)) {
                            SizeIndex = i;
                            SetDockWindowSide(ScaledSide(SizeScales[i]));
                        }
                    }
                    ImGui.EndCombo();
                }
                if(ImGui.IsItemHovered()) ImGui.SetTooltip("Docking cam window size. Dragging an edge also resizes it, and the window stays square.");
                ConsoleWidgets.Rule();

                ConsoleWidgets.RegionHeader("UI scale");
                if(ImGui.BeginCombo("##dockUiScale", $"{UiScales[UiScaleIndex]:0.##}x")) {
                    for(int i = 0; i < UiScales.Length; i++) {
                        if(ImGui.Selectable($"{UiScales[i]:0.##}x", UiScaleIndex == i)) {
                            UiScaleIndex = i;
                        }
                    }
                    ImGui.EndCombo();
                }
                if(ImGui.IsItemHovered()) ImGui.SetTooltip("Size of the drawn crosshair, arrows and dots, independent of the window size.");
                ConsoleWidgets.Rule();

                ConsoleWidgets.RegionHeader("Line thickness");
                ImGui.SetNextItemWidth(ImGui.GetContentRegionAvail().X);
                ImGui.SliderFloat("##dockThickness", ref ThicknessPx, 0.1f, 4f, "%.1f px");
                if(ImGui.IsItemHovered()) ImGui.SetTooltip("Thickness of the crosshair, arrows and spokes.");
                ConsoleWidgets.Rule();

                ConsoleWidgets.RegionHeader("Thruster dot hold time");
                ImGui.SetNextItemWidth(ImGui.GetContentRegionAvail().X);
                ImGui.SliderFloat("##dockDotHold", ref DotHoldSeconds, 0.05f, 0.7f, "%.2f s");
                if(ImGui.IsItemHovered()) ImGui.SetTooltip("How long a thruster dot stays visible after its thruster last fired.");
                ConsoleWidgets.Rule();

                ConsoleWidgets.RegionHeader("Colors");
                ImGui.ColorEdit3("Crosshair", ref CrosshairColor, ImGuiColorEditFlags.NoInputs);
                ImGui.ColorEdit3("Direction arrow", ref TransverseArrowColor, ImGuiColorEditFlags.NoInputs);
                ImGui.ColorEdit3("Velocity arrows", ref VelocityArrowColor, ImGuiColorEditFlags.NoInputs);
                ImGui.ColorEdit3("Thruster dots", ref ThrusterDotColor, ImGuiColorEditFlags.NoInputs);
            }
        }

        private readonly record struct TargetOption(Vehicle Vehicle, DockingPort Port);

        // Docking ports on nearby vehicles that can be targeted, within range. Same rules as the stock target menu.
        private static List<TargetOption> GetTargetOptions(Vehicle vehicle) {
            var options = new List<TargetOption>();
            double3 ownEcl = vehicle.GetPositionEcl();
            foreach(Vehicle other in vehicle.NearbyVehicles) {
                if(other == vehicle) continue;
                foreach(DockingPort port in other.Parts.DockingPorts.Modules) {
                    if(port.Docked) continue;
                    if((GetPortEcl(other, port) - ownEcl).Length() > TargetRangeM) continue;
                    options.Add(new TargetOption(other, port));
                }
            }
            return options;
        }

        private static string CurrentTargetLabel(Vehicle vehicle) {
            Part? targetPart = vehicle.TargetPart;
            Vehicle? targetVehicle = targetPart?.Tree?.OwningVehicle;
            if(targetPart == null || targetVehicle == null) return "None";
            Span<DockingPort> ports = targetPart.SubtreeModules.Get<DockingPort>();
            return ports.Length > 0 ? PortLabel(targetVehicle, ports[0]) : targetVehicle.Id;
        }

        private static string PortLabel(Vehicle vehicle, DockingPort port) => $"{vehicle.Id} / {port.Connector.Id}";

        // Our velocity relative to the target vehicle, or null when there is no target.
        private static double3? GetRelativeVelocityEcl(Vehicle vehicle) {
            Vehicle? targetVehicle = vehicle.TargetPart?.Tree?.OwningVehicle;
            return targetVehicle == null ? null : vehicle.GetVelocityEcl() - targetVehicle.GetVelocityEcl();
        }

        // A world vector's components along the camera right and up axes, in screen space (Y grows downward).
        private static float2 ScreenComponents(Camera camera, double3 v) {
            return new float2((float)double3.Dot(v, camera.GetRightEcl()), -(float)double3.Dot(v, camera.GetUpEcl()));
        }

        // Up/down and left/right arrows, each with length scaled by its own component's magnitude.
        private static void DrawVelocityComponentArrows(ImDrawListPtr drawList, float2 center, float2 components, uint color) {
            if(MathF.Abs(components.X) > 0f) {
                float length = VelocityArrowLength(MathF.Abs(components.X));
                DrawCenterArrow(drawList, center, new float2(MathF.Sign(components.X), 0f), length, color);
            }
            if(MathF.Abs(components.Y) > 0f) {
                float length = VelocityArrowLength(MathF.Abs(components.Y));
                DrawCenterArrow(drawList, center, new float2(0f, MathF.Sign(components.Y)), length, color);
            }
        }

        private static float VelocityArrowLength(float speedMps) => _overlayScale * MaxArrowPx * MathF.Min(1f, speedMps / ArrowFullScaleSpeedMps);

        // Rotation of the target connector away from the mated pose about the host's Y and Z axes, in degrees.
        // Small-angle swing decomposition of the residual rotation; the boresight twist is not included.
        private static (double yDeg, double zDeg) GetSwingDegrees(PortFrame host, PortFrame target) {
            doubleQuat residual = (target.Rotation * GetMatedRotation(host).Inverse()).NormalizeOrIdentity();
            double3 vec = new double3(residual.X, residual.Y, residual.Z);
            if(residual.W < 0.0) {
                vec = vec * -1.0;
            }
            double yDeg = 2.0 * Math.Asin(Math.Clamp(double3.Dot(vec, host.YAxis), -1.0, 1.0)) * 180.0 / Math.PI;
            double zDeg = 2.0 * Math.Asin(Math.Clamp(double3.Dot(vec, host.ZAxis), -1.0, 1.0)) * 180.0 / Math.PI;
            return (yDeg, zDeg);
        }

        // Linear scale: the line reaches the end at RotBarFullScaleDeg, so the bars are proportional to the angle.
        private static float RotBarRatio(double deg) {
            return (float)Math.Clamp(deg / RotBarFullScaleDeg, -1.0, 1.0);
        }

        // A line starts at the center (0) and runs toward the value: up on the left bar, right on the bottom bar.
        private static void DrawRotationBars(ImDrawListPtr drawList, float2 origin, float2 size, double yDeg, double zDeg) {
            uint barColor = ToU32(new float3(1f, 1f, 1f));
            byte4 white = new byte4(255, 255, 255, 255);
            float s = _overlayScale;
            float halfLength = RotBarHalfLengthPx * s;
            float thickness = ThicknessPx * s;

            float leftX = origin.X + RotBarInsetPx * s;
            float centerY = origin.Y + size.Y * 0.5f;
            float bottomY = origin.Y + size.Y - RotBarInsetPx * s;
            float centerX = origin.X + size.X * 0.5f;

            float yRatio = RotBarRatio(yDeg);
            float zRatio = RotBarRatio(zDeg);

            ImDrawListExtensions.AddLine(drawList, new float2(leftX, centerY), new float2(leftX, centerY - yRatio * halfLength), barColor, thickness);
            ImDrawListExtensions.AddLine(drawList, new float2(centerX, bottomY), new float2(centerX + zRatio * halfLength, bottomY), barColor, thickness);

            // Degree labels: right of the left bar (vertically centered on it) and above the bottom bar (horizontally centered).
            string yText = $"{yDeg:+0.0;-0.0;0.0} deg";
            string zText = $"{zDeg:+0.0;-0.0;0.0} deg";
            float2 yTextSize = ImGui.CalcTextSize(yText);
            float2 zTextSize = ImGui.CalcTextSize(zText);
            ImGuiHelper.DrawTextOnScreen(drawList, new float2(leftX + 8f * s, centerY - yTextSize.Y * 0.5f), yText, white);
            ImGuiHelper.DrawTextOnScreen(drawList, new float2(centerX - zTextSize.X * 0.5f, bottomY - zTextSize.Y - 8f * s), zText, white);
        }

        private static void DrawCenterArrow(ImDrawListPtr drawList, float2 center, float2 dir, float length, uint color) {
            float2 tip = center + dir * length;
            ImDrawListExtensions.AddLine(drawList, center, tip, color, _overlayScale * ThicknessPx);
            DrawArrowHead(drawList, tip, dir, color);
        }

        private static void ConfigureViewport(IGameViewport viewport) {
            viewport.SetVisible(true);
            // Stays resizable so the user can drag the window edge; the window itself is sized in KeepWindowSquare.
            viewport.SetResizeAllowed(true);
            viewport.SetCameraMode(CameraMode.Fixed);
            viewport.SetName(ViewportName);
            _initialSizeSet = false;
        }

        private static int ScaledSide(float scale) => (int)MathF.Round(ViewportSize.X * scale);

        // The viewport's size follows the ImGui window's content region, so the window itself is resized.
        // RequestResize is not used: the content-size settle would overwrite it.
        private static bool TryGetDockWindow(out ImGuiWindowPtr window) {
            window = ImGui.Internal.FindWindowByName(ViewportName);
            return !window.IsNull() && window.WasActive;
        }

        private static float2 ContentRegionSize(ImGuiWindowPtr window) =>
            window.ContentRegionRect.Max - window.ContentRegionRect.Min;

        // Sets the window so its content region is side x side. The window chrome (title bar, padding, borders) is added back.
        private static void SetDockWindowSide(int side) {
            if(!TryGetDockWindow(out ImGuiWindowPtr window)) {
                return;
            }
            float2 chrome = window.Size - ContentRegionSize(window);
            ImGui.SetWindowSize(ViewportName, new float2(side, side) + chrome, ImGuiCond.Always);
        }

        // Keeps the window square. A manual edge drag changes one axis, so the larger of the two is used for both.
        // The size dropdown then follows to the nearest preset.
        private static void KeepWindowSquare() {
            if(!TryGetDockWindow(out ImGuiWindowPtr window)) {
                return;
            }
            if(!_initialSizeSet) {
                SetDockWindowSide(ScaledSide(SizeScales[SizeIndex]));
                _initialSizeSet = true;
                return;
            }

            float2 content = ContentRegionSize(window);
            if(MathF.Abs(content.X - content.Y) < 1f) {
                return;
            }

            float side = MathF.Max(content.X, content.Y);
            SetDockWindowSide((int)MathF.Round(side));

            float scale = side / ViewportSize.X;
            int nearest = 0;
            for(int i = 1; i < SizeScales.Length; i++) {
                if(MathF.Abs(SizeScales[i] - scale) < MathF.Abs(SizeScales[nearest] - scale)) {
                    nearest = i;
                }
            }
            SizeIndex = nearest;
        }

        private static uint ToU32(float3 rgb) => ImGui.ColorConvertFloat4ToU32(new float4(rgb.X, rgb.Y, rgb.Z, 1f));

        private static void ReleaseViewport() {
            if(ViewportRegistry.TryGetOwned(Owner, out IGameViewport? viewport)) {
                viewport.FixedController.DockingConnector = null;
                ViewportRegistry.ReleaseSecondaryViewport(Owner);
            }
            _hostFrame = null;
            _targetFrame = null;
            _relVelocityEcl = null;
        }

        private static void DrawArrowHead(ImDrawListPtr drawList, float2 tip, float2 dir, uint color) {
            // Two short lines swept back from the tip by +/-30 degrees.
            const float cos30 = 0.8660254f;
            const float sin30 = 0.5f;
            float2 back = -dir * (_overlayScale * ArrowHeadPx * 0.5f);
            float2 a = new float2(back.X * cos30 - back.Y * sin30, back.X * sin30 + back.Y * cos30);
            float2 b = new float2(back.X * cos30 + back.Y * sin30, -back.X * sin30 + back.Y * cos30);
            float thickness = _overlayScale * ThicknessPx;
            ImDrawListExtensions.AddLine(drawList, tip, tip + a, color, thickness);
            ImDrawListExtensions.AddLine(drawList, tip, tip + b, color, thickness);
        }

        // Every docking port on the vehicle. Scans each part's own modules, since the root's SubtreeModules
        // is not guaranteed to include ports on child parts.
        private static List<DockingPort> GetDockingPorts(Vehicle vehicle) {
            var ports = new List<DockingPort>();
            foreach(Part part in vehicle.Parts.Parts) {
                foreach(DockingPort port in part.Modules.Get<DockingPort>()) {
                    ports.Add(port);
                }
            }
            return ports;
        }

        // A port's position and its X and Y axes in ECL. The axes come from the connector's own orientation,
        // composed the same way as the stock DockingPort overlay, because a connector is not necessarily aligned with its vehicle.
        // X is the connector boresight (the camera looks down it), Y is screen right, and -Z is screen up.
        private readonly record struct PortFrame(double3 Position, double3 XAxis, double3 YAxis, double3 ZAxis, doubleQuat Rotation);

        private static PortFrame GetPortFrame(Vehicle vehicle, DockingPort port) {
            doubleQuat rotation = port.Connector.Asmb2VehicleAsmb.Concatenate(vehicle.Asmb2Cce);
            return new PortFrame(
                GetPortEcl(vehicle, port),
                new double3(1.0, 0.0, 0.0).Transform(rotation),
                new double3(0.0, 1.0, 0.0).Transform(rotation),
                new double3(0.0, 0.0, 1.0).Transform(rotation),
                rotation);
        }

        // Mated pose from VehicleEditor.ComputeMatedConnectorRotation (internal, so reproduced here).
        private static doubleQuat GetMatedRotation(PortFrame host) {
            double3 hostZ = host.ZAxis;
            return (doubleQuat.CreateFromAxisAngle(hostZ, Math.PI) * host.Rotation).NormalizeOrIdentity();
        }

        // Directional alignment: the two boresights (connector X) should face each other within DirectionToleranceDeg.
        private static bool IsDirectionAligned(PortFrame host, PortFrame target) {
            double cosLimit = Math.Cos((180.0 - DirectionToleranceDeg) * Math.PI / 180.0);
            return double3.Dot(host.XAxis, target.XAxis) <= cosLimit;
        }

        // Twist of the target about the boresight relative to the mated pose, wrapped to (-60, 60].
        // The valid rotations repeat every 120 degrees, so the wrap measures the offset from the nearest one.
        private static double GetBoresightTwistDeg(PortFrame host, PortFrame target) {
            doubleQuat residual = (target.Rotation * GetMatedRotation(host).Inverse()).NormalizeOrIdentity();
            doubleQuat twist = residual.GetTwistAboutAxis(host.XAxis);
            double deg = 2.0 * Math.Atan2(double3.Dot(new double3(twist.X, twist.Y, twist.Z), host.XAxis), twist.W) * 180.0 / Math.PI;
            deg = ((deg % 120.0) + 120.0) % 120.0;
            return deg > 60.0 ? deg - 120.0 : deg;
        }

        // Target port: the first docking port on the target part's subtree.
        private static PortFrame? GetTargetPortFrame(Vehicle vehicle) {
            Part? targetPart = vehicle.TargetPart;
            if(targetPart == null) {
                return null;
            }
            Vehicle? targetVehicle = targetPart.Tree?.OwningVehicle;
            if(targetVehicle == null) {
                return null;
            }
            Span<DockingPort> ports = targetPart.SubtreeModules.Get<DockingPort>();
            return ports.Length > 0 ? GetPortFrame(targetVehicle, ports[0]) : null;
        }

        // Three spokes from basePx, 120 degrees apart, in the connector face (the plane normal to X).
        // Spoke angle is measured from the spoke frame's up (-Z) toward its right (+Y).
        // Each direction is projected onto the reference frame's screen basis (right = Y, up = -Z); spokes with no screen component are skipped.
        // The 0 degree spoke's outer 25% is also drawn in white on top of the spoke.
        private static void DrawPortSpokes(ImDrawListPtr drawList, float2 basePx, PortFrame spokeFrame, PortFrame referenceFrame, float startDeg, uint color, float length, float thickness) {
            uint white = ToU32(new float3(1f, 1f, 1f));
            for(int i = 0; i < 3; i++) {
                double rad = (startDeg + 120f * i) * Math.PI / 180.0;
                double3 dir = spokeFrame.YAxis * Math.Sin(rad) - spokeFrame.ZAxis * Math.Cos(rad);
                // Screen y grows downward, so up (-Z) is negated.
                float2 screen = new float2((float)double3.Dot(dir, referenceFrame.YAxis), (float)double3.Dot(dir, referenceFrame.ZAxis));
                float screenLength = screen.Length();
                if(screenLength < 0.05f) {
                    continue;
                }
                float2 tip = basePx + screen * (length / screenLength);
                ImDrawListExtensions.AddLine(drawList, basePx, tip, color, thickness);
                if(i == 0) {
                    float2 tipStart = basePx + screen * (0.75f * length / screenLength);
                    ImDrawListExtensions.AddLine(drawList, tipStart, tip, white, thickness);
                }
            }
        }

        // Target crosshair and Y scale: full size up close, linearly down to TargetMinScale at TargetScaleFarM and beyond.
        private static float TargetScaleFor(PortFrame host, PortFrame target) {
            double distance = (target.Position - host.Position).Length();
            return (float)(1.0 - (1.0 - TargetMinScale) * Math.Clamp(distance / TargetScaleFarM, 0.0, 1.0));
        }


        // The host port is the one the vehicle is commanding from (Vehicle.ControlConnector), or null if none is set.
        private static DockingPort? FindHostPort(Vehicle vehicle) {
            Part.Connector? control = vehicle.ControlConnector;
            if(control == null) {
                return null;
            }
            foreach(DockingPort port in GetDockingPorts(vehicle)) {
                if(port.Connector == control) {
                    return port;
                }
            }
            return null;
        }

        private static bool IsUsableConnector(DockingPort port) {
            Part.Connector connector = port.Connector;
            double3 p = connector.PositionVehicleAsmb;
            return double.IsFinite(p.X) && double.IsFinite(p.Y) && double.IsFinite(p.Z) && !connector.Asmb2VehicleAsmb.IsNaN();
        }

        private static double3 GetPortEcl(Vehicle vehicle, DockingPort port) {
            return vehicle.GetPositionEcl() + (port.Connector.PositionVehicleAsmb - vehicle.CenterOfMassAsmb).Transform(vehicle.GetBodyFixed2Ecl());
        }
    }
}
