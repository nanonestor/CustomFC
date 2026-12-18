// Draws overlays on the navball: the rim arrow for a surface azimuth and the inclination helper
// line. The star-style glyph helpers (marker, label, center indicator) are kept for future custom glyphs.

using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace CustomFC {
    internal static class CustomFCNavballDraw {
    // Warm amber fill; distinct from every built-in marker color and reads as a star.
    private static readonly float3 FillColor = new float3(1f, 0.78f, 0.25f);
    // Same near-black outline as the built-in markers (MARKER_COL_OUTLINE in NavballMarkers.glsl).
    private static readonly float3 OutlineColor = new float3(0.05f, 0.05f, 0.05f);

    // Constants mirrored from Content/Core/Shaders/Common/NavballMarkers.glsl.
    private const float MarkerSizeFrac = 0.22f;
    private const int InclinationLineSegments = 96;
    private const float InclinationLineThicknessPx = 1.5f;
    private const float MarkerBorderPx = 1.2f;
    private const float MarkerRim = 0.948683298f; // sqrt(0.9)
    private const float MarkerRimMargin = MarkerSizeFrac * 0.25f;
    private const float MarkerMaxReachUv = 0.17f;
    private const float MarkerStrokeFrac = 0.09f; // MARKER_THK
    private const float MarkerDotFrac = 0.05f;    // MARKER_DOT_FRAC

    // The rim arrow overlaps the marker glyph by this many degrees of off-axis angle, so the arrow
    // is already visible while the marker is still fading in near the rim. The navball projects the
    // off-axis angle onto the ball as sin(theta), so the threshold is sin(theta_rim - overlap).
    private const float ArrowOverlapDegrees = 22f;
    private static readonly float ArrowOverlapStartLen = MathF.Sin(
        (MathF.Asin(MarkerRim) - ArrowOverlapDegrees * MathF.PI / 180f));

    // The glyph renders 30% smaller than the stock marker size, border thickness included.
    private const float GlyphScale = 0.7f;
    private const float GlyphBorderPx = MarkerBorderPx * GlyphScale;

    // T-shaped center indicator geometry from GaugeNavball.frag; it is drawn after the markers
    // there, so it occludes them (CROSS_LENGTH, CROSS_THICKNESS, BORDER_PX).
    private const float CenterIndicatorLength = 0.3f;
    private const float CenterIndicatorThickness = 0.02f;
    private const float CenterIndicatorBorderPx = 1.0f;

    // Star glyph proportions in units of glyph size s (the glsl glyphs reach up to ~0.64*s
    // from their center, e.g. the prograde ring plus prongs).
    private const float StarOuterRadiusFrac = 0.62f;
    private const float StarInnerRadiusFrac = 0.25f;
    private const int StarVertexCount = 10;
    private const float LabelGapPx = 3f;
    private static readonly float4 LabelColor = new float4(1f, 0.78f, 0.25f, 1f);

    // Same body-to-screen permutation as NavBallRenderer.Body2Screen.
    private static readonly double4x4 Body2Screen = new double4x4(
        0.0, 0.0, 1.0, 0.0,
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0);

    // Rim arrow for a surface azimuth. The heading is a horizon direction, so it is drawn as an
    // off-screen-style arrow on the rim, whether or not it falls on the near side of the ball.
    public static void DrawAzimuthMarker(Vehicle vehicle, double azimuthDeg) {
        if(!IsNavballBallOnScreen(out float2 ballCenter, out float ballExtends, out _))
            return;

        if(!AzimuthSolver.TrySurfaceDirectionCci(vehicle, azimuthDeg, out double3 dirCci))
            return;

        doubleQuat cci2Ctrl = vehicle.GetHelm2Cci().Inverse();
        double3 dirScreen = dirCci.Transform(cci2Ctrl).Transform(Body2Screen).NormalizeOrZero();
        if(IsNearZero(dirScreen))
            return;

        DrawOffscreenArrow(ImGui.GetForegroundDrawList(), ballCenter, ballExtends, float3.Pack(dirScreen));
    }

    // Helper line for an inclination target, shown in orbit-type navball frames where a rim arrow
    // is not meaningful. Any prograde direction whose horizontal part lies along the target heading
    // gives that inclination, so the locus is the vertical great circle through zenith and that
    // heading. Only the near-side part of the circle is drawn.
    public static void DrawInclinationLine(Vehicle vehicle, double3 inertialDirection) {
        if(!IsNavballBallOnScreen(out float2 ballCenter, out float ballExtends, out _))
            return;

        double3 up = vehicle.GetPositionCci().NormalizeOrZero();
        doubleQuat cci2Ctrl = vehicle.GetHelm2Cci().Inverse();
        ImDrawListPtr drawList = ImGui.GetForegroundDrawList();
        uint color = ToColor(CustomFC._arrowLineColor.XYZ, CustomFC._arrowLineColor.W);

        float2? previous = null;
        for(int i = 0; i <= InclinationLineSegments; i++) {
            double elevation = (i / (double)InclinationLineSegments - 0.5) * Math.PI;
            double3 point = inertialDirection * Math.Cos(elevation) + up * Math.Sin(elevation);
            double3 screen = point.Transform(cci2Ctrl).Transform(Body2Screen);
            if(screen.Z <= 0.0) {
                previous = null;
                continue;
            }

            float2 current = ballCenter + new float2((float)screen.X, (float)screen.Y) * ballExtends;
            if(previous is { } start)
                ImDrawListExtensions.AddLine(drawList, start, current, color, InclinationLineThicknessPx);
            previous = current;
        }
    }

    private static bool TryGetMarkerScreenDirection(Vehicle vehicle, double3 dirEcl, out float3 screenDirection) {
        screenDirection = default;

        dirEcl = dirEcl.NormalizeOrZero();
        if(IsNearZero(dirEcl))
            return false;

        // Ecliptic (CCE) directions are converted through the parent body's CCE->CCI rotation, then
        // into the navball's control frame.
        doubleQuat cce2Cci = vehicle.Parent.GetCce2Cci();
        double3 dirCci = dirEcl.Transform(cce2Cci);

        doubleQuat cci2Ctrl = vehicle.GetHelm2Cci().Inverse();
        double3 dirScreen = dirCci.Transform(cci2Ctrl).Transform(Body2Screen).NormalizeOrZero();
        if(IsNearZero(dirScreen))
            return false;

        screenDirection = float3.Pack(dirScreen);
        return true;
    }

    // The marker is only valid while the game is actually painting the navball ball, which is
    // the same set of conditions that gate the built-in markers:
    //  - RenderGame + CanvasesRender (Program.Render): not the editor, DrawUI on, a controlled
    //    vehicle exists; canvases with no controlled vehicle render nothing at all.
    //  - GaugeCanvas.OnDrawUi: the canvas window is only submitted (and its ball draw callback
    //    only executes) when the canvas is enabled, context-visible, and the vehicle is active
    //    (canvas windows are regular ImGui windows, so an inactive vehicle leaves an empty frame).
    //  - the canvas window must not be fully clipped off-screen.
    private static bool IsNavballBallOnScreen(out float2 ballCenter, out float ballExtends, out GaugeCanvas navballCanvasOut) {
        ballCenter = default;
        ballExtends = 0f;
        navballCanvasOut = null!;

        if(Program.EditorFlag || !Program.DrawUI || Program.ControlledVehicle == null ||
           !Program.IsControlledVehicleActive)
            return false;

        GaugeCanvas? navballCanvas = null;
        foreach(GaugeCanvas canvas in GaugeCanvas.AllCanvases) {
            if(canvas.Id == "Navball") {
                navballCanvas = canvas;
                break;
            }
        }

        if(navballCanvas == null || !navballCanvas.Enabled || !navballCanvas.IsContextVisible())
            return false;

        foreach(GaugeComponent component in navballCanvas.Components) {
            if(component.Name != "Ball" || component.Canvas == null)
                continue;

            CanvasRect rect = new CanvasRect(component);
            if(rect.Size.X <= 0f || rect.Size.Y <= 0f)
                return false;

            ballCenter = rect.TopLeft + rect.Size * 0.5f;
            ballExtends = rect.Size.X * 0.5f;

            // When the canvas window is entirely off-screen ImGui skips it, so the ball (and
            // therefore this marker) is not drawn.
            ImGuiViewportPtr viewport = ImGui.GetMainViewport();
            float2 min = viewport.Pos;
            float2 max = viewport.Pos + viewport.Size;
            if(ballCenter.X + ballExtends < min.X || ballCenter.X - ballExtends > max.X ||
               ballCenter.Y + ballExtends < min.Y || ballCenter.Y - ballExtends > max.Y)
                return false;

            navballCanvasOut = navballCanvas;
            return true;
        }

        return false;
    }

    // Overlays draw to the foreground list, so they sit above the navball gauge and would also sit
    // above any other gauge canvas layered over that spot. This checks the marker against the
    // other gauge canvases' screen rects.
    private static bool IsMarkerCovered(float2 markerCenter, GaugeCanvas navballCanvas) {
        foreach(GaugeCanvas canvas in GaugeCanvas.AllCanvases) {
            if(ReferenceEquals(canvas, navballCanvas) || !canvas.Enabled || !canvas.IsContextVisible())
                continue;

            if(PointInRect(markerCenter, canvas.GetPixelsMin(), canvas.GetPixelsSize()))
                return true;
        }

        return false;
    }

    private static bool PointInRect(float2 point, float2 rectMin, float2 rectSize) {
        return rectSize.X > 0f && rectSize.Y > 0f &&
               point.X >= rectMin.X && point.X <= rectMin.X + rectSize.X &&
               point.Y >= rectMin.Y && point.Y <= rectMin.Y + rectSize.Y;
    }

    // Direction vectors below this length are treated as zero (double3 epsilon).
    private static bool IsNearZero(double3 v) => v.Length() <= 1e-12;

    // Opacity-scaled ImGui color from a 0..1 float color.
    private static ImColor8 ToColor(float3 color, float opacity) {
        byte r = (byte)(Math.Clamp(color.X, 0f, 1f) * 255f);
        byte g = (byte)(Math.Clamp(color.Y, 0f, 1f) * 255f);
        byte b = (byte)(Math.Clamp(color.Z, 0f, 1f) * 255f);
        byte a = (byte)(Math.Clamp(opacity, 0f, 1f) * 255f);
        return new ImColor8(r, g, b, a);
    }

    // Replicates smoothstep(MARKER_RIM, MARKER_RIM - MARKER_RIM_MARGIN, lenXY + MARKER_MAX_REACH_UV)
    // from the glsl (note the inverted edges: fade is 1 well inside the ball and 0 at the rim).
    private static float RimFade(float lenXY) {
        float x = lenXY + MarkerMaxReachUv;
        float t = Math.Clamp((x - MarkerRim) / -MarkerRimMargin, 0f, 1f);
        return t * t * (3f - 2f * t);
    }

    private static void DrawStarGlyph(ImDrawListPtr drawList, float2 center, float glyphSize, float fade) {
        float outerRadius = glyphSize * StarOuterRadiusFrac;
        float innerRadius = glyphSize * StarInnerRadiusFrac;
        float stroke = glyphSize * MarkerStrokeFrac;

        // Five-pointed star outline with one vertex straight up.
        Span<float2> points = stackalloc float2[StarVertexCount];
        for(int i = 0; i < StarVertexCount; i++) {
            float radius = (i & 1) == 0 ? outerRadius : innerRadius;
            float angle = -MathF.PI * 0.5f + i * (MathF.PI / (StarVertexCount / 2));
            float2 direction = new float2(MathF.Cos(angle), MathF.Sin(angle));

            points[i] = center + direction * radius;
        }

        // Same layering as the glsl markers: a dilated dark outline band underneath,
        // the fill-colored stroke on top of it.
        ImDrawListExtensions.AddPolyline(drawList, points, ToColor(OutlineColor, fade), ImDrawFlags.Closed, stroke + 2f * GlyphBorderPx);
        ImDrawListExtensions.AddPolyline(drawList, points, ToColor(FillColor, fade), ImDrawFlags.Closed, stroke);

        // Small center dot, like the prograde/normal/radial glyphs.
        float dotRadius = glyphSize * MarkerDotFrac;
        ImDrawListExtensions.AddCircleFilled(drawList, center, dotRadius + GlyphBorderPx, ToColor(OutlineColor, fade), 0);
        ImDrawListExtensions.AddCircleFilled(drawList, center, dotRadius, ToColor(FillColor, fade), 0);
    }

    // Draws an arrow on the navball rim pointing toward the off-screen (far-side) marker. The
    // screen-space direction (X right, Y down) of the star tells us which way around the rim the
    // arrow goes and which way it should point.
    private static void DrawOffscreenArrow(ImDrawListPtr drawList, float2 ballCenter, float ballExtends, float3 screenDirection) {
        float dirX = screenDirection.X;
        float dirY = screenDirection.Y;
        float dirLen = MathF.Sqrt(dirX * dirX + dirY * dirY);
        if(dirLen <= 1e-5f)
            return; // directly behind: no unique rim direction to point along

        dirX /= dirLen;
        dirY /= dirLen;

        // Arrow points outward along the rim direction (toward the off-screen marker).
        float2 fwd = new float2(dirX, dirY);
        float2 right = new float2(-dirY, dirX);

        float arrowLength = ballExtends * 0.20f;
        float arrowWidth = ballExtends * 0.13f;

        // Anchor the tip to just inside the ball edge so the whole arrow stays within the navball
        // circle, with the tip touching the rim. Inset by half the outline so the colored point
        // (not the dark outline) lands on the edge.
        float tipRadius = ballExtends * 0.97f - arrowWidth * 0.5f;
        float2 tip = ballCenter + fwd * tipRadius;
        float2 baseCenter = tip - fwd * arrowLength;
        float2 baseLeft = baseCenter + right * (arrowWidth * 0.5f);
        float2 baseRight = baseCenter - right * (arrowWidth * 0.5f);

        uint outline = ToColor(OutlineColor, 1f);
        uint fill = ToColor(CustomFC._arrowLineColor.XYZ, CustomFC._arrowLineColor.W);

        // Dark outline band under the colored fill, matching the marker styling. The outline is
        // grown inward-only so it never extends past the tip (which is the navball edge).
        float outlineGrow = MarkerBorderPx;
        float2 oBaseLeft = baseLeft - fwd * outlineGrow + right * outlineGrow;
        float2 oBaseRight = baseRight - fwd * outlineGrow - right * outlineGrow;
        ImDrawListExtensions.AddTriangleFilled(drawList, tip, oBaseLeft, oBaseRight, outline);
        ImDrawListExtensions.AddTriangleFilled(drawList, tip, baseLeft, baseRight, fill);
    }

    // Small centered label below the glyph, at the game's interface text size, with the same
    // drop shadow the game uses for on-screen text (ImGuiHelper.DrawText).
    private static void DrawMarkerLabel(ImDrawListPtr drawList, float2 center, float glyphSize, float fade, string name) {
        float2 position = center + new float2(0f, glyphSize * StarOuterRadiusFrac + GlyphBorderPx + LabelGapPx);

        byte4 color = byte4.Pack(CustomFC._arrowLineColor, Pack.Float.Normalize).Transparency(fade);
        ImGuiHelper.DrawText(drawList, position, name, color, TextAlignment.Center);
    }

    // The shader draws the white T-shaped center indicator after the markers, so it occludes
    // them. This overlay renders on top of the whole gauge, so the occlusion must be replicated
    // by repainting the T over the marker whenever they overlap.
    private static void DrawCenterIndicatorOverMarker(ImDrawListPtr drawList, float2 markerCenter, float glyphSize, float2 ballCenter, float ballExtends) {
        float halfLen = 0.5f * CenterIndicatorLength * ballExtends;
        float halfThk = 0.5f * CenterIndicatorThickness * ballExtends;
        float border = CenterIndicatorBorderPx;

        float markerRadius = glyphSize * (StarOuterRadiusFrac + 0.5f * MarkerStrokeFrac) + GlyphBorderPx;
        bool overlaps =
            markerCenter.X + markerRadius >= ballCenter.X - halfLen - border &&
            markerCenter.X - markerRadius <= ballCenter.X + halfLen + border &&
            markerCenter.Y + markerRadius >= ballCenter.Y - halfThk - border &&
            markerCenter.Y - markerRadius <= ballCenter.Y + halfLen + border;
        if(!overlaps)
            return;

        ImColor8 indicatorOutline = new ImColor8(0, 0, 0, 255);
        ImColor8 indicatorFill = new ImColor8(255, 255, 255, 255);
        float2 borderVec = new float2(border);

        // Horizontal bar centered on the ball center, vertical stem running downward from it.
        float2 barMin = ballCenter + new float2(-halfLen, -halfThk);
        float2 barMax = ballCenter + new float2(halfLen, halfThk);
        float2 stemMin = ballCenter + new float2(-halfThk, 0f);
        float2 stemMax = ballCenter + new float2(halfThk, halfLen);

        ImDrawListExtensions.AddRectFilled(drawList, barMin - borderVec, barMax + borderVec, indicatorOutline, 0f, ImDrawFlags.None);
        ImDrawListExtensions.AddRectFilled(drawList, stemMin - borderVec, stemMax + borderVec, indicatorOutline, 0f, ImDrawFlags.None);
        ImDrawListExtensions.AddRectFilled(drawList, barMin, barMax, indicatorFill, 0f, ImDrawFlags.None);
        ImDrawListExtensions.AddRectFilled(drawList, stemMin, stemMax, indicatorFill, 0f, ImDrawFlags.None);
    }
    }
}