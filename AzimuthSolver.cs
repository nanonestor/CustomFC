using Brutal.Numerics;
using KSA;

namespace CustomFC;

internal readonly record struct AzimuthSolution(double AzimuthDeg, bool Clamped);

// Surface azimuth is measured from true north, clockwise through east (0-360 degrees).
internal static class AzimuthSolver {
    // Unit CCI direction of the horizontal inertial velocity that yields the requested inclination.
    // The orbit normal is r x v and the vertical part of v is parallel to r, so this heading alone
    // fixes the inclination. The reference pole is the body's spin axis (equatorial) or the ecliptic pole.
    // The inclination magnitude is |s| (0-90, always prograde). The sign selects which of the two
    // headings with that inclination is used: positive heads toward north of east (plane tilted up),
    // negative heads toward south of east (plane tilted down). Both are prograde.
    // Clamped is set when |s| is below the latitude; the single tangent heading (east) is returned.
    public static bool TrySolveInertialDirection(Vehicle vehicle, double inclinationDeg, bool ecliptic, out double3 inertialDirection, out bool clamped) {
        inertialDirection = default;
        clamped = false;
        if(!TryGetLocalBasis(vehicle, out double3 north, out double3 east))
            return false;

        IParentBody parent = vehicle.Parent;
        double3 r = vehicle.GetPositionCci();
        double radius = r.Length();
        double3 pole = ecliptic
            ? double3.UnitZ.Transform(parent.GetCce2Cci())
            : double3.UnitZ.Transform(parent.GetCcf2Cci());

        // For a horizontal inertial heading d, the orbit normal is r x d, so
        // cos(i) = (r x d) . pole / |r| = d . (pole x r) / |r|.
        // With d = cos(A) N + sin(A) E this becomes a cos(A) + b sin(A) = cos(i).
        double3 poleCrossR = double3.Cross(pole, r);
        double a = double3.Dot(north, poleCrossR) / radius;
        double b = double3.Dot(east, poleCrossR) / radius;
        double amplitude = Math.Sqrt(a * a + b * b);
        if(amplitude < 1e-9)
            return false;

        double phi0 = Math.Atan2(b, a);
        // Inclination magnitude |s| gives cos(i) = cos(|s|) >= 0 (prograde). The two roots phi0 +/- acos(ratio)
        // have the same inclination and mirror each other across east; the sign of s picks the side.
        double magnitudeRad = Math.Clamp(Math.Abs(inclinationDeg), 0.0, 90.0) * Math.PI / 180.0;
        double target = Math.Cos(magnitudeRad);
        double ratio = target / amplitude;
        clamped = ratio > 1.0;

        double headingRad;
        if(clamped) {
            headingRad = phi0;
        } else {
            double spread = Math.Acos(ratio);
            double candidateHigh = phi0 + spread;
            double candidateLow = phi0 - spread;
            double northHigh = Math.Cos(candidateHigh);
            double northLow = Math.Cos(candidateLow);
            // Positive: the root heading more toward north. Negative: the root heading more toward south.
            bool pickHigh = inclinationDeg >= 0.0 ? northHigh >= northLow : northHigh < northLow;
            headingRad = pickHigh ? candidateHigh : candidateLow;
        }

        inertialDirection = north * Math.Cos(headingRad) + east * Math.Sin(headingRad);
        return true;
    }

    public static bool TrySolveInclination(Vehicle vehicle, double inclinationDeg, bool ecliptic, out AzimuthSolution solution) {
        solution = default;
        if(!TrySolveInertialDirection(vehicle, inclinationDeg, ecliptic, out double3 inertialDirection, out bool clamped))
            return false;
        if(!TryGetLocalBasis(vehicle, out double3 north, out double3 east))
            return false;

        // The surface heading is the direction of the velocity relative to the rotating ground, so
        // subtract the body rotation at this point.
        IParentBody parent = vehicle.Parent;
        double3 r = vehicle.GetPositionCci();
        double radius = r.Length();
        double circularSpeed = Math.Sqrt(vehicle.Orbit.Mu / radius);
        double3 spin = double3.UnitZ.Transform(parent.GetCcf2Cci()) * parent.GetAngularVelocity();
        double3 surfaceVelocity = inertialDirection * circularSpeed - double3.Cross(spin, r);
        double azimuthRad = Math.Atan2(double3.Dot(surfaceVelocity, east), double3.Dot(surfaceVelocity, north));

        solution = new AzimuthSolution(NormalizeDegrees(azimuthRad * 180.0 / Math.PI), clamped);
        return true;
    }

    // Unit direction, in CCI, of a horizontal surface heading (on the local horizon).
    public static bool TrySurfaceDirectionCci(Vehicle vehicle, double azimuthDeg, out double3 directionCci) {
        directionCci = default;
        if(!TryGetLocalBasis(vehicle, out double3 north, out double3 east))
            return false;

        double rad = azimuthDeg * Math.PI / 180.0;
        directionCci = north * Math.Cos(rad) + east * Math.Sin(rad);
        return true;
    }

    public static double NormalizeDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        return wrapped < 0.0 ? wrapped + 360.0 : wrapped;
    }

    // Local east and north in CCI, matching VehicleReferenceFrameEx.GetEnu2Cci: E = Z x up, N = up x E.
    // Undefined at the poles, where east has no direction.
    private static bool TryGetLocalBasis(Vehicle vehicle, out double3 north, out double3 east) {
        double3 up = vehicle.GetPositionCci().NormalizeOrZero();
        east = double3.Cross(double3.UnitZ, up);
        if(east.LengthSquared() < 1e-12) {
            north = default;
            return false;
        }

        east = east.Normalized();
        north = double3.Cross(up, east);
        return true;
    }
}
