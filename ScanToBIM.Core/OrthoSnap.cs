namespace ScanToBIM.Core;

/// <summary>
/// Corrects small angular DRIFT in a detected wall by snapping its direction to
/// the nearest building axis — a reference angle and its three perpendiculars
/// (ref, ref+90, ref+180, ref+270) — when the drift is within tolerance.
///
/// The wall is rotated about the point on its centerline nearest the click, so
/// the correction is anchored where the user actually clicked (that point is
/// reliably on the wall). Walls further than the tolerance off every axis are
/// left untouched — they're either genuinely angled, or too far gone to trust.
/// </summary>
public static class OrthoSnap
{
    public readonly record struct Result(WallGeometry Wall, bool Snapped, double DeltaDeg);

    /// <param name="referenceAngleRad">Building's main-axis angle (rad) from model +X.</param>
    /// <param name="toleranceRad">Max drift that still snaps (e.g. 12° in radians).</param>
    public static Result Snap(WallGeometry wall, Point3D click,
        double referenceAngleRad, double toleranceRad)
    {
        double dx = wall.End.X - wall.Start.X;
        double dy = wall.End.Y - wall.Start.Y;
        if (dx * dx + dy * dy < 1e-12) return new Result(wall, false, 0);

        double curAng = Math.Atan2(dy, dx);

        // Pick the nearest of the four building axes.
        double bestCand = curAng, bestDelta = double.MaxValue;
        for (int k = 0; k < 4; k++)
        {
            double cand = referenceAngleRad + k * (Math.PI / 2.0);
            double delta = Wrap(cand - curAng);
            if (Math.Abs(delta) < Math.Abs(bestDelta)) { bestDelta = delta; bestCand = cand; }
        }

        if (Math.Abs(bestDelta) > toleranceRad)
            return new Result(wall, false, bestDelta * 180.0 / Math.PI);

        // Anchor = projection of the click onto the segment (clamped to its ends).
        double len2 = dx * dx + dy * dy;
        double t = Math.Clamp(((click.X - wall.Start.X) * dx + (click.Y - wall.Start.Y) * dy) / len2, 0, 1);
        double ax = wall.Start.X + dx * t;
        double ay = wall.Start.Y + dy * t;

        // Preserve each end's signed offset from the anchor, then re-lay along the snapped axis.
        double oldLen = Math.Sqrt(len2);
        double oux = dx / oldLen, ouy = dy / oldLen;
        double sStart = (wall.Start.X - ax) * oux + (wall.Start.Y - ay) * ouy;
        double sEnd   = (wall.End.X   - ax) * oux + (wall.End.Y   - ay) * ouy;

        double nx = Math.Cos(bestCand), ny = Math.Sin(bestCand);
        var start = new Point3D(ax + nx * sStart, ay + ny * sStart, wall.BaseElevation);
        var end   = new Point3D(ax + nx * sEnd,   ay + ny * sEnd,   wall.BaseElevation);

        var snapped = new WallGeometry
        {
            Start = start,
            End = end,
            Thickness = wall.Thickness,
            Height = wall.Height,
            BaseElevation = wall.BaseElevation,
        };
        return new Result(snapped, true, bestDelta * 180.0 / Math.PI);
    }

    private static double Wrap(double a)
    {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
