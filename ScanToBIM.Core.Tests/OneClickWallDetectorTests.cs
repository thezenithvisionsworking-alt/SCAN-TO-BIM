using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class OneClickWallDetectorTests
{
    /// <summary>Two parallel faces (a wall) running along X from x0..x1, thickness t.</summary>
    private static void AddWall(List<Point3D> pts, double x0, double x1, double yNear, double t,
        double zLo = 0.5, double zHi = 2.5)
    {
        for (double x = x0; x <= x1 + 1e-9; x += 0.04)
            for (double z = zLo; z <= zHi + 1e-9; z += 0.1)
            {
                pts.Add(new Point3D(x, yNear, z));
                pts.Add(new Point3D(x, yNear + t, z));
            }
    }

    private static double AxisDeg(WallGeometry w)
        => Math.Atan2(w.End.Y - w.Start.Y, w.End.X - w.Start.X) * 180.0 / Math.PI;

    [Fact]
    public void CleanWall_DetectsDirectionAndThickness()
    {
        var pts = new List<Point3D>();
        AddWall(pts, 0, 4, yNear: 0.0, t: 0.30);

        var r = OneClickWallDetector.Detect(
            pts, new Point3D(2.0, 0.15, 1.5), precisionM: 0.02, fallbackThicknessM: 0.2, maxReachM: 6.0);

        Assert.True(r.Success, r.Message);
        Assert.False(r.SingleFace);
        Assert.InRange(r.Wall!.Thickness, 0.28, 0.32);       // measured thickness (±5 mm bin resolution)
        Assert.True(Math.Abs(AxisDeg(r.Wall)) < 2 || Math.Abs(Math.Abs(AxisDeg(r.Wall)) - 180) < 2);
    }

    [Fact]
    public void ClutterBeyondEnd_IsNotIncludedInLength()
    {
        var pts = new List<Point3D>();
        AddWall(pts, 0, 4, yNear: 0.0, t: 0.30);
        // A furniture blob well past the wall's right end (gap from x=4 to x=5.2 > bridge).
        for (double x = 5.2; x <= 6.0; x += 0.05)
            for (double y = -0.4; y <= 0.4; y += 0.05)
                for (double z = 0.5; z <= 1.5; z += 0.1)
                    pts.Add(new Point3D(x, y, z));

        var r = OneClickWallDetector.Detect(
            pts, new Point3D(2.0, 0.15, 1.5), precisionM: 0.02, fallbackThicknessM: 0.2, maxReachM: 6.0);

        Assert.True(r.Success, r.Message);
        double maxX = Math.Max(r.Wall!.Start.X, r.Wall.End.X);
        Assert.True(maxX < 4.6, $"wall overshot into clutter: maxX={maxX:F2}");  // stopped near x=4, not 6
    }

    [Fact]
    public void SideClutter_DoesNotDriftDirection()
    {
        var pts = new List<Point3D>();
        AddWall(pts, 0, 4, yNear: 0.0, t: 0.30);
        // Diagonal clutter off to the side (outside the corridor) that would tilt a naive global fit.
        for (double s = 0; s <= 2.0; s += 0.05)
            pts.Add(new Point3D(1.0 + s, 1.2 + 0.5 * s, 1.0));   // y >> corridor half-width

        var r = OneClickWallDetector.Detect(
            pts, new Point3D(2.0, 0.15, 1.5), precisionM: 0.02, fallbackThicknessM: 0.2, maxReachM: 6.0);

        Assert.True(r.Success, r.Message);
        double a = Math.Abs(AxisDeg(r.Wall!));
        Assert.True(a < 3 || Math.Abs(a - 180) < 3, $"direction drifted to {AxisDeg(r.Wall!):F1}°");
    }

    [Fact]
    public void SingleFaceWall_UsesFallbackThickness()
    {
        var pts = new List<Point3D>();
        // Only the near face is scanned.
        for (double x = 0; x <= 4; x += 0.04)
            for (double z = 0.5; z <= 2.5; z += 0.1)
                pts.Add(new Point3D(x, 0.0, z));

        var r = OneClickWallDetector.Detect(
            pts, new Point3D(2.0, -0.05, 1.5), precisionM: 0.02, fallbackThicknessM: 0.25, maxReachM: 6.0);

        Assert.True(r.Success, r.Message);
        Assert.True(r.SingleFace);
        Assert.Equal(0.25, r.Wall!.Thickness, 3);
    }

    [Fact]
    public void EmptyClick_FailsCleanly()
    {
        var pts = new List<Point3D>();
        AddWall(pts, 0, 4, yNear: 0.0, t: 0.30);

        // Click far from any scan point.
        var r = OneClickWallDetector.Detect(
            pts, new Point3D(20.0, 20.0, 1.5), precisionM: 0.02, fallbackThicknessM: 0.2, maxReachM: 2.5);

        Assert.False(r.Success);
        Assert.NotEqual("", r.Message);
    }
}
