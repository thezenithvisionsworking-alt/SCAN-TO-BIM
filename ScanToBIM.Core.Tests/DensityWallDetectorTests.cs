using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class DensityWallDetectorTests
{
    /// <summary>Two faces (offset 0 and width) along direction dir, starting at start.</summary>
    private static void AddWall(List<Point3D> pts, Point3D start, Point3D dir, double length, double width,
        bool backFace = true, double step = 0.04)
    {
        double dl = Math.Sqrt(dir.X * dir.X + dir.Y * dir.Y);
        var d = new Point3D(dir.X / dl, dir.Y / dl, 0);
        var n = new Point3D(-d.Y, d.X, 0);
        for (double t = 0; t <= length + 1e-9; t += step)
            for (double z = 0.5; z <= 2.5 + 1e-9; z += 0.1)
            {
                double bx = start.X + d.X * t, by = start.Y + d.Y * t;
                pts.Add(new Point3D(bx, by, z));
                if (backFace) pts.Add(new Point3D(bx + n.X * width, by + n.Y * width, z));
            }
    }

    private static double AngDiff180(double a, double b)
    {
        double d = Math.Abs(a - b) % 180.0;
        return Math.Min(d, 180.0 - d);
    }

    [Fact]
    public void CleanWall_FindsDirectionWidthAndShortSegment()
    {
        var pts = new List<Point3D>();
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 4.0, width: 0.23);
        // Click mid-wall, between the faces.
        var click = new Point3D(2.0, 0.115, 1.5);

        var r = DensityWallDetector.Detect(pts, click, widthM: 0.23, precisionM: 0.02, segmentLengthM: 1.5);

        Assert.True(r.Success, r.Message);
        Assert.False(r.SingleFace);
        Assert.True(r.Wall!.Thickness is >= 0.21 and <= 0.25,
            $"measured thickness {r.Wall.Thickness:F3} m out of range — {r.Debug}");
        Assert.True(AngDiff180(r.DirectionDeg, 0) < 4, $"dir={r.DirectionDeg:F1}");
        Assert.InRange(r.Wall.Length, 1.3, 1.6);                   // short segment, capped at 1.5
    }

    [Fact]
    public void Clutter_DoesNotTiltDirection()
    {
        var pts = new List<Point3D>();
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 4.0, width: 0.23);
        // Diagonal side clutter + a blob beyond the end.
        for (double s = 0; s <= 2; s += 0.05) pts.Add(new Point3D(1 + s, 1.3 + 0.6 * s, 1.0));
        for (double x = 5.2; x <= 6; x += 0.05)
            for (double y = -0.3; y <= 0.3; y += 0.05)
                pts.Add(new Point3D(x, y, 1.0));

        var r = DensityWallDetector.Detect(pts, new Point3D(2.0, 0.115, 1.5), 0.23, 0.02, 1.5);

        Assert.True(r.Success, r.Message);
        Assert.True(AngDiff180(r.DirectionDeg, 0) < 4, $"dir drifted to {r.DirectionDeg:F1}");
        double maxX = Math.Max(r.Wall!.Start.X, r.Wall.End.X);
        Assert.True(maxX < 3.2, $"segment overshot: maxX={maxX:F2}");   // ~2 ± 0.75, not into clutter
    }

    [Fact]
    public void RotatedWall_FindsRotatedDirection()
    {
        var pts = new List<Point3D>();
        double ang = 30 * Math.PI / 180.0;
        var dir = new Point3D(Math.Cos(ang), Math.Sin(ang), 0);
        var nrm = new Point3D(-dir.Y, dir.X, 0);
        AddWall(pts, new Point3D(0, 0, 0), dir, length: 4.0, width: 0.20);
        // Click mid-wall between faces.
        var click = new Point3D(dir.X * 2 + nrm.X * 0.10, dir.Y * 2 + nrm.Y * 0.10, 1.5);

        var r = DensityWallDetector.Detect(pts, click, widthM: 0.20, precisionM: 0.02, segmentLengthM: 1.5);

        Assert.True(r.Success, r.Message);
        Assert.True(AngDiff180(r.DirectionDeg, 30) < 5, $"dir={r.DirectionDeg:F1}");
    }

    [Fact]
    public void SegmentLength_IsCapped()
    {
        var pts = new List<Point3D>();
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 6.0, width: 0.23);

        var r = DensityWallDetector.Detect(pts, new Point3D(3.0, 0.115, 1.5), 0.23, 0.02, segmentLengthM: 1.0);

        Assert.True(r.Success, r.Message);
        Assert.InRange(r.Wall!.Length, 0.85, 1.15);    // ~1.0, not 6.0
    }

    [Fact]
    public void GuideUnderestimates_StillFindsFarFaceAndFills()
    {
        var pts = new List<Point3D>();
        // A 300 mm wall, but the user's guide is only 150 mm.
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 4.0, width: 0.30);
        var click = new Point3D(2.0, 0.15, 1.5);

        var r = DensityWallDetector.Detect(pts, click, widthM: 0.15, precisionM: 0.02, segmentLengthM: 1.5);

        Assert.True(r.Success, r.Message);
        Assert.False(r.SingleFace);
        Assert.True(r.Wall!.Thickness is >= 0.27 and <= 0.33,
            $"should fill the real 300 mm gap, got {r.Wall.Thickness:F3} m — {r.Debug}");
    }

    [Fact]
    public void SlightlyTiltedTrace_DirectionSnapsToScan()
    {
        var pts = new List<Point3D>();
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 5.0, width: 0.23);
        // Click off-centre along the wall; direction must still come out axis-aligned
        // (PCA on the face points), so a long wall wouldn't drift off the scan.
        var r = DensityWallDetector.Detect(pts, new Point3D(1.0, 0.115, 1.5), 0.23, 0.02, 3.0);

        Assert.True(r.Success, r.Message);
        Assert.True(AngDiff180(r.DirectionDeg, 0) < 1.0, $"dir={r.DirectionDeg:F2} (should be ~0 within 1°)");
    }

    [Fact]
    public void FarSurfaceAndBigGuide_PicksNearFaceNotFarOne()
    {
        var pts = new List<Point3D>();
        // Real ~230 mm wall (faces at y=0 and y=0.23).
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 4.0, width: 0.23);
        // A dense parallel surface far away (another wall across a room) at y≈0.95.
        for (double x = 0; x <= 4; x += 0.04)
            for (double z = 0.5; z <= 2.5; z += 0.1)
                pts.Add(new Point3D(x, 0.95, z));

        // Guide deliberately way too big (like the 1000 mm seen on screen).
        var r = DensityWallDetector.Detect(pts, new Point3D(2.0, 0.115, 1.5),
            widthM: 1.0, precisionM: 0.02, segmentLengthM: 1.5);

        Assert.True(r.Success, r.Message);
        Assert.True(r.Wall!.Thickness is >= 0.20 and <= 0.27,
            $"should pick the near face (~230 mm), not the far surface — got {r.Wall.Thickness:F3} m, {r.Debug}");
    }

    [Fact]
    public void SingleFace_UsesGivenWidth()
    {
        var pts = new List<Point3D>();
        AddWall(pts, new Point3D(0, 0, 0), new Point3D(1, 0, 0), length: 4.0, width: 0.23, backFace: false);

        var r = DensityWallDetector.Detect(pts, new Point3D(2.0, -0.05, 1.5), widthM: 0.23, precisionM: 0.02, segmentLengthM: 1.5);

        Assert.True(r.Success, r.Message);
        Assert.True(r.SingleFace);
        Assert.Equal(0.23, r.Wall!.Thickness, 5);
    }
}
