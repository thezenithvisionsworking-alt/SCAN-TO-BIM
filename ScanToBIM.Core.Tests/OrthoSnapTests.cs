using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class OrthoSnapTests
{
    private const double Tol12 = 12.0 * Math.PI / 180.0;

    private static WallGeometry Wall(double x0, double y0, double x1, double y1)
        => new()
        {
            Start = new Point3D(x0, y0, 0),
            End = new Point3D(x1, y1, 0),
            Thickness = 0.2,
            Height = 3.0,
            BaseElevation = 0,
        };

    private static double AngleDeg(WallGeometry w)
        => Math.Atan2(w.End.Y - w.Start.Y, w.End.X - w.Start.X) * 180.0 / Math.PI;

    [Fact]
    public void SmallDrift_SnapsToHorizontalAxis()
    {
        // 5° off model X — within tolerance, should snap to 0°.
        var drifted = Wall(0, 0, 5 * Math.Cos(5 * Math.PI / 180), 5 * Math.Sin(5 * Math.PI / 180));
        var r = OrthoSnap.Snap(drifted, new Point3D(0, 0, 0), referenceAngleRad: 0, Tol12);

        Assert.True(r.Snapped);
        Assert.Equal(0.0, AngleDeg(r.Wall), 3);     // now perfectly horizontal
    }

    [Fact]
    public void SmallDrift_SnapsToPerpendicularAxis()
    {
        // ~87° — should snap to the 90° axis.
        var drifted = Wall(0, 0, 5 * Math.Cos(87 * Math.PI / 180), 5 * Math.Sin(87 * Math.PI / 180));
        var r = OrthoSnap.Snap(drifted, new Point3D(0, 0, 0), referenceAngleRad: 0, Tol12);

        Assert.True(r.Snapped);
        Assert.Equal(90.0, Math.Abs(AngleDeg(r.Wall)), 3);
    }

    [Fact]
    public void GenuinelyAngledWall_IsNotSnapped()
    {
        // 30° off axis — beyond 12° tolerance, must be left alone.
        var angled = Wall(0, 0, 5 * Math.Cos(30 * Math.PI / 180), 5 * Math.Sin(30 * Math.PI / 180));
        var r = OrthoSnap.Snap(angled, new Point3D(0, 0, 0), referenceAngleRad: 0, Tol12);

        Assert.False(r.Snapped);
        Assert.Equal(30.0, AngleDeg(r.Wall), 3);     // unchanged
    }

    [Fact]
    public void RotatedBuilding_SnapsToRotatedGrid()
    {
        // Building grid at 20°; a wall drifted to 23° should snap back to 20°.
        double gridDeg = 20.0;
        double wallDeg = 23.0;
        var drifted = Wall(0, 0, 5 * Math.Cos(wallDeg * Math.PI / 180), 5 * Math.Sin(wallDeg * Math.PI / 180));
        var r = OrthoSnap.Snap(drifted, new Point3D(0, 0, 0), gridDeg * Math.PI / 180, Tol12);

        Assert.True(r.Snapped);
        Assert.Equal(20.0, AngleDeg(r.Wall), 3);
    }

    [Fact]
    public void Snapping_PreservesLength()
    {
        var drifted = Wall(0, 0, 5 * Math.Cos(6 * Math.PI / 180), 5 * Math.Sin(6 * Math.PI / 180));
        var r = OrthoSnap.Snap(drifted, new Point3D(2.5, 0, 0), referenceAngleRad: 0, Tol12);

        Assert.True(r.Snapped);
        Assert.Equal(5.0, r.Wall.Length, 3);
    }
}
