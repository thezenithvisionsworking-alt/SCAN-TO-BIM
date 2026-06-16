using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class RansacPlaneFitterTests
{
    [Fact]
    public void FindsTwoParallelWallFaces_WithNoiseAndOutliers()
    {
        var rng = new Random(7);
        var pts = new List<Point3D>();
        // Two wall faces 200 mm apart, 4 m long, 3 m high, 5 mm scan noise.
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.0, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.2, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);
        // ~10% outliers scattered through the volume.
        Synthetic.AddUniformNoise(pts, rng, -0.5, 0.7, 0, 4, 0, 3, count: 600);

        var fitter = new RansacPlaneFitter { MinInliers = 200 };
        var candidates = fitter.FitMultiple(pts, inlierThreshold: 0.025, new Random(1));

        Assert.True(candidates.Count >= 2, $"Expected at least 2 planes, got {candidates.Count}");

        var top1 = candidates[0];
        var top2 = candidates[1];

        // Both normals should point along X (the faces are x = const).
        Assert.True(Math.Abs(top1.Plane.Normal.X) > 0.98, $"Normal 1 was {top1.Plane.Normal}");
        Assert.True(Math.Abs(top2.Plane.Normal.X) > 0.98, $"Normal 2 was {top2.Plane.Normal}");

        // Distance between the two planes should match the 200 mm wall thickness.
        double gap = top1.Plane.DistanceTo(top2.Plane.Origin);
        Assert.InRange(gap, 0.185, 0.215);

        // Measured extents should match the synthetic patch.
        Assert.InRange(top1.Length, 3.7, 4.3);
        Assert.InRange(top1.Height, 2.8, 3.2);
    }

    [Fact]
    public void RefinedPlanePassesThroughFace()
    {
        var rng = new Random(11);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, x: 1.5, y0: 0, y1: 3, z0: 0, z1: 2.5, count: 2000, noiseSigma: 0.004);

        var fitter = new RansacPlaneFitter { MinInliers = 200 };
        var candidates = fitter.FitMultiple(pts, inlierThreshold: 0.02, new Random(2));

        Assert.Single(candidates);
        // The refined plane should sit within a few mm of x = 1.5.
        double offset = candidates[0].Plane.DistanceTo(new Point3D(1.5, 1.5, 1.0));
        Assert.True(offset < 0.005, $"Plane offset from truth was {offset * 1000:F1} mm");
    }

    [Fact]
    public void DiagonalWall_NormalIsRecovered()
    {
        // A wall rotated 30° in plan: points along direction (cos30, sin30).
        var rng = new Random(13);
        var pts = new List<Point3D>();
        double c = Math.Cos(Math.PI / 6), s = Math.Sin(Math.PI / 6);
        for (int i = 0; i < 2500; i++)
        {
            double t = rng.NextDouble() * 5.0;
            double z = rng.NextDouble() * 2.8;
            double n = Synthetic.Gauss(rng) * 0.005;
            pts.Add(new Point3D(t * c - n * s, t * s + n * c, z));
        }

        var fitter = new RansacPlaneFitter { MinInliers = 200 };
        var candidates = fitter.FitMultiple(pts, inlierThreshold: 0.02, new Random(3));

        Assert.True(candidates.Count >= 1);
        var normal = candidates[0].Plane.Normal;
        // Expected normal is (-sin30, cos30) up to sign.
        double dot = Math.Abs(normal.X * -s + normal.Y * c);
        Assert.True(dot > 0.99, $"Recovered normal {normal} not aligned with expected direction");
    }
}
