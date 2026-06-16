using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class WallRefinerTests
{
    private const double Threshold = 0.025;

    private static (PlaneCandidate a, PlaneCandidate b) DetectPair(
        List<Point3D> pts, Point3D click)
    {
        var detector = new WallPairDetector(randomSeed: 42);
        var result = detector.Detect(pts, click, Threshold);
        Assert.NotNull(result.Pair);
        return (result.Pair!.FaceA, result.Pair.FaceB);
    }

    [Fact]
    public void DoorOpening_TrimsWallToClickedSegment()
    {
        // Co-planar wall pieces: y 0..2, a 1 m door gap, then y 3..5.
        var rng = new Random(51);
        var pts = new List<Point3D>();
        foreach (var (y0, y1) in new[] { (0.0, 2.0), (3.0, 5.0) })
        {
            Synthetic.AddVerticalPlaneX(pts, rng, 0.0, y0, y1, 0, 3, 2000, 0.005);
            Synthetic.AddVerticalPlaneX(pts, rng, 0.2, y0, y1, 0, 3, 2000, 0.005);
        }

        var click = new Point3D(0.1, 1.0, 1.5); // inside the FIRST segment
        var (a, b) = DetectPair(pts, click);
        var refined = WallRefiner.RefinePair(pts, a, b, click, Threshold);

        // Wall must stop at the door opening, not span the full 5 m.
        Assert.InRange(refined.Wall.Length, 1.7, 2.5);
        Assert.True(refined.Wall.Start.Y < 2.6 && refined.Wall.End.Y < 2.6,
            $"Wall spans y {refined.Wall.Start.Y:F2}..{refined.Wall.End.Y:F2}, expected within the first segment");
    }

    [Fact]
    public void WavyWall_MostPointsMatchedAtWorkingPrecision()
    {
        // A real wall is never perfectly flat: ±10 mm slow waviness.
        var rng = new Random(53);
        var pts = new List<Point3D>();
        for (int i = 0; i < 6000; i++)
        {
            double y = rng.NextDouble() * 4.0;
            double z = rng.NextDouble() * 3.0;
            double wave = 0.010 * Math.Sin(2 * Math.PI * y / 3.0);
            double face = i % 2 == 0 ? 0.0 : 0.2;
            pts.Add(new Point3D(face + wave + Synthetic.Gauss(rng) * 0.003, y, z));
        }

        var click = new Point3D(0.1, 2.0, 1.5);
        var (a, b) = DetectPair(pts, click);
        var refined = WallRefiner.RefinePair(pts, a, b, click, Threshold);

        var row25 = refined.Report.Rows.First(r => r.ToleranceMm == 25);
        Assert.True(row25.Percent >= 90,
            $"Expected ≥90% of points matched at 25 mm, got {row25.Percent:F0}%");
        Assert.InRange(refined.Wall.Thickness, 0.18, 0.22);
    }

    [Fact]
    public void Report_PercentagesIncreaseWithTolerance()
    {
        var rng = new Random(57);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, 0.0, 0, 4, 0, 3, 3000, 0.005);
        Synthetic.AddVerticalPlaneX(pts, rng, 0.2, 0, 4, 0, 3, 3000, 0.005);

        var click = new Point3D(0.1, 2.0, 1.0);
        var (a, b) = DetectPair(pts, click);
        var refined = WallRefiner.RefinePair(pts, a, b, click, Threshold);
        var report = refined.Report;

        Assert.True(report.RegionPointCount > 5000);
        for (int i = 1; i < report.Rows.Count; i++)
            Assert.True(report.Rows[i].Percent >= report.Rows[i - 1].Percent);

        // Clean 5 mm-noise data: nearly everything fits at 75 mm, and the
        // recommended tolerance should be well under the 25 mm we used.
        Assert.True(report.Rows.Last().Percent > 99);
        Assert.NotNull(report.RecommendedToleranceMm);
        Assert.True(report.RecommendedToleranceMm <= 25);
        Assert.InRange(report.RmsMm, 1, 10);
    }

    [Fact]
    public void RefinementUsesAllPoints_NotJustTheSubsample()
    {
        // 60k points: detection subsamples to 10k, but the refined fit should
        // report against the full set.
        var rng = new Random(59);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, 0.0, 0, 4, 0, 3, 30000, 0.005);
        Synthetic.AddVerticalPlaneX(pts, rng, 0.2, 0, 4, 0, 3, 30000, 0.005);

        var click = new Point3D(0.1, 2.0, 1.0);
        var (a, b) = DetectPair(pts, click);
        var refined = WallRefiner.RefinePair(pts, a, b, click, Threshold);

        Assert.True(refined.Report.RegionPointCount > 50000,
            $"Report covered only {refined.Report.RegionPointCount} points");
        Assert.InRange(refined.Wall.Thickness, 0.19, 0.21);
    }

    [Fact]
    public void SingleFace_RefinedWallExtendsTowardClick()
    {
        var rng = new Random(61);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, 0.0, 0, 4, 0, 3, 4000, 0.005);

        var fitter = new RansacPlaneFitter { MinInliers = 200 };
        var face = fitter.FitMultiple(pts, Threshold, new Random(5))[0];

        var refined = WallRefiner.RefineSingleFace(
            pts, face, new Point3D(0.1, 2.0, 1.0), thickness: 0.2, Threshold);

        Assert.InRange(refined.Wall.Start.X, 0.07, 0.13);
        Assert.InRange(refined.Wall.Length, 3.6, 4.3);
        Assert.True(refined.Report.Rows.Last().Percent > 95);
    }
}
