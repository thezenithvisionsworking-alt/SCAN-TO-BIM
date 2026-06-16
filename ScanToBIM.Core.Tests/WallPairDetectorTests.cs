using ScanToBIM.Core;
using Xunit;

namespace ScanToBIM.Core.Tests;

public class WallPairDetectorTests
{
    private const double Threshold = 0.025; // 25 mm precision

    private static List<Point3D> TwoCleanWalls(Random rng)
    {
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.0, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.2, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);
        Synthetic.AddUniformNoise(pts, rng, -0.5, 0.7, 0, 4, 0, 3, count: 600);
        return pts;
    }

    [Fact]
    public void TwoCleanWalls_AutoAccepted_WithCorrectGeometry()
    {
        var pts = TwoCleanWalls(new Random(21));
        var detector = new WallPairDetector(randomSeed: 42);
        var click = new Point3D(0.1, 2.0, 1.0); // in the gap

        var result = detector.Detect(pts, click, Threshold);

        Assert.Equal(DetectionStatus.AutoAccepted, result.Status);
        Assert.NotNull(result.Wall);

        var wall = result.Wall!;
        Assert.InRange(wall.Thickness, 0.185, 0.215);  // 200 mm ± 15
        Assert.InRange(wall.Length, 3.75, 4.25);       // 4 m ± 5%+noise
        Assert.InRange(wall.Height, 2.9, 3.1);
        Assert.InRange(wall.BaseElevation, -0.05, 0.05);

        // Centerline should run along Y at x ≈ 0.1 (midway between faces).
        Assert.InRange(wall.Start.X, 0.07, 0.13);
        Assert.InRange(wall.End.X, 0.07, 0.13);
    }

    [Fact]
    public void TJunction_PicksTheParallelPair()
    {
        var rng = new Random(23);
        var pts = TwoCleanWalls(rng);
        // A third, perpendicular wall face meeting at y = 0.
        Synthetic.AddVerticalPlaneY(pts, rng, y: 0.0, x0: 0.2, x1: 3.0, z0: 0, z1: 3, count: 2500, noiseSigma: 0.005);

        var detector = new WallPairDetector(randomSeed: 42);
        var click = new Point3D(0.1, 2.0, 1.5);

        var result = detector.Detect(pts, click, Threshold);

        Assert.True(
            result.Status is DetectionStatus.AutoAccepted or DetectionStatus.NeedsReview,
            $"Expected a confident pair, got {result.Status}: {result.Message}");
        Assert.NotNull(result.Wall);

        // The chosen wall must be the X-pair: it runs along Y, ~200 mm thick.
        var dir = (result.Wall!.End - result.Wall.Start).Normalized();
        Assert.True(Math.Abs(dir.Y) > 0.97, $"Wall direction was {dir}, expected along Y");
        Assert.InRange(result.Wall.Thickness, 0.18, 0.22);
    }

    [Fact]
    public void SingleFace_ReturnsAmbiguousWithThatCandidate()
    {
        var rng = new Random(29);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.0, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);

        var detector = new WallPairDetector(randomSeed: 42);
        var result = detector.Detect(pts, new Point3D(0.1, 2.0, 1.0), Threshold);

        Assert.Equal(DetectionStatus.Ambiguous, result.Status);
        Assert.Single(result.Candidates);
    }

    [Fact]
    public void HorizontalSurfacesOnly_ReturnsNotFound()
    {
        var rng = new Random(31);
        var pts = new List<Point3D>();
        // A floor and a ceiling — no walls anywhere.
        Synthetic.AddHorizontalPlane(pts, rng, z: 0.0, x0: 0, x1: 4, y0: 0, y1: 4, count: 3000, noiseSigma: 0.005);
        Synthetic.AddHorizontalPlane(pts, rng, z: 2.8, x0: 0, x1: 4, y0: 0, y1: 4, count: 3000, noiseSigma: 0.005);

        var detector = new WallPairDetector(randomSeed: 42);
        var result = detector.Detect(pts, new Point3D(2.0, 2.0, 1.0), Threshold);

        Assert.Equal(DetectionStatus.NotFound, result.Status);
    }

    [Fact]
    public void TooFewPoints_ReturnsNotFound()
    {
        var pts = new List<Point3D>();
        Synthetic.AddUniformNoise(pts, new Random(1), 0, 1, 0, 1, 0, 1, count: 20);

        var detector = new WallPairDetector(randomSeed: 42);
        var result = detector.Detect(pts, new Point3D(0.5, 0.5, 0.5), Threshold);

        Assert.Equal(DetectionStatus.NotFound, result.Status);
        Assert.Contains("search radius", result.Message);
    }

    [Fact]
    public void ClickOutsideGap_LowersConfidence()
    {
        var pts = TwoCleanWalls(new Random(37));
        var detector = new WallPairDetector(randomSeed: 42);

        var inside = detector.Detect(pts, new Point3D(0.1, 2.0, 1.0), Threshold);
        var outside = detector.Detect(pts, new Point3D(0.6, 2.0, 1.0), Threshold);

        Assert.True(outside.Confidence < inside.Confidence,
            $"Outside-gap confidence {outside.Confidence:F2} should be below inside-gap {inside.Confidence:F2}");
    }

    [Fact]
    public void BuildWallFromSingleFace_OffsetsTowardClick()
    {
        var rng = new Random(41);
        var pts = new List<Point3D>();
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.0, y0: 0, y1: 4, z0: 0, z1: 3, count: 3000, noiseSigma: 0.005);

        var fitter = new RansacPlaneFitter { MinInliers = 200 };
        var face = fitter.FitMultiple(pts, Threshold, new Random(5))[0];

        // Click is at x = +0.1, so the wall body must extend in +X.
        var wall = WallPairDetector.BuildWallFromSingleFace(
            face, new Point3D(0.1, 2.0, 1.0), thickness: 0.2);

        Assert.InRange(wall.Start.X, 0.07, 0.13);  // centerline at +100 mm
        Assert.Equal(0.2, wall.Thickness, 3);
        Assert.InRange(wall.Length, 3.7, 4.3);
        Assert.InRange(wall.Height, 2.8, 3.2);
    }

    [Fact]
    public void DenseCloud_IsSubsampledAndStillDetected()
    {
        var rng = new Random(43);
        var pts = new List<Point3D>();
        // 40k points — well above the 10k subsample cap.
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.0, y0: 0, y1: 4, z0: 0, z1: 3, count: 18000, noiseSigma: 0.005);
        Synthetic.AddVerticalPlaneX(pts, rng, x: 0.2, y0: 0, y1: 4, z0: 0, z1: 3, count: 18000, noiseSigma: 0.005);
        Synthetic.AddUniformNoise(pts, rng, -0.5, 0.7, 0, 4, 0, 3, count: 4000);

        var detector = new WallPairDetector(randomSeed: 42);
        var result = detector.Detect(pts, new Point3D(0.1, 2.0, 1.0), Threshold);

        Assert.Equal(DetectionStatus.AutoAccepted, result.Status);
        Assert.InRange(result.Wall!.Thickness, 0.18, 0.22);
    }
}
