namespace ScanToBIM.Core;

/// <summary>
/// The orchestrator: takes the points around a click, finds vertical surfaces
/// with RANSAC, picks the best opposing pair, and decides whether the result
/// is trustworthy enough to show directly or needs human confirmation.
/// </summary>
public sealed class WallPairDetector
{
    public RansacPlaneFitter Fitter { get; } = new();

    /// <summary>Subsample cap so RANSAC stays fast on dense scans.</summary>
    public int MaxSamplePoints { get; set; } = 10_000;

    public int MinPointsRequired { get; set; } = 50;

    /// <summary>Valid wall thickness range in meters (sanity bounds).</summary>
    public double MinThickness { get; set; } = 0.05;
    public double MaxThickness { get; set; } = 1.5;

    /// <summary>Faces shorter than this are probably noise, not walls (m).</summary>
    public double MinFaceLength { get; set; } = 0.3;

    public double MinWallHeight { get; set; } = 0.5;

    /// <summary>Two faces must be parallel within this angle to pair up.</summary>
    public double ParallelToleranceDegrees { get; set; } = 15.0;

    public double AutoAcceptConfidence { get; set; } = 0.80;
    public double ReviewConfidence { get; set; } = 0.50;

    private readonly Random _rng;

    public WallPairDetector(int randomSeed = 1234)
    {
        _rng = new Random(randomSeed);
    }

    public DetectionResult Detect(IReadOnlyList<Point3D> points, Point3D clickPoint, double inlierThreshold)
    {
        if (points.Count < MinPointsRequired)
        {
            return new DetectionResult
            {
                Status = DetectionStatus.NotFound,
                Message = $"Only {points.Count} scan points found here — try a larger search radius "
                        + "or click closer to the point cloud.",
            };
        }

        var sample = Subsample(points);

        // Scale the inlier requirement with sample size so thin noise slices
        // through floors/ceilings never qualify as walls.
        Fitter.MinInliers = Math.Max(50, sample.Count / 30);

        var candidates = Fitter.FitMultiple(sample, inlierThreshold, _rng);
        foreach (var c in candidates)
            c.DistanceFromClick = c.Plane.DistanceTo(clickPoint);

        if (candidates.Count == 0)
        {
            return new DetectionResult
            {
                Status = DetectionStatus.NotFound,
                Message = "No vertical surfaces detected here. Walls may be outside the search "
                        + "radius, or the precision setting may be too strict.",
            };
        }

        if (candidates.Count == 1)
        {
            return new DetectionResult
            {
                Status = DetectionStatus.Ambiguous,
                Candidates = candidates,
                Message = "Only one vertical surface found. Select it and enter the wall "
                        + "thickness manually, or try clicking elsewhere.",
            };
        }

        var best = FindBestPair(candidates, clickPoint, sample.Count);
        if (best == null)
        {
            return new DetectionResult
            {
                Status = DetectionStatus.Ambiguous,
                Candidates = candidates,
                Message = $"{candidates.Count} vertical surfaces found, but none form a clear "
                        + "opposing pair. Please pick the two wall faces.",
            };
        }

        var wall = BuildWall(best.FaceA, best.FaceB);
        if (wall.Height < MinWallHeight)
        {
            return new DetectionResult
            {
                Status = DetectionStatus.Ambiguous,
                Candidates = candidates,
                Message = $"Detected surfaces are only {wall.Height * 1000:F0} mm tall — probably "
                        + "not a wall. Please confirm the faces manually.",
            };
        }

        var status = best.Confidence >= AutoAcceptConfidence
            ? DetectionStatus.AutoAccepted
            : best.Confidence >= ReviewConfidence
                ? DetectionStatus.NeedsReview
                : DetectionStatus.Ambiguous;

        return new DetectionResult
        {
            Status = status,
            Wall = status == DetectionStatus.Ambiguous ? null : wall,
            Pair = best,
            Candidates = candidates,
            Confidence = best.Confidence,
            Message = status switch
            {
                DetectionStatus.AutoAccepted => "Wall detected with high confidence.",
                DetectionStatus.NeedsReview => "Wall detected — please review before accepting.",
                _ => "Low confidence — please pick the two wall faces.",
            },
        };
    }

    private CandidateWallPair? FindBestPair(
        IReadOnlyList<PlaneCandidate> candidates, Point3D click, int sampleCount)
    {
        double cosTol = Math.Cos(ParallelToleranceDegrees * Math.PI / 180.0);
        CandidateWallPair? best = null;

        for (int i = 0; i < candidates.Count; i++)
        {
            for (int j = i + 1; j < candidates.Count; j++)
            {
                var a = candidates[i];
                var b = candidates[j];

                if (a.Length < MinFaceLength || b.Length < MinFaceLength) continue;

                double cosAngle = Math.Abs(Point3D.Dot(a.Plane.Normal, b.Plane.Normal));
                if (cosAngle < cosTol) continue;

                // Align b's normal with a's, then average for a common direction.
                var nb = Point3D.Dot(a.Plane.Normal, b.Plane.Normal) < 0
                    ? -b.Plane.Normal
                    : b.Plane.Normal;
                var nAvg = (a.Plane.Normal + nb).Normalized();

                double thickness = Math.Abs(Point3D.Dot(nAvg, b.Plane.Origin - a.Plane.Origin));
                if (thickness < MinThickness || thickness > MaxThickness) continue;

                // The user clicked in the gap, so the click should sit between the faces.
                double da = Point3D.Dot(nAvg, click - a.Plane.Origin);
                double db = Point3D.Dot(nAvg, click - b.Plane.Origin);
                double betweenScore = da * db < 0 ? 1.0 : 0.25;

                // The two faces should overlap along the wall direction.
                var axis = new Point3D(-nAvg.Y, nAvg.X, 0).Normalized();
                double overlapScore = ComputeOverlap(a, b, axis);
                if (overlapScore <= 0) continue;

                double parallelScore = Math.Clamp((cosAngle - cosTol) / (1 - cosTol), 0, 1);
                double inlierScore = Math.Min(1.0,
                    (a.Inliers.Count + b.Inliers.Count) / (0.6 * sampleCount));
                double thicknessScore = thickness is >= 0.07 and <= 0.45 ? 1.0 : 0.7;

                double confidence = parallelScore * betweenScore * thicknessScore
                                  * (0.5 * inlierScore + 0.5 * overlapScore);

                if (best == null || confidence > best.Confidence)
                {
                    best = new CandidateWallPair
                    {
                        FaceA = a,
                        FaceB = b,
                        Thickness = thickness,
                        Confidence = confidence,
                    };
                }
            }
        }

        return best;
    }

    private static double ComputeOverlap(PlaneCandidate a, PlaneCandidate b, Point3D axis)
    {
        var origin = a.Plane.Origin;
        (double min, double max) Extent(PlaneCandidate c)
        {
            double t0 = Point3D.Dot(axis, c.BaseStart - origin);
            double t1 = Point3D.Dot(axis, c.BaseEnd - origin);
            return t0 < t1 ? (t0, t1) : (t1, t0);
        }

        var ea = Extent(a);
        var eb = Extent(b);
        double overlap = Math.Min(ea.max, eb.max) - Math.Max(ea.min, eb.min);
        double shorter = Math.Min(ea.max - ea.min, eb.max - eb.min);
        if (shorter < 1e-9) return 0;
        return Math.Clamp(overlap / shorter, 0, 1);
    }

    /// <summary>
    /// Derives the final wall geometry from two opposing faces:
    /// centerline midway between them, extents from the union of both faces' points.
    /// </summary>
    public static WallGeometry BuildWall(PlaneCandidate a, PlaneCandidate b)
    {
        var nb = Point3D.Dot(a.Plane.Normal, b.Plane.Normal) < 0
            ? -b.Plane.Normal
            : b.Plane.Normal;
        var nAvg = (a.Plane.Normal + nb).Normalized();
        var axis = new Point3D(-nAvg.Y, nAvg.X, 0).Normalized();

        double cx = 0, cy = 0;
        int total = a.Inliers.Count + b.Inliers.Count;
        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in a.Inliers.Concat(b.Inliers))
        {
            cx += p.X; cy += p.Y;
            if (p.Z < minZ) minZ = p.Z;
            if (p.Z > maxZ) maxZ = p.Z;
        }
        var centroid = new Point3D(cx / total, cy / total, 0);

        // Midpoint between the two faces, measured through the centroid.
        var onA = a.Plane.ProjectOnto(centroid);
        var onB = b.Plane.ProjectOnto(centroid);
        var mid = (onA + onB) * 0.5;
        double thickness = Math.Abs(Point3D.Dot(nAvg, onB - onA));

        double tMin = double.MaxValue, tMax = double.MinValue;
        foreach (var p in a.Inliers.Concat(b.Inliers))
        {
            double t = Point3D.Dot(axis, p - mid);
            if (t < tMin) tMin = t;
            if (t > tMax) tMax = t;
        }

        return new WallGeometry
        {
            Start = (mid + axis * tMin).WithZ(minZ),
            End = (mid + axis * tMax).WithZ(minZ),
            Thickness = thickness,
            Height = maxZ - minZ,
            BaseElevation = minZ,
        };
    }

    /// <summary>
    /// Builds a wall from a single visible face plus a user-entered thickness.
    /// The wall body extends from the face toward the click (the gap side).
    /// </summary>
    public static WallGeometry BuildWallFromSingleFace(
        PlaneCandidate face, Point3D clickPoint, double thickness)
    {
        double side = Math.Sign(face.Plane.SignedDistanceTo(clickPoint));
        if (side == 0) side = 1;
        var offset = face.Plane.Normal * (side * thickness / 2.0);

        return new WallGeometry
        {
            Start = (face.BaseStart + offset).WithZ(face.MinZ),
            End = (face.BaseEnd + offset).WithZ(face.MinZ),
            Thickness = thickness,
            Height = face.Height,
            BaseElevation = face.MinZ,
        };
    }

    private List<Point3D> Subsample(IReadOnlyList<Point3D> points)
    {
        if (points.Count <= MaxSamplePoints)
            return new List<Point3D>(points);

        // Partial Fisher-Yates: pick MaxSamplePoints distinct random indices.
        var indices = new int[points.Count];
        for (int i = 0; i < indices.Length; i++) indices[i] = i;

        var result = new List<Point3D>(MaxSamplePoints);
        for (int i = 0; i < MaxSamplePoints; i++)
        {
            int j = i + _rng.Next(indices.Length - i);
            (indices[i], indices[j]) = (indices[j], indices[i]);
            result.Add(points[indices[i]]);
        }
        return result;
    }
}
