namespace ScanToBIM.Core;

public sealed class RefinedWall
{
    public required WallGeometry Wall { get; init; }
    public required Plane3D FaceA { get; init; }
    public required Plane3D FaceB { get; init; }
    public required WallFitReport Report { get; init; }
}

/// <summary>
/// Final fitting stage. RANSAC runs on a 10k subsample for speed; this class
/// then re-fits the chosen faces against ALL fetched points so the wall
/// matches the scan as closely as possible, and trims the wall to the
/// contiguous scanned stretch around the click — so door openings, wall
/// returns, or distant co-planar walls don't stretch the result.
/// </summary>
public static class WallRefiner
{
    /// <summary>Bin size (m) used when finding the contiguous wall stretch.</summary>
    public const double SegmentBinSize = 0.15;

    /// <summary>Empty bins bridged before the wall is considered ended (≈ window sills).</summary>
    public const int MaxGapBins = 2;

    private const int MinBinPoints = 3;
    private static readonly double[] ReportTolerancesMm = { 5, 10, 15, 20, 25, 35, 50, 75 };

    public static RefinedWall RefinePair(
        IReadOnlyList<Point3D> allPoints, PlaneCandidate faceA, PlaneCandidate faceB,
        Point3D click, double threshold)
    {
        var pa = faceA.Plane;
        var pb = faceB.Plane;

        // Re-fit each face against the full point set (RANSAC only saw a subsample).
        List<Point3D> ia = faceA.Inliers.ToList();
        List<Point3D> ib = faceB.Inliers.ToList();
        for (int i = 0; i < 3; i++)
        {
            ia = VerticalPlaneFit.Inliers(allPoints, pa, threshold);
            ib = VerticalPlaneFit.Inliers(allPoints, pb, threshold);
            if (ia.Count >= 2) pa = VerticalPlaneFit.Fit(ia);
            if (ib.Count >= 2) pb = VerticalPlaneFit.Fit(ib);
        }

        var (nAvg, axis, mid) = CommonFrame(pa, pb, click);

        // Keep only the contiguous stretch of wall around the click.
        var (tLo, tHi) = FindSegment(ia.Concat(ib), axis, mid);
        ia = ia.Where(p => InSegment(p, axis, mid, tLo, tHi)).ToList();
        ib = ib.Where(p => InSegment(p, axis, mid, tLo, tHi)).ToList();
        if (ia.Count >= 2) pa = VerticalPlaneFit.Fit(ia);
        if (ib.Count >= 2) pb = VerticalPlaneFit.Fit(ib);
        (nAvg, axis, mid) = CommonFrame(pa, pb, click);

        double thickness = Math.Abs(Point3D.Dot(nAvg, pb.ProjectOnto(click) - pa.ProjectOnto(click)));
        var wall = BuildGeometry(ia.Concat(ib), axis, mid, thickness);

        var report = BuildReport(allPoints, pa, pb, axis, mid, tLo, tHi, wall, threshold);
        return new RefinedWall { Wall = wall, FaceA = pa, FaceB = pb, Report = report };
    }

    /// <summary>Single visible face plus a user-entered thickness; wall extends toward the click.</summary>
    public static RefinedWall RefineSingleFace(
        IReadOnlyList<Point3D> allPoints, PlaneCandidate face,
        Point3D click, double thickness, double threshold)
    {
        var pa = face.Plane;
        List<Point3D> ia = face.Inliers.ToList();
        for (int i = 0; i < 3; i++)
        {
            ia = VerticalPlaneFit.Inliers(allPoints, pa, threshold);
            if (ia.Count >= 2) pa = VerticalPlaneFit.Fit(ia);
        }

        var axis = new Point3D(-pa.Normal.Y, pa.Normal.X, 0).Normalized();
        var anchor = pa.ProjectOnto(click);

        var (tLo, tHi) = FindSegment(ia, axis, anchor);
        ia = ia.Where(p => InSegment(p, axis, anchor, tLo, tHi)).ToList();
        if (ia.Count >= 2) pa = VerticalPlaneFit.Fit(ia);

        double side = Math.Sign(pa.SignedDistanceTo(click));
        if (side == 0) side = 1;
        var mid = pa.ProjectOnto(click) + pa.Normal * (side * thickness / 2.0);
        var pb = new Plane3D(pa.Normal, pa.ProjectOnto(click) + pa.Normal * (side * thickness));

        var wall = BuildGeometry(ia, axis, mid, thickness);
        var report = BuildReport(allPoints, pa, pb, axis, mid, tLo, tHi, wall, threshold);
        return new RefinedWall { Wall = wall, FaceA = pa, FaceB = pb, Report = report };
    }

    // ── helpers ──────────────────────────────────────────────────────────────

    private static (Point3D nAvg, Point3D axis, Point3D mid) CommonFrame(
        Plane3D pa, Plane3D pb, Point3D click)
    {
        var nb = Point3D.Dot(pa.Normal, pb.Normal) < 0 ? -pb.Normal : pb.Normal;
        var nAvg = (pa.Normal + nb).Normalized();
        var axis = new Point3D(-nAvg.Y, nAvg.X, 0).Normalized();
        var mid = (pa.ProjectOnto(click) + pb.ProjectOnto(click)) * 0.5;
        return (nAvg, axis, mid);
    }

    private static bool InSegment(Point3D p, Point3D axis, Point3D mid, double tLo, double tHi)
    {
        double t = Point3D.Dot(axis, p - mid);
        return t >= tLo - 0.01 && t <= tHi + 0.01;
    }

    /// <summary>
    /// Walks outward from the click along the wall direction, in 150 mm bins,
    /// and returns the extent of the contiguous occupied stretch. Up to
    /// <see cref="MaxGapBins"/> empty bins are bridged; a larger gap (a door
    /// opening, the end of the wall) stops the walk.
    /// </summary>
    private static (double tLo, double tHi) FindSegment(
        IEnumerable<Point3D> facePoints, Point3D axis, Point3D mid)
    {
        var bins = new Dictionary<int, int>();
        double tMin = double.MaxValue, tMax = double.MinValue;
        foreach (var p in facePoints)
        {
            double t = Point3D.Dot(axis, p - mid);
            int b = (int)Math.Floor(t / SegmentBinSize);
            bins[b] = bins.TryGetValue(b, out int c) ? c + 1 : 1;
            if (t < tMin) tMin = t;
            if (t > tMax) tMax = t;
        }
        if (bins.Count == 0) return (0, 0);

        bool Occupied(int b) => bins.TryGetValue(b, out int c) && c >= MinBinPoints;

        // Seed at the click (t = 0); if that bin is sparse, use the nearest occupied one.
        int seed = 0;
        if (!Occupied(seed))
        {
            for (int offset = 1; offset <= 4 && !Occupied(seed); offset++)
            {
                if (Occupied(offset)) seed = offset;
                else if (Occupied(-offset)) seed = -offset;
            }
            if (!Occupied(seed)) return (tMin, tMax); // no clear structure — keep everything
        }

        int lo = seed, hi = seed;
        for (int b = seed - 1, gap = 0; gap <= MaxGapBins; b--)
        {
            if (Occupied(b)) { lo = b; gap = 0; }
            else gap++;
        }
        for (int b = seed + 1, gap = 0; gap <= MaxGapBins; b++)
        {
            if (Occupied(b)) { hi = b; gap = 0; }
            else gap++;
        }

        return (lo * SegmentBinSize, (hi + 1) * SegmentBinSize);
    }

    private static WallGeometry BuildGeometry(
        IEnumerable<Point3D> facePoints, Point3D axis, Point3D mid, double thickness)
    {
        double tMin = double.MaxValue, tMax = double.MinValue;
        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in facePoints)
        {
            double t = Point3D.Dot(axis, p - mid);
            if (t < tMin) tMin = t;
            if (t > tMax) tMax = t;
            if (p.Z < minZ) minZ = p.Z;
            if (p.Z > maxZ) maxZ = p.Z;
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

    private static WallFitReport BuildReport(
        IReadOnlyList<Point3D> allPoints, Plane3D pa, Plane3D pb,
        Point3D axis, Point3D mid, double tLo, double tHi,
        WallGeometry wall, double threshold)
    {
        // Wall-region points: along the trimmed segment, within the wall's
        // height band, and within 100 mm of either face.
        const double regionBand = 0.10;
        var distances = new List<double>();
        foreach (var p in allPoints)
        {
            double t = Point3D.Dot(axis, p - mid);
            if (t < tLo - 0.01 || t > tHi + 0.01) continue;
            if (p.Z < wall.BaseElevation - 0.05 || p.Z > wall.BaseElevation + wall.Height + 0.05) continue;

            double d = Math.Min(pa.DistanceTo(p), pb.DistanceTo(p));
            if (d <= regionBand) distances.Add(d);
        }

        var rows = new List<ToleranceRow>();
        foreach (double tolMm in ReportTolerancesMm)
        {
            double tol = tolMm / 1000.0;
            int matched = distances.Count(d => d <= tol);
            rows.Add(new ToleranceRow
            {
                ToleranceMm = tolMm,
                MatchedPoints = matched,
                Percent = distances.Count == 0 ? 0 : 100.0 * matched / distances.Count,
            });
        }

        double sumSq = 0;
        int n = 0;
        foreach (double d in distances)
        {
            if (d <= threshold) { sumSq += d * d; n++; }
        }

        return new WallFitReport
        {
            Rows = rows,
            RegionPointCount = distances.Count,
            RmsMm = n == 0 ? 0 : Math.Sqrt(sumSq / n) * 1000,
            UsedPrecisionMm = threshold * 1000,
            RecommendedToleranceMm = rows.FirstOrDefault(r => r.Percent >= 95)?.ToleranceMm,
            RegionDistancesMm = distances.Select(d => d * 1000).ToList(),
        };
    }

    /// <summary>
    /// Builds a fit report for an EXISTING wall (its centerline, thickness and
    /// height already known) against nearby scan points — used by the "Check
    /// Selected Wall" feature to show how well a created wall matches the scan.
    /// </summary>
    public static WallFitReport ReportForExistingWall(
        IReadOnlyList<Point3D> allPoints, WallGeometry wall, double thresholdM)
    {
        var axis = (wall.End - wall.Start).Normalized();
        var normal = new Point3D(-axis.Y, axis.X, 0).Normalized();
        var mid = (wall.Start + wall.End) * 0.5;

        var faceA = new Plane3D(normal, mid + normal * (wall.Thickness / 2.0));
        var faceB = new Plane3D(normal, mid - normal * (wall.Thickness / 2.0));

        double t0 = Point3D.Dot(axis, wall.Start - mid);
        double t1 = Point3D.Dot(axis, wall.End - mid);
        double tLo = Math.Min(t0, t1);
        double tHi = Math.Max(t0, t1);

        return BuildReport(allPoints, faceA, faceB, axis, mid, tLo, tHi, wall, thresholdM);
    }
}
