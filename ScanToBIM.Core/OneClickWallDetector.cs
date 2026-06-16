namespace ScanToBIM.Core;

public sealed class OneClickWallResult
{
    public WallGeometry? Wall { get; init; }
    public bool SingleFace { get; init; }
    public double MatchPercent { get; init; }
    public string Message { get; init; } = "";
    public bool Success => Wall != null;
}

/// <summary>
/// One-click wall detection built to resist the three failure modes of naive
/// "RANSAC over the whole click neighbourhood": direction DRIFT, lateral OFFSET,
/// and length OVERGROWTH into clutter.
///
///   1. SEED — fit the dominant vertical plane in a SMALL disc at the click.
///      A small disc is dominated by the wall the user actually clicked, so its
///      in-plane direction is a clean local seed (no neighbouring wall / cart /
///      furniture to skew it).
///   2. GROW DIRECTION — collect a thin corridor along that seed over the whole
///      search area and re-fit the direction on the face points (a long baseline
///      gives an accurate angle), constrained to stay within 20° of the seed so
///      it can never swing onto a perpendicular wall. Off-axis clutter falls
///      outside the corridor and is ignored.
///   3. FACES — read the two faces (or one) from the perpendicular-distance
///      histogram in the corridor → thickness, centred on the clicked face.
///   4. LENGTH — keep only the contiguous occupied stretch along the axis around
///      the click (bridging small gaps like window sills, stopping at door
///      openings / clutter), so the wall never overshoots into furniture.
/// </summary>
public static class OneClickWallDetector
{
    public static OneClickWallResult Detect(
        IReadOnlyList<Point3D> points, Point3D click,
        double precisionM, double fallbackThicknessM,
        double seedRadiusM = 0.6,
        double corridorHalfWidthM = 0.5,
        double maxReachM = 8.0,
        double minThicknessM = 0.05,
        double maxThicknessM = 0.6,
        int randomSeed = 1234)
    {
        if (points.Count < 30)
            return Fail($"Only {points.Count} scan points here — click directly on the wall surface.");

        // 1. SEED direction from a small disc at the click.
        var seed = WithinHoriz(points, click, seedRadiusM);
        if (seed.Count < 12) seed = WithinHoriz(points, click, seedRadiusM * 1.8);
        if (seed.Count < 10) return Fail("Too few points at the click — click on the wall surface, not an opening.");

        var rng = new Random(randomSeed);
        var fitter = new RansacPlaneFitter { MaxPlanes = 1, MinInliers = Math.Max(8, seed.Count / 6) };
        var seedPlanes = fitter.FitMultiple(seed, Math.Max(precisionM, 0.02), rng);
        if (seedPlanes.Count == 0) return Fail("No vertical wall surface found at the click.");

        var seedAxis = seedPlanes[0].Axis;
        var axis = seedAxis;
        var normal = Perp(axis);

        // 2. GROW DIRECTION: corridor + iterative refine (kept within 20° of seed).
        double faceTol = Math.Max(precisionM, 0.02);
        for (int iter = 0; iter < 5; iter++)
        {
            var corr = Corridor(points, click, axis, normal, maxReachM, corridorHalfWidthM);
            if (corr.Count < 30) break;

            var peaks = FaceFinder.FindPeaks(Perps(corr, click, normal), corridorHalfWidthM);
            if (peaks.Count == 0) break;
            bool sgl = !FaceFinder.TryPickPair(peaks, minThicknessM, maxThicknessM, out double da, out double db);
            if (sgl) da = peaks.OrderByDescending(p => p.Score).First().D;

            var faceMask = corr.Where(p =>
            {
                double d = Point3D.Dot(normal, p - click);
                return Math.Abs(d - da) < faceTol || (!sgl && Math.Abs(d - db) < faceTol);
            }).ToList();
            if (faceMask.Count < 10) break;

            var refined = PrincipalDir2D(faceMask);
            if (Dot2(refined, seedAxis) < 0) refined = new Point3D(-refined.X, -refined.Y, 0);
            if (Math.Abs(Dot2(refined, seedAxis)) <= Math.Cos(20 * Math.PI / 180.0))
                break; // would run off the clicked wall — keep the seed direction
            double sameness = Math.Abs(Dot2(refined, axis));
            axis = refined;
            normal = Perp(axis);
            if (sameness > Math.Cos(0.3 * Math.PI / 180.0)) break; // converged
        }

        // 3. FACES under the converged direction.
        var corridor = Corridor(points, click, axis, normal, maxReachM, corridorHalfWidthM);
        if (corridor.Count < 30) return Fail("Lost the wall while growing — try a smaller search radius, or click mid-wall.");
        var peaksF = FaceFinder.FindPeaks(Perps(corridor, click, normal), corridorHalfWidthM);
        if (peaksF.Count == 0) return Fail("No wall face found at the click.");
        bool single = !FaceFinder.TryPickPair(peaksF, minThicknessM, maxThicknessM, out double dA, out double dB);
        if (single) dA = peaksF.OrderByDescending(p => p.Score).First().D;
        else if (dA > dB) (dA, dB) = (dB, dA);

        double thickness, centerOffset;
        if (single)
        {
            thickness = fallbackThicknessM;
            double sign = dA == 0 ? 1 : -Math.Sign(dA); // body extends toward the click (interior)
            centerOffset = dA + sign * thickness / 2.0;
        }
        else
        {
            thickness = dB - dA;
            centerOffset = (dA + dB) / 2.0;
        }

        // 4. LENGTH: contiguous occupied stretch of the face band around the click.
        var faceBand = corridor.Where(p =>
        {
            double d = Point3D.Dot(normal, p - click);
            return single ? Math.Abs(d - dA) < 0.06 : (d > dA - 0.06 && d < dB + 0.06);
        }).ToList();
        if (faceBand.Count < 15) faceBand = corridor;

        var (tLo, tHi) = ContiguousSegment(faceBand, axis, click, maxReachM);

        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in faceBand) { if (p.Z < minZ) minZ = p.Z; if (p.Z > maxZ) maxZ = p.Z; }

        var centerline = click + normal * centerOffset;
        var wall = new WallGeometry
        {
            Start = (centerline + axis * tLo).WithZ(minZ),
            End = (centerline + axis * tHi).WithZ(minZ),
            Thickness = thickness,
            Height = maxZ - minZ,
            BaseElevation = minZ,
        };

        if (wall.Length < 0.2) return Fail("Detected wall is too short — click along a clearer wall run.");
        if (wall.Height < 0.4) return Fail($"Detected surface is only {wall.Height * 1000:F0} mm tall — probably not a wall.");

        double match = MatchPercent(corridor, click, normal, centerOffset, thickness, precisionM);
        return new OneClickWallResult
        {
            Wall = wall,
            SingleFace = single,
            MatchPercent = match,
            Message = single
                ? $"One face found — used {fallbackThicknessM * 1000:F0} mm thickness. {match:F0}% of nearby points matched."
                : $"Wall: {thickness * 1000:F0} mm thick, {match:F0}% of nearby points matched within {precisionM * 1000:F0} mm.",
        };
    }

    // ── helpers ──────────────────────────────────────────────────────────────

    private static OneClickWallResult Fail(string msg) => new() { Message = msg };

    private static Point3D Perp(Point3D axis) => new Point3D(-axis.Y, axis.X, 0).Normalized();

    private static double Dot2(Point3D a, Point3D b) => a.X * b.X + a.Y * b.Y;

    private static List<Point3D> WithinHoriz(IReadOnlyList<Point3D> pts, Point3D c, double r)
    {
        double r2 = r * r;
        var result = new List<Point3D>();
        foreach (var p in pts)
        {
            double dx = p.X - c.X, dy = p.Y - c.Y;
            if (dx * dx + dy * dy <= r2) result.Add(p);
        }
        return result;
    }

    private static List<Point3D> Corridor(
        IReadOnlyList<Point3D> points, Point3D mid, Point3D axis, Point3D normal,
        double maxReach, double halfWidth)
    {
        var corr = new List<Point3D>();
        foreach (var p in points)
        {
            double t = Point3D.Dot(axis, p - mid);
            if (t < -maxReach || t > maxReach) continue;
            double d = Point3D.Dot(normal, p - mid);
            if (d < -halfWidth || d > halfWidth) continue;
            corr.Add(p);
        }
        return corr;
    }

    private static List<double> Perps(IReadOnlyList<Point3D> pts, Point3D mid, Point3D normal)
    {
        var list = new List<double>(pts.Count);
        foreach (var p in pts) list.Add(Point3D.Dot(normal, p - mid));
        return list;
    }

    private static Point3D PrincipalDir2D(IReadOnlyList<Point3D> pts)
    {
        double cx = 0, cy = 0;
        foreach (var p in pts) { cx += p.X; cy += p.Y; }
        cx /= pts.Count; cy /= pts.Count;
        double sxx = 0, sxy = 0, syy = 0;
        foreach (var p in pts)
        {
            double dx = p.X - cx, dy = p.Y - cy;
            sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
        }
        double tr = sxx + syy;
        double det = sxx * syy - sxy * sxy;
        double bigEig = tr / 2 + Math.Sqrt(Math.Max(0, tr * tr / 4 - det));
        var dir = Math.Abs(sxy) > 1e-12
            ? new Point3D(bigEig - syy, sxy, 0)
            : (sxx >= syy ? new Point3D(1, 0, 0) : new Point3D(0, 1, 0));
        return dir.Normalized();
    }

    /// <summary>
    /// Walks the face band along the axis in 150 mm bins from the click and
    /// returns the contiguous occupied extent, bridging up to 2 empty bins
    /// (window sills) but stopping at larger gaps (door openings, clutter, the
    /// end of the wall) so the wall never overshoots.
    /// </summary>
    private static (double lo, double hi) ContiguousSegment(
        IReadOnlyList<Point3D> pts, Point3D axis, Point3D origin, double maxReach)
    {
        const double bin = 0.15;
        const int minPts = 3;
        const int maxGap = 2;

        var bins = new Dictionary<int, int>();
        foreach (var p in pts)
        {
            double t = Point3D.Dot(axis, p - origin);
            if (t < -maxReach || t > maxReach) continue;
            int b = (int)Math.Floor(t / bin);
            bins[b] = bins.TryGetValue(b, out int c) ? c + 1 : 1;
        }
        if (bins.Count == 0) return (0, 0);

        bool Occ(int b) => bins.TryGetValue(b, out int c) && c >= minPts;

        int seed = 0;
        if (!Occ(seed))
        {
            for (int o = 1; o <= 4 && !Occ(seed); o++)
            {
                if (Occ(o)) seed = o;
                else if (Occ(-o)) seed = -o;
            }
            if (!Occ(seed))
            {
                int mn = int.MaxValue, mx = int.MinValue;
                foreach (var k in bins.Keys) { if (k < mn) mn = k; if (k > mx) mx = k; }
                return (mn * bin, (mx + 1) * bin);
            }
        }

        int lo = seed, hi = seed;
        for (int b = seed - 1, gap = 0; gap <= maxGap; b--) { if (Occ(b)) { lo = b; gap = 0; } else gap++; }
        for (int b = seed + 1, gap = 0; gap <= maxGap; b++) { if (Occ(b)) { hi = b; gap = 0; } else gap++; }

        return (lo * bin, (hi + 1) * bin);
    }

    private static double MatchPercent(
        IReadOnlyList<Point3D> corridor, Point3D mid, Point3D normal,
        double centerOffset, double thickness, double precision)
    {
        double faceA = centerOffset - thickness / 2.0;
        double faceB = centerOffset + thickness / 2.0;
        int region = 0, matched = 0;
        foreach (var p in corridor)
        {
            double d = Point3D.Dot(normal, p - mid);
            double dist = Math.Min(Math.Abs(d - faceA), Math.Abs(d - faceB));
            if (dist <= 0.10)
            {
                region++;
                if (dist <= precision) matched++;
            }
        }
        return region == 0 ? 0 : 100.0 * matched / region;
    }
}
