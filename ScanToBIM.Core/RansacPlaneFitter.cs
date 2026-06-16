namespace ScanToBIM.Core;

/// <summary>
/// Finds vertical planes (wall faces) in a point cloud neighborhood using RANSAC.
///
/// Because walls are vertical, each RANSAC hypothesis is built from just TWO
/// random points: their horizontal direction defines the face, and the normal
/// is the horizontal perpendicular. This is faster and more robust than
/// generic 3-point plane sampling, and it can never propose a floor or ceiling.
/// </summary>
public sealed class RansacPlaneFitter
{
    /// <summary>RANSAC hypotheses tried per plane.</summary>
    public int Iterations { get; set; } = 500;

    /// <summary>A plane needs at least this many supporting points to count.</summary>
    public int MinInliers { get; set; } = 50;

    /// <summary>Stop after finding this many planes.</summary>
    public int MaxPlanes { get; set; } = 5;

    /// <summary>Two sample points must be at least this far apart horizontally (m).</summary>
    public double MinSampleSpacing { get; set; } = 0.05;

    /// <summary>
    /// Finds up to <see cref="MaxPlanes"/> vertical planes, strongest first.
    /// After each plane is found, its inliers are removed and RANSAC runs again
    /// on the remainder.
    /// </summary>
    /// <param name="points">Neighborhood points in meters.</param>
    /// <param name="inlierThreshold">Max distance (m) from plane to count as inlier.</param>
    public List<PlaneCandidate> FitMultiple(IReadOnlyList<Point3D> points, double inlierThreshold, Random rng)
    {
        var remaining = new List<Point3D>(points);
        var candidates = new List<PlaneCandidate>();

        while (candidates.Count < MaxPlanes && remaining.Count >= MinInliers)
        {
            var fit = FitSingle(remaining, inlierThreshold, rng);
            if (fit == null || fit.Value.InlierIndices.Count < MinInliers)
                break;

            var (plane, inlierIndices) = fit.Value;
            var inlierPoints = inlierIndices.Select(i => remaining[i]).ToList();
            candidates.Add(BuildCandidate(plane, inlierPoints));

            // Remove the consumed points so the next pass finds a different plane.
            var consumed = new HashSet<int>(inlierIndices);
            var next = new List<Point3D>(remaining.Count - consumed.Count);
            for (int i = 0; i < remaining.Count; i++)
                if (!consumed.Contains(i))
                    next.Add(remaining[i]);
            remaining = next;
        }

        return candidates.OrderByDescending(c => c.Inliers.Count).ToList();
    }

    private (Plane3D Plane, List<int> InlierIndices)? FitSingle(
        List<Point3D> pts, double threshold, Random rng)
    {
        int n = pts.Count;
        if (n < 2) return null;

        double bestNx = 0, bestNy = 0, bestPx = 0, bestPy = 0;
        int bestCount = 0;

        for (int it = 0; it < Iterations; it++)
        {
            int i = rng.Next(n);
            int j = rng.Next(n);
            if (i == j) continue;

            double dx = pts[j].X - pts[i].X;
            double dy = pts[j].Y - pts[i].Y;
            double len = Math.Sqrt(dx * dx + dy * dy);
            if (len < MinSampleSpacing) continue;

            // Vertical plane through both points; normal is horizontal.
            double nx = -dy / len;
            double ny = dx / len;
            double px = pts[i].X;
            double py = pts[i].Y;

            int count = 0;
            for (int k = 0; k < n; k++)
            {
                double d = nx * (pts[k].X - px) + ny * (pts[k].Y - py);
                if (d > -threshold && d < threshold) count++;
            }

            if (count > bestCount)
            {
                bestCount = count;
                bestNx = nx; bestNy = ny; bestPx = px; bestPy = py;
            }
        }

        if (bestCount == 0) return null;

        var plane = new Plane3D(new Point3D(bestNx, bestNy, 0), new Point3D(bestPx, bestPy, 0));
        var inliers = CollectInliers(pts, plane, threshold);

        // Refine twice: least-squares fit on the inliers, then re-collect.
        for (int r = 0; r < 2 && inliers.Count >= 2; r++)
        {
            plane = RefineVerticalPlane(pts, inliers);
            inliers = CollectInliers(pts, plane, threshold);
        }

        return (plane, inliers);
    }

    private static List<int> CollectInliers(List<Point3D> pts, Plane3D plane, double threshold)
    {
        var result = new List<int>();
        for (int k = 0; k < pts.Count; k++)
            if (plane.DistanceTo(pts[k]) <= threshold)
                result.Add(k);
        return result;
    }

    private static Plane3D RefineVerticalPlane(List<Point3D> pts, List<int> inlierIndices)
        => VerticalPlaneFit.Fit(inlierIndices.Select(i => pts[i]).ToList());

    private static PlaneCandidate BuildCandidate(Plane3D plane, List<Point3D> inliers)
    {
        // Horizontal direction along the face.
        var axis = new Point3D(-plane.Normal.Y, plane.Normal.X, 0).Normalized();

        double cx = 0, cy = 0;
        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in inliers)
        {
            cx += p.X; cy += p.Y;
            if (p.Z < minZ) minZ = p.Z;
            if (p.Z > maxZ) maxZ = p.Z;
        }
        var centroid = new Point3D(cx / inliers.Count, cy / inliers.Count, 0);
        var anchor = plane.ProjectOnto(centroid);

        double tMin = double.MaxValue, tMax = double.MinValue;
        foreach (var p in inliers)
        {
            double t = Point3D.Dot(axis, p - anchor);
            if (t < tMin) tMin = t;
            if (t > tMax) tMax = t;
        }

        return new PlaneCandidate
        {
            Plane = new Plane3D(plane.Normal, anchor),
            Inliers = inliers,
            Axis = axis,
            Length = tMax - tMin,
            MinZ = minZ,
            MaxZ = maxZ,
            BaseStart = (anchor + axis * tMin).WithZ(minZ),
            BaseEnd = (anchor + axis * tMax).WithZ(minZ),
        };
    }
}
