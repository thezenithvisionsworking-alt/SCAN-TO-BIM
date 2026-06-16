namespace ScanToBIM.Core;

/// <summary>
/// Least-squares fit of a vertical plane to a set of points:
/// 2D PCA on the XY footprint, normal = the thinnest direction.
/// </summary>
public static class VerticalPlaneFit
{
    public static Plane3D Fit(IReadOnlyList<Point3D> pts)
    {
        if (pts.Count < 2)
            throw new ArgumentException("Need at least 2 points to fit a plane.");

        double cx = 0, cy = 0;
        foreach (var p in pts) { cx += p.X; cy += p.Y; }
        cx /= pts.Count;
        cy /= pts.Count;

        double sxx = 0, sxy = 0, syy = 0;
        foreach (var p in pts)
        {
            double dx = p.X - cx;
            double dy = p.Y - cy;
            sxx += dx * dx;
            sxy += dx * dy;
            syy += dy * dy;
        }

        double nx, ny;
        if (Math.Abs(sxy) < 1e-12)
        {
            (nx, ny) = sxx <= syy ? (1.0, 0.0) : (0.0, 1.0);
        }
        else
        {
            double tr = sxx + syy;
            double det = sxx * syy - sxy * sxy;
            double smallEig = tr / 2 - Math.Sqrt(tr * tr / 4 - det);
            nx = sxy;
            ny = smallEig - sxx;
        }

        return new Plane3D(new Point3D(nx, ny, 0), new Point3D(cx, cy, 0));
    }

    public static List<Point3D> Inliers(IReadOnlyList<Point3D> pts, Plane3D plane, double threshold)
    {
        var result = new List<Point3D>();
        foreach (var p in pts)
            if (plane.DistanceTo(p) <= threshold)
                result.Add(p);
        return result;
    }
}
