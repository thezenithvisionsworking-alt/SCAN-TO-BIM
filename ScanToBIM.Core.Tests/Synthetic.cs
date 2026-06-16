using ScanToBIM.Core;

namespace ScanToBIM.Core.Tests;

/// <summary>
/// Generates synthetic scan data: planar patches with Gaussian noise,
/// plus uniform outlier noise — a stand-in for real point cloud neighborhoods.
/// </summary>
internal static class Synthetic
{
    public static double Gauss(Random rng)
    {
        // Box-Muller transform.
        double u1 = 1.0 - rng.NextDouble();
        double u2 = rng.NextDouble();
        return Math.Sqrt(-2.0 * Math.Log(u1)) * Math.Cos(2.0 * Math.PI * u2);
    }

    /// <summary>Wall face in the plane x = constant (normal points along X).</summary>
    public static void AddVerticalPlaneX(List<Point3D> pts, Random rng,
        double x, double y0, double y1, double z0, double z1, int count, double noiseSigma)
    {
        for (int i = 0; i < count; i++)
        {
            double y = y0 + rng.NextDouble() * (y1 - y0);
            double z = z0 + rng.NextDouble() * (z1 - z0);
            pts.Add(new Point3D(x + Gauss(rng) * noiseSigma, y, z));
        }
    }

    /// <summary>Wall face in the plane y = constant (normal points along Y).</summary>
    public static void AddVerticalPlaneY(List<Point3D> pts, Random rng,
        double y, double x0, double x1, double z0, double z1, int count, double noiseSigma)
    {
        for (int i = 0; i < count; i++)
        {
            double x = x0 + rng.NextDouble() * (x1 - x0);
            double z = z0 + rng.NextDouble() * (z1 - z0);
            pts.Add(new Point3D(x, y + Gauss(rng) * noiseSigma, z));
        }
    }

    /// <summary>Floor or ceiling at z = constant.</summary>
    public static void AddHorizontalPlane(List<Point3D> pts, Random rng,
        double z, double x0, double x1, double y0, double y1, int count, double noiseSigma)
    {
        for (int i = 0; i < count; i++)
        {
            double x = x0 + rng.NextDouble() * (x1 - x0);
            double y = y0 + rng.NextDouble() * (y1 - y0);
            pts.Add(new Point3D(x, y, z + Gauss(rng) * noiseSigma));
        }
    }

    /// <summary>Uniform random outliers inside a box.</summary>
    public static void AddUniformNoise(List<Point3D> pts, Random rng,
        double x0, double x1, double y0, double y1, double z0, double z1, int count)
    {
        for (int i = 0; i < count; i++)
        {
            pts.Add(new Point3D(
                x0 + rng.NextDouble() * (x1 - x0),
                y0 + rng.NextDouble() * (y1 - y0),
                z0 + rng.NextDouble() * (z1 - z0)));
        }
    }
}
