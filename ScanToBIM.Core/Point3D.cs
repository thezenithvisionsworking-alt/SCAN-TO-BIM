namespace ScanToBIM.Core;

/// <summary>
/// A 3D point or vector in meters. Used for all algorithm geometry.
/// (Conversion to/from Revit's internal feet happens only at the plugin boundary.)
/// </summary>
public readonly struct Point3D
{
    public readonly double X;
    public readonly double Y;
    public readonly double Z;

    public Point3D(double x, double y, double z)
    {
        X = x;
        Y = y;
        Z = z;
    }

    public static Point3D operator +(Point3D a, Point3D b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Point3D operator -(Point3D a, Point3D b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static Point3D operator *(Point3D a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    public static Point3D operator -(Point3D a) => new(-a.X, -a.Y, -a.Z);

    public static double Dot(Point3D a, Point3D b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    public double Length => Math.Sqrt(X * X + Y * Y + Z * Z);

    public Point3D Normalized()
    {
        double len = Length;
        if (len < 1e-12) throw new InvalidOperationException("Cannot normalize a zero-length vector.");
        return new Point3D(X / len, Y / len, Z / len);
    }

    public Point3D WithZ(double z) => new(X, Y, z);

    public override string ToString() => $"({X:F3}, {Y:F3}, {Z:F3})";
}
