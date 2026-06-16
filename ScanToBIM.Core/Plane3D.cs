namespace ScanToBIM.Core;

/// <summary>
/// An infinite plane defined by a unit normal and a point on the plane.
/// </summary>
public sealed class Plane3D
{
    public Point3D Normal { get; }
    public Point3D Origin { get; }

    public Plane3D(Point3D normal, Point3D origin)
    {
        Normal = normal.Normalized();
        Origin = origin;
    }

    /// <summary>Positive on the side the normal points to, negative on the other side.</summary>
    public double SignedDistanceTo(Point3D p) => Point3D.Dot(Normal, p - Origin);

    public double DistanceTo(Point3D p) => Math.Abs(SignedDistanceTo(p));

    /// <summary>True when the plane stands upright like a wall face (normal is horizontal).</summary>
    public bool IsVertical(double toleranceDegrees = 10.0)
        => Math.Abs(Normal.Z) < Math.Sin(toleranceDegrees * Math.PI / 180.0);

    public Point3D ProjectOnto(Point3D p) => p - Normal * SignedDistanceTo(p);
}
