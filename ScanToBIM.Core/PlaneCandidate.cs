namespace ScanToBIM.Core;

/// <summary>
/// One vertical surface found by RANSAC, with the scan points that lie on it
/// and its measured extents. These are what the disambiguation dialog lists.
/// </summary>
public sealed class PlaneCandidate
{
    public required Plane3D Plane { get; init; }
    public required IReadOnlyList<Point3D> Inliers { get; init; }

    /// <summary>Horizontal direction along the face (perpendicular to the normal).</summary>
    public required Point3D Axis { get; init; }

    /// <summary>Face extent along <see cref="Axis"/>, in meters.</summary>
    public required double Length { get; init; }

    public required double MinZ { get; init; }
    public required double MaxZ { get; init; }
    public double Height => MaxZ - MinZ;

    /// <summary>Endpoints of the face's bottom edge (Z = MinZ).</summary>
    public required Point3D BaseStart { get; init; }
    public required Point3D BaseEnd { get; init; }

    /// <summary>Filled in by the detector once the click location is known.</summary>
    public double DistanceFromClick { get; set; }

    public string Describe()
        => $"Vertical surface — {Length:F1} m long, {Height:F1} m high, "
         + $"{DistanceFromClick * 1000:F0} mm from your click ({Inliers.Count} points)";
}
