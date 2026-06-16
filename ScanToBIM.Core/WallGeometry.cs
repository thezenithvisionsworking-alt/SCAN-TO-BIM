namespace ScanToBIM.Core;

/// <summary>
/// The finished wall description handed to the Revit layer:
/// a centerline at the wall base plus thickness, height and base elevation.
/// All values in meters; Z values are absolute model elevations.
/// </summary>
public sealed class WallGeometry
{
    /// <summary>Centerline start point at the base of the wall.</summary>
    public required Point3D Start { get; init; }

    /// <summary>Centerline end point at the base of the wall.</summary>
    public required Point3D End { get; init; }

    public required double Thickness { get; init; }
    public required double Height { get; init; }
    public required double BaseElevation { get; init; }

    public double Length => (End - Start).Length;

    public override string ToString()
        => $"Wall: {Length * 1000:F0} mm long, {Thickness * 1000:F0} mm thick, "
         + $"{Height * 1000:F0} mm high, base at {BaseElevation * 1000:F0} mm";
}
