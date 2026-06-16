using Autodesk.Revit.DB;
using ScanToBIM.Core;

namespace ScanToBIM.Revit;

/// <summary>
/// The ONLY place where feet/meters conversion happens.
/// Revit's internal unit is feet; all ScanToBIM.Core geometry is meters.
/// </summary>
internal static class Units
{
    public const double FeetPerMeter = 3.2808398950131233;

    public static double MToFt(double meters) => meters * FeetPerMeter;
    public static double FtToM(double feet) => feet / FeetPerMeter;

    public static XYZ MToFt(Point3D p) => new(MToFt(p.X), MToFt(p.Y), MToFt(p.Z));
    public static Point3D FtToM(XYZ p) => new(FtToM(p.X), FtToM(p.Y), FtToM(p.Z));
}
