using Autodesk.Revit.DB;
using Autodesk.Revit.DB.PointClouds;
using ScanToBIM.Core;

namespace ScanToBIM.Revit;

/// <summary>
/// Reads raw points from a linked point cloud through the Revit API
/// (PointCloudInstance.GetPoints with a box filter around the click).
///
/// Coordinate spaces are the tricky part: depending on the engine and how the
/// cloud is positioned (shared coordinates, rotation), GetPoints may expect
/// the filter in the cloud's own coordinate system or in model space, and the
/// returned points likewise. Getting this wrong shifts every detected wall by
/// the cloud's placement transform. So the first query CALIBRATES: it probes
/// each interpretation and keeps the one whose returned points actually land
/// inside the requested box. As a final safety net, any point outside the box
/// is discarded — detection can only ever see points near the click.
/// </summary>
internal static class PointCloudQuery
{
    private static bool? s_filterInCloudSpace;
    private static bool s_pointsInCloudSpace = true;
    private static double s_planeSign = +1;

    /// <summary>Human-readable note about the last query: which coordinate
    /// interpretation was used and how many points came back. Shown in the panel
    /// so a wrong-alignment session is visible instead of silent.</summary>
    public static string LastDiagnostics { get; private set; } = "(no query yet)";

    /// <summary>Forget the cached coordinate calibration so the next query
    /// re-probes it. Use when walls start landing off the scan — a bad first
    /// calibration would otherwise be cached for the whole Revit session.</summary>
    public static void ResetCalibration()
    {
        s_filterInCloudSpace = null;
        LastDiagnostics = "alignment reset — next click will re-calibrate";
    }

    public static IList<PointCloudInstance> FindPointClouds(Document doc)
    {
        return new FilteredElementCollector(doc)
            .OfClass(typeof(PointCloudInstance))
            .Cast<PointCloudInstance>()
            .ToList();
    }

    /// <summary>
    /// Returns points (in meters, model coordinates) inside an axis-aligned box
    /// around the click: horizontally ±radius, vertically minZ..maxZ (feet).
    /// </summary>
    public static List<Point3D> GetPointsInBox(
        PointCloudInstance cloud, XYZ centerFt, double radiusFt,
        double minZFt, double maxZFt, int maxPoints)
    {
        Transform toModel = cloud.GetTransform();
        Transform toCloud = toModel.Inverse;

        List<Plane> BoxPlanes(bool cloudSpace, double sign)
        {
            var defs = new (XYZ normal, XYZ origin)[]
            {
                (XYZ.BasisX,  new XYZ(centerFt.X + radiusFt, centerFt.Y, centerFt.Z)),
                (-XYZ.BasisX, new XYZ(centerFt.X - radiusFt, centerFt.Y, centerFt.Z)),
                (XYZ.BasisY,  new XYZ(centerFt.X, centerFt.Y + radiusFt, centerFt.Z)),
                (-XYZ.BasisY, new XYZ(centerFt.X, centerFt.Y - radiusFt, centerFt.Z)),
                (XYZ.BasisZ,  new XYZ(centerFt.X, centerFt.Y, maxZFt)),
                (-XYZ.BasisZ, new XYZ(centerFt.X, centerFt.Y, minZFt)),
            };

            var planes = new List<Plane>(6);
            foreach (var (normal, origin) in defs)
            {
                XYZ n = normal * sign;
                XYZ o = origin;
                if (cloudSpace)
                {
                    n = toCloud.OfVector(n).Normalize();
                    o = toCloud.OfPoint(o);
                }
                planes.Add(Plane.CreateByNormalAndOrigin(n, o));
            }
            return planes;
        }

        List<XYZ> RawQuery(List<Plane> planes, double spacingM, int cap)
        {
            PointCloudFilter filter = PointCloudFilterFactory.CreateMultiPlaneFilter(planes);
            PointCollection collection = cloud.GetPoints(filter, Units.MToFt(spacingM), cap);
            var raw = new List<XYZ>();
            foreach (CloudPoint cp in collection)
                raw.Add(new XYZ(cp.X, cp.Y, cp.Z));
            return raw;
        }

        XYZ ToModelPoint(XYZ raw, bool pointsCloud)
            => pointsCloud ? toModel.OfPoint(raw) : raw;

        bool InsideBox(XYZ m)
            => Math.Abs(m.X - centerFt.X) <= radiusFt * 1.15
            && Math.Abs(m.Y - centerFt.Y) <= radiusFt * 1.15
            && m.Z >= minZFt - 1.0 && m.Z <= maxZFt + 1.0;

        bool TryCalibrate()
        {
            foreach (bool filterCloud in new[] { true, false })
            {
                foreach (double sign in new[] { 1.0, -1.0 })
                {
                    var raw = RawQuery(BoxPlanes(filterCloud, sign), 0.05, 4000);
                    if (raw.Count < 50) continue;

                    foreach (bool pointsCloud in new[] { true, false })
                    {
                        int inside = raw.Count(p => InsideBox(ToModelPoint(p, pointsCloud)));
                        if (inside >= raw.Count * 0.8)
                        {
                            s_filterInCloudSpace = filterCloud;
                            s_pointsInCloudSpace = pointsCloud;
                            s_planeSign = sign;
                            return true;
                        }
                    }
                }
            }
            return false;
        }

        if (s_filterInCloudSpace == null && !TryCalibrate())
        {
            // No interpretation produced in-box points here (e.g. the click is
            // outside the cloud). Fall back to the documented convention; the
            // InsideBox filter below still protects the result.
            s_filterInCloudSpace = true;
            s_pointsInCloudSpace = true;
            s_planeSign = +1;
        }

        var boxPlanes = BoxPlanes(s_filterInCloudSpace ?? true, s_planeSign);

        List<Point3D> QueryAt(double spacingM)
        {
            var result = new List<Point3D>();
            foreach (var rawPt in RawQuery(boxPlanes, spacingM, maxPoints))
            {
                XYZ m = ToModelPoint(rawPt, s_pointsInCloudSpace);
                if (InsideBox(m))
                    result.Add(Units.FtToM(m));
            }
            return result;
        }

        // Coarse-to-fine spacing: asking immediately for very dense points can
        // hit the maxPoints cap, and a capped result is spatially BIASED (the
        // engine returns whichever points it visits first — possibly missing a
        // wall face entirely). Start coarse, go denser only while safe.
        var best = new List<Point3D>();
        foreach (double spacingM in new[] { 0.02, 0.008, 0.003 })
        {
            var pts = QueryAt(spacingM);
            if (pts.Count >= (int)(0.95 * maxPoints))
            {
                if (best.Count < 5000) best = pts;
                break;
            }
            best = pts;
            if (best.Count >= maxPoints / 3) break;
        }

        LastDiagnostics =
            $"cloud-align: filter={(s_filterInCloudSpace == true ? "cloud" : "model")}, "
          + $"points={(s_pointsInCloudSpace ? "cloud" : "model")}, sign={s_planeSign:+0;-0}; "
          + $"in-box points: {best.Count}";

        // If a calibrated session suddenly yields almost nothing, the cached
        // calibration is probably wrong (or went stale) — drop it so the NEXT
        // click re-probes instead of placing walls off the scan indefinitely.
        if (best.Count < 20 && s_filterInCloudSpace != null)
            s_filterInCloudSpace = null;

        return best;
    }
}
