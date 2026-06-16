using Autodesk.Revit.DB;
using ScanToBIM.Core;

namespace ScanToBIM.Revit;

/// <summary>
/// Transient DirectShape boxes used as previews: the detected wall before the
/// user accepts it, and thin colored patches marking candidate surfaces while
/// the disambiguation dialog is open. All are deleted afterwards.
/// </summary>
internal static class DirectShapePreview
{
    /// <summary>Caller must have an open transaction.</summary>
    public static ElementId CreateWallBox(Document doc, WallGeometry g, Color color, int transparency)
    {
        XYZ s = Units.MToFt(g.Start);
        XYZ e = Units.MToFt(g.End);
        double baseZ = Units.MToFt(g.BaseElevation);
        s = new XYZ(s.X, s.Y, baseZ);
        e = new XYZ(e.X, e.Y, baseZ);

        XYZ dir = (e - s).Normalize();
        XYZ side = new XYZ(-dir.Y, dir.X, 0) * (Units.MToFt(g.Thickness) / 2.0);

        XYZ p0 = s + side, p1 = e + side, p2 = e - side, p3 = s - side;
        var loop = CurveLoop.Create(new List<Curve>
        {
            Line.CreateBound(p0, p1),
            Line.CreateBound(p1, p2),
            Line.CreateBound(p2, p3),
            Line.CreateBound(p3, p0),
        });

        Solid solid = GeometryCreationUtilities.CreateExtrusionGeometry(
            new[] { loop }, XYZ.BasisZ, Units.MToFt(g.Height));

        var ds = DirectShape.CreateElement(doc, new ElementId(BuiltInCategory.OST_GenericModel));
        ds.SetShape(new GeometryObject[] { solid });
        ds.Name = "ScanToBIM preview";

        var ogs = new OverrideGraphicSettings()
            .SetProjectionLineColor(color)
            .SetSurfaceTransparency(transparency);
        doc.ActiveView.SetElementOverrides(ds.Id, ogs);

        return ds.Id;
    }

    /// <summary>A thin colored slab marking one candidate face. Caller owns the transaction.</summary>
    public static ElementId CreateFacePatch(Document doc, PlaneCandidate face, Color color)
    {
        var patch = new WallGeometry
        {
            Start = face.BaseStart,
            End = face.BaseEnd,
            Thickness = 0.03,
            Height = Math.Max(face.Height, 0.1),
            BaseElevation = face.MinZ,
        };
        return CreateWallBox(doc, patch, color, transparency: 20);
    }

    public static void Delete(Document doc, ICollection<ElementId> ids)
    {
        foreach (var id in ids)
            if (id != ElementId.InvalidElementId && doc.GetElement(id) != null)
                doc.Delete(id);
        ids.Clear();
    }

    // ── Debug visualization ───────────────────────────────────────────────────

    /// <summary>A single coloured cube centred at a model point (feet). Caller owns the transaction.</summary>
    public static ElementId CreateMarker(Document doc, XYZ centerFt, double sizeFt, Color color)
    {
        var ds = DirectShape.CreateElement(doc, new ElementId(BuiltInCategory.OST_GenericModel));
        ds.SetShape(new GeometryObject[] { Cube(centerFt, sizeFt) });
        ds.Name = "Scan to BIM debug marker";
        ApplyColor(doc, ds.Id, color);
        return ds.Id;
    }

    /// <summary>
    /// One DirectShape holding a small cube for each given point (feet) — used to
    /// visualize exactly which scan points the detector received. Caller owns the
    /// transaction.
    /// </summary>
    public static ElementId CreatePointMarkers(Document doc, IReadOnlyList<XYZ> ptsFt, double sizeFt, Color color)
    {
        var geo = new List<GeometryObject>(ptsFt.Count);
        foreach (var p in ptsFt) geo.Add(Cube(p, sizeFt));

        var ds = DirectShape.CreateElement(doc, new ElementId(BuiltInCategory.OST_GenericModel));
        ds.SetShape(geo);
        ds.Name = "Scan to BIM debug points";
        ApplyColor(doc, ds.Id, color);
        return ds.Id;
    }

    private static Solid Cube(XYZ c, double s)
    {
        double h = s / 2.0;
        var a = new XYZ(c.X - h, c.Y - h, c.Z - h);
        var b = new XYZ(c.X + h, c.Y - h, c.Z - h);
        var d = new XYZ(c.X + h, c.Y + h, c.Z - h);
        var e = new XYZ(c.X - h, c.Y + h, c.Z - h);
        var loop = CurveLoop.Create(new List<Curve>
        {
            Line.CreateBound(a, b), Line.CreateBound(b, d),
            Line.CreateBound(d, e), Line.CreateBound(e, a),
        });
        return GeometryCreationUtilities.CreateExtrusionGeometry(new[] { loop }, XYZ.BasisZ, s);
    }

    private static void ApplyColor(Document doc, ElementId id, Color color)
    {
        var ogs = new OverrideGraphicSettings()
            .SetProjectionLineColor(color)
            .SetSurfaceForegroundPatternColor(color);
        doc.ActiveView.SetElementOverrides(id, ogs);
    }
}
