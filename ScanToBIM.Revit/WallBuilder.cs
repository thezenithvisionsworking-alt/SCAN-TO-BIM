using Autodesk.Revit.DB;
using ScanToBIM.Core;

namespace ScanToBIM.Revit;

/// <summary>Creates the real Revit Wall element from detected geometry.</summary>
internal static class WallBuilder
{
    /// <summary>Caller must have an open transaction.</summary>
    public static Wall Create(Document doc, WallGeometry g, ElementId wallTypeId, Level level)
    {
        XYZ s = Units.MToFt(g.Start);
        XYZ e = Units.MToFt(g.End);

        // The location line lives at the level's elevation; the wall body is
        // placed with a base offset so it matches the scanned base elevation.
        var line = Line.CreateBound(
            new XYZ(s.X, s.Y, level.Elevation),
            new XYZ(e.X, e.Y, level.Elevation));

        double heightFt = Units.MToFt(g.Height);
        double baseOffsetFt = Units.MToFt(g.BaseElevation) - level.Elevation;

        return Wall.Create(doc, line, wallTypeId, level.Id, heightFt, baseOffsetFt,
            false /*flip*/, false /*structural*/);
    }

    /// <summary>
    /// Returns a wall type whose total width equals the scanned thickness,
    /// duplicating <paramref name="baseType"/> if needed (reused on later
    /// walls with the same thickness). Caller must have an open transaction.
    /// </summary>
    public static ElementId GetOrCreateMatchingType(Document doc, WallType baseType, double thicknessM)
    {
        int mm = (int)Math.Round(thicknessM * 1000);
        string name = $"{baseType.Name} - scan {mm}mm";

        var existing = new FilteredElementCollector(doc)
            .OfClass(typeof(WallType)).Cast<WallType>()
            .FirstOrDefault(t => t.Name == name);
        if (existing != null)
            return existing.Id;

        var newType = (WallType)baseType.Duplicate(name);
        var structure = newType.GetCompoundStructure();
        double targetFt = Units.MToFt(mm / 1000.0);

        // Resize the thickest (core) layer so the total width hits the target.
        int widest = 0;
        double total = 0;
        for (int i = 0; i < structure.LayerCount; i++)
        {
            double w = structure.GetLayerWidth(i);
            total += w;
            if (w > structure.GetLayerWidth(widest)) widest = i;
        }

        double newCoreWidth = structure.GetLayerWidth(widest) + (targetFt - total);
        if (newCoreWidth > Units.MToFt(0.001))
        {
            structure.SetLayerWidth(widest, newCoreWidth);
        }
        else
        {
            // Finish layers alone exceed the target — collapse to one
            // structural layer of exactly the target width.
            structure = CompoundStructure.CreateSimpleCompoundStructure(
                new List<CompoundStructureLayer>
                {
                    new(targetFt, MaterialFunctionAssignment.Structure,
                        structure.GetMaterialId(widest)),
                });
        }

        newType.SetCompoundStructure(structure);
        return newType.Id;
    }
}
