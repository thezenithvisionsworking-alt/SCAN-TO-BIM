using Autodesk.Revit.DB;

namespace ScanToBIM.Revit;

/// <summary>
/// Crops the active view to a horizontal slab at wall height so the user sees
/// only scan points between the floor and ceiling — identical to the S.Box
/// control shown in competitor tools. Supports both 3D views (section box) and
/// floor plans (view range).
/// </summary>
internal static class SlabViewHelper
{
    public static string Apply(Document doc, Level level, double heightM)
    {
        double levelZFt = level.Elevation;
        double slabLoM = Math.Max(0.2, 0.15 * heightM);
        double slabHiM = Math.Max(slabLoM + 0.3, heightM - 0.1);
        double loFt = levelZFt + Units.MToFt(slabLoM);
        double hiFt = levelZFt + Units.MToFt(slabHiM);

        if (doc.ActiveView is View3D v3d)
        {
            using var tx = new Transaction(doc, "Scan to BIM – Slab View");
            tx.Start();
            var bb = new BoundingBoxXYZ { Transform = Transform.Identity };
            bb.Min = new XYZ(-5000, -5000, loFt);
            bb.Max = new XYZ(5000, 5000, hiFt);
            v3d.SetSectionBox(bb);
            v3d.IsSectionBoxActive = true;
            tx.Commit();
            return $"Slab view ON — {level.Name} +{slabLoM * 1000:F0} to +{slabHiM * 1000:F0} mm. Floor/ceiling hidden. Now click Detect Wall.";
        }

        if (doc.ActiveView is ViewPlan vp)
        {
            using var tx = new Transaction(doc, "Scan to BIM – Slab View");
            tx.Start();
            try
            {
                var vr = vp.GetViewRange();
                vr.SetLevelId(PlanViewPlane.TopClipPlane, level.Id);
                vr.SetOffset(PlanViewPlane.TopClipPlane, Units.MToFt(heightM));
                vr.SetLevelId(PlanViewPlane.CutPlane, level.Id);
                vr.SetOffset(PlanViewPlane.CutPlane, Units.MToFt(heightM * 0.4));
                vr.SetLevelId(PlanViewPlane.BottomClipPlane, level.Id);
                vr.SetOffset(PlanViewPlane.BottomClipPlane, Units.MToFt(0.1));
                vp.SetViewRange(vr);
                tx.Commit();
                return $"Plan view range set for {level.Name}. Now click Detect Wall on the scan.";
            }
            catch (Exception ex)
            {
                tx.RollBack();
                return $"Could not set plan view range: {ex.Message}";
            }
        }

        return "Open a 3D view or floor plan first, then click Set Slab View.";
    }
}
