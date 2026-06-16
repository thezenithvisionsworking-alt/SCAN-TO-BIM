using Autodesk.Revit.DB;
using Autodesk.Revit.DB.PointClouds;
using Autodesk.Revit.UI;
using Autodesk.Revit.UI.Selection;
using ScanToBIM.Core;

namespace ScanToBIM.Revit;

public enum RequestType
{
    None,
    Refresh,
    SetSlabView,
    Detect,
    Diagnose,
    Accept,
    Reject,
    ResetAlign,
}

/// <summary>
/// Runs every Revit API operation on the UI thread via ExternalEvent.
/// The dockable panel raises requests; this handler executes them.
///
/// Detect is the RANSAC brain: one click → query the linked cloud around the
/// click → <see cref="WallPairDetector"/> finds the opposing vertical faces with
/// RANSAC → <see cref="WallRefiner"/> re-fits against all points and trims to the
/// contiguous run → orange preview. Accept builds the native Revit wall.
/// </summary>
public sealed class RevitRequestHandler : IExternalEventHandler
{
    public UI.ScanToBIMPanel? Panel { get; set; }

    private RequestType _request = RequestType.None;

    // Session state
    private WallGeometry? _pendingWall;
    private ElementId _previewId = ElementId.InvalidElementId;
    private readonly List<ElementId> _debugIds = new();
    private int _wallsCreated;

    /// <summary>Building main-axis angle (rad from model +X) learned from the first
    /// accepted wall, used to ortho-snap later walls. Null until the first wall or
    /// an explicit panel angle sets it.</summary>
    private double? _buildingAngleRad;

    private const double SnapToleranceRad = 12.0 * Math.PI / 180.0;

    private static readonly Color PreviewColor = new(255, 140, 0);

    public void MakeRequest(RequestType request) => _request = request;
    public string GetName() => "Scan to BIM Wall";

    public void Execute(UIApplication app)
    {
        var request = _request;
        _request = RequestType.None;
        if (Panel == null) return;

        try
        {
            switch (request)
            {
                case RequestType.Refresh:     Refresh(app);     break;
                case RequestType.SetSlabView: SetSlabView(app); break;
                case RequestType.Detect:      Detect(app);      break;
                case RequestType.Diagnose:    Diagnose(app);    break;
                case RequestType.Accept:      Accept(app);      break;
                case RequestType.Reject:      Reject(app);      break;
                case RequestType.ResetAlign:
                    PointCloudQuery.ResetCalibration();
                    _buildingAngleRad = null;
                    Panel.SetStatus("Cloud alignment + building grid reset. Click Detect Wall — it re-reads the cloud's "
                        + "coordinate space, and the next accepted wall re-defines the snap grid.");
                    break;
            }
        }
        catch (Exception ex)
        {
            Panel.SetStatus("Error: " + ex.Message);
        }
    }

    // ── Refresh ──────────────────────────────────────────────────────────────

    private void Refresh(UIApplication app)
    {
        var doc = app.ActiveUIDocument?.Document;
        if (doc == null) { Panel!.SetStatus("Open a Revit project first."); return; }

        var levels = new FilteredElementCollector(doc)
            .OfClass(typeof(Level)).Cast<Level>()
            .OrderBy(l => l.Elevation)
            .Select(l => (l.Name, l.Id))
            .ToList();

        var wallTypes = new FilteredElementCollector(doc)
            .OfClass(typeof(WallType)).Cast<WallType>()
            .Where(w => w.Kind == WallKind.Basic)
            .OrderBy(w => w.Name)
            .Select(w => (w.Name, w.Id))
            .ToList();

        var clouds = PointCloudQuery.FindPointClouds(doc)
            .Select(pc => (pc.Name, pc.Id))
            .ToList();

        Panel!.PopulateDocumentData(levels, wallTypes, clouds);
        Panel.SetStatus(clouds.Count == 0
            ? "No point cloud linked — link one via Insert > Point Cloud."
            : "Ready. Set the level and height, (optionally) Set Slab View, then Detect Wall.");
    }

    // ── Set Slab View ─────────────────────────────────────────────────────────

    private void SetSlabView(UIApplication app)
    {
        var doc = app.ActiveUIDocument?.Document;
        if (doc == null) { Panel!.SetStatus("Open a Revit project first."); return; }
        var settings = Panel!.ReadSettings();
        if (settings == null) return;
        if (doc.GetElement(settings.LevelId) is not Level level)
        { Panel.SetStatus("Level not found — Refresh."); return; }

        string msg = SlabViewHelper.Apply(doc, level, settings.HeightMm / 1000.0);
        Panel.SetStatus(msg);
    }

    // ── Detect: 1 click → query scan → RANSAC pair → refine → preview ─────────

    private void Detect(UIApplication app)
    {
        var uidoc = app.ActiveUIDocument;
        var doc = uidoc?.Document;
        if (uidoc == null || doc == null) { Panel!.SetStatus("Open a Revit project first."); return; }

        ClearPreview(doc);
        var settings = Panel!.ReadSettings();
        if (settings == null) return;
        if (doc.GetElement(settings.LevelId) is not Level level)
        { Panel.SetStatus("Level not found — Refresh."); return; }
        if (settings.CloudId == null)
        { Panel.SetStatus("Select a point cloud — click Refresh."); return; }
        if (doc.GetElement(settings.CloudId) is not PointCloudInstance cloud)
        { Panel.SetStatus("Point cloud not found — Refresh."); return; }

        SetWorkPlane(doc, level);

        XYZ clickFt;
        try
        {
            Panel.SetStatus("Click on the scan wall...");
            clickFt = PickOnCloud(uidoc, "Click on the scan wall");
        }
        catch (Autodesk.Revit.Exceptions.OperationCanceledException)
        { Panel.SetStatus("Cancelled."); return; }

        double heightM     = settings.HeightMm    / 1000.0;
        double precisionMm  = settings.PrecisionMm;
        double precisionM   = precisionMm / 1000.0;
        double radiusM     = settings.SearchRadiusM;
        double levelZm     = Units.FtToM(level.Elevation);

        // Slab Z window: skip the floor slab (lo) and ceiling (hi) so RANSAC only
        // ever sees the vertical wall band, never horizontal surfaces.
        double slabLoAbsM = levelZm + Math.Max(0.2, 0.15 * heightM);
        double slabHiAbsM = levelZm + Math.Max(slabLoAbsM - levelZm + 0.3, heightM - 0.1);

        Panel.SetStatus("Querying point cloud…");
        var pts = PointCloudQuery.GetPointsInBox(
            cloud, clickFt,
            radiusFt:  Units.MToFt(radiusM),
            minZFt:    Units.MToFt(slabLoAbsM),
            maxZFt:    Units.MToFt(slabHiAbsM),
            maxPoints: 100_000);

        Panel.SetDiagnostics(PointCloudQuery.LastDiagnostics);

        if (pts.Count < 50)
        {
            Panel.SetStatus($"Only {pts.Count} scan points near the click — click on the wall surface, " +
                            "or use 'Set Slab View' first to remove floor/ceiling clutter.");
            return;
        }

        var clickM = Units.FtToM(clickFt);
        double widthM  = settings.ExpectedWidthMm  / 1000.0;
        double segLenM = settings.SegmentLengthMm  / 1000.0;

        var result = DensityWallDetector.Detect(pts, clickM, widthM, precisionM, segLenM);

        if (!result.Success)
        {
            Panel.SetStatus(result.Message);
            return;
        }

        var finalWall = ApplySnap(result.Wall!, clickM, settings, out string snapNote);
        var (_, pct) = WallRefiner.ReportForExistingWall(pts, finalWall, precisionM).MatchAt(precisionMm);
        string tag = result.SingleFace ? "1 face (used guide width)" : "2 faces (measured)";
        var baseType = (WallType)doc.GetElement(settings.WallTypeId);
        ShowPreview(doc, finalWall, level, baseType,
            $"{pct:F0}% density match @ {precisionMm:F0} mm · {tag} · "
            + $"{finalWall.Thickness * 1000:F0} mm × {finalWall.Length * 1000:F0} mm long · {snapNote}");
        Panel.SetDiagnostics($"{_lastPickInfo} · {result.Debug}");
        WarnIfPoorFit(pct);
    }

    // ── Diagnose: show exactly which scan points the tool receives ─────────────
    //
    // Draws a red cube at the click and the sampled scan points in cyan, and
    // reports how far the points' centre is from the click. If that distance is
    // large, the cloud query / coordinates are wrong and NO detection math can
    // work until that's fixed — this is how we tell "bad input" from "bad math".

    private void Diagnose(UIApplication app)
    {
        var uidoc = app.ActiveUIDocument;
        var doc = uidoc?.Document;
        if (uidoc == null || doc == null) { Panel!.SetStatus("Open a Revit project first."); return; }

        ClearPreview(doc);
        var settings = Panel!.ReadSettings();
        if (settings == null) return;
        if (doc.GetElement(settings.LevelId) is not Level level)
        { Panel.SetStatus("Level not found — Refresh."); return; }
        if (settings.CloudId == null)
        { Panel.SetStatus("Select a point cloud — click Refresh."); return; }
        if (doc.GetElement(settings.CloudId) is not PointCloudInstance cloud)
        { Panel.SetStatus("Point cloud not found — Refresh."); return; }

        SetWorkPlane(doc, level);

        XYZ clickFt;
        try
        {
            Panel.SetStatus("Diagnose — click on the scan wall…");
            clickFt = PickOnCloud(uidoc, "Diagnose: click on the scan wall");
        }
        catch (Autodesk.Revit.Exceptions.OperationCanceledException)
        { Panel.SetStatus("Cancelled."); return; }

        double heightM    = settings.HeightMm / 1000.0;
        double radiusM    = settings.SearchRadiusM;
        double levelZm    = Units.FtToM(level.Elevation);
        double slabLoAbsM = levelZm + Math.Max(0.2, 0.15 * heightM);
        double slabHiAbsM = levelZm + Math.Max(slabLoAbsM - levelZm + 0.3, heightM - 0.1);

        var pts = PointCloudQuery.GetPointsInBox(
            cloud, clickFt, Units.MToFt(radiusM),
            Units.MToFt(slabLoAbsM), Units.MToFt(slabHiAbsM), maxPoints: 60_000);
        Panel.SetDiagnostics(PointCloudQuery.LastDiagnostics);

        var red  = new Color(255, 40, 40);
        var cyan = new Color(0, 200, 255);

        if (pts.Count == 0)
        {
            using var txm = new Transaction(doc, "Scan to BIM – diagnose");
            txm.Start();
            _debugIds.Add(DirectShapePreview.CreateMarker(doc, clickFt, Units.MToFt(0.15), red));
            txm.Commit();
            Panel.SetStatus("DIAGNOSE: 0 points returned at the click. The cloud query is failing here — "
                + "the points/coordinates are wrong. Try 'Reset cloud alignment', confirm the cloud is the right one, "
                + "and check the work level/height.");
            return;
        }

        double cx = 0, cy = 0, minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in pts) { cx += p.X; cy += p.Y; if (p.Z < minZ) minZ = p.Z; if (p.Z > maxZ) maxZ = p.Z; }
        cx /= pts.Count; cy /= pts.Count;
        var clickM = Units.FtToM(clickFt);
        double centroidDistMm = Math.Sqrt((cx - clickM.X) * (cx - clickM.X) + (cy - clickM.Y) * (cy - clickM.Y)) * 1000.0;

        var draw = new List<XYZ>();
        int stride = Math.Max(1, pts.Count / 250);
        for (int i = 0; i < pts.Count; i += stride) draw.Add(Units.MToFt(pts[i]));

        using (var tx = new Transaction(doc, "Scan to BIM – diagnose"))
        {
            tx.Start();
            _debugIds.Add(DirectShapePreview.CreateMarker(doc, clickFt, Units.MToFt(0.15), red));
            _debugIds.Add(DirectShapePreview.CreatePointMarkers(doc, draw, Units.MToFt(0.03), cyan));
            tx.Commit();
        }

        string verdict = centroidDistMm > 800
            ? "← TOO FAR: the points are NOT where you clicked → cloud-query/coordinate bug (fix this first)"
            : "(OK: points are near your click → input is fine, the detection math is the thing to improve)";

        Panel.SetStatus(
            $"DIAGNOSE ({_lastPickInfo}): {pts.Count} pts · sample centre {centroidDistMm:F0} mm from click {verdict} · "
            + $"points Z {minZ * 1000:F0}–{maxZ * 1000:F0} mm (slab {slabLoAbsM * 1000:F0}–{slabHiAbsM * 1000:F0}). "
            + "Red cube = your click, cyan = what the tool reads. Please screenshot.");
    }

    /// <summary>
    /// A low scan-match means the fitted faces don't actually follow the scan
    /// along the wall's length — i.e. the direction drifted. Warn loudly so the
    /// user rejects it instead of accepting a wall that runs off the scan.
    /// </summary>
    private void WarnIfPoorFit(double matchPct)
    {
        if (matchPct < 55)
            Panel!.SetStatus($"⚠ Low scan match ({matchPct:F0}%) — detection likely DRIFTED off the wall. " +
                "Reject, then: click nearer the middle of a clean wall run, lower the Search radius, "
                + "or restart with 'Reset cloud alignment'.");
        else
            Panel!.SetStatus("Orange = the wall (pending). Choose thickness below, then Accept (or Reject).");
    }

    /// <summary>Horizontal distance (mm) from the click to the detected wall centerline —
    /// a quick drift indicator (large = the wall is running away from where you clicked).</summary>
    private static double ClickToWallXYmm(Core.Point3D click, Core.WallGeometry w)
    {
        double abx = w.End.X - w.Start.X, aby = w.End.Y - w.Start.Y;
        double len2 = abx * abx + aby * aby;
        double t = len2 < 1e-9 ? 0
            : Math.Clamp(((click.X - w.Start.X) * abx + (click.Y - w.Start.Y) * aby) / len2, 0, 1);
        double dx = click.X - (w.Start.X + abx * t);
        double dy = click.Y - (w.Start.Y + aby * t);
        return Math.Sqrt(dx * dx + dy * dy) * 1000.0;
    }

    /// <summary>
    /// Snaps the wall's direction to the building grid when enabled and a
    /// reference axis is known (an explicit panel angle, or the angle learned
    /// from the first accepted wall). Returns the wall unchanged otherwise.
    /// </summary>
    private WallGeometry ApplySnap(WallGeometry wall, Point3D click, UI.PanelSettings settings, out string note)
    {
        if (!settings.SnapEnabled) { note = "snap off"; return wall; }

        double? refRad = settings.BuildingAngleDeg.HasValue
            ? settings.BuildingAngleDeg.Value * Math.PI / 180.0
            : _buildingAngleRad;

        if (refRad == null) { note = "axis not set yet (1st wall defines it)"; return wall; }

        var r = OrthoSnap.Snap(wall, click, refRad.Value, SnapToleranceRad);
        note = r.Snapped
            ? $"snapped {r.DeltaDeg:+0.0;-0.0}° → axis"
            : $"off-axis {r.DeltaDeg:+0.0;-0.0}° (kept)";
        return r.Wall;
    }

    /// <summary>
    /// Gets the clicked point ON the point-cloud surface. In a 3D view a plain
    /// PickPoint returns a point on the work plane (the floor) rather than the
    /// wall the user sees — which shifts every detected wall. Picking the cloud
    /// directly and using its GlobalPoint gives the real surface point. Falls
    /// back to the work-plane pick only if the cloud isn't under the cursor.
    /// </summary>
    private static string _lastPickInfo = "";
    private static XYZ PickOnCloud(UIDocument uidoc, string prompt)
    {
        try
        {
            var r = uidoc.Selection.PickObject(ObjectType.PointOnElement, prompt);
            var gp = r?.GlobalPoint;
            if (gp != null) { _lastPickInfo = "click = cloud surface"; return gp; }
        }
        catch (Autodesk.Revit.Exceptions.OperationCanceledException) { throw; }
        catch { /* nothing on the cloud under the cursor — fall back */ }

        _lastPickInfo = "click = work-plane (fallback)";
        return uidoc.Selection.PickPoint(prompt);
    }

    private static void SetWorkPlane(Document doc, Level level)
    {
        using var tx = new Transaction(doc, "Scan to BIM – work plane");
        tx.Start();
        var plane = Plane.CreateByNormalAndOrigin(XYZ.BasisZ, new XYZ(0, 0, level.Elevation));
        doc.ActiveView.SketchPlane = SketchPlane.Create(doc, plane);
        tx.Commit();
    }

    /// <summary>
    /// Creates the detected wall as a REAL Revit Wall (measured-thickness type),
    /// shown in orange as a pending preview. Accept keeps it (optionally switching
    /// to the standard type); Reject / re-detect deletes it. So the element the
    /// user sees and keeps is always a Wall — never a generic-model placeholder.
    /// </summary>
    private void ShowPreview(Document doc, WallGeometry wall, Level level, WallType baseType, string confidence)
    {
        using (var tx = new Transaction(doc, "Scan to BIM – preview wall"))
        {
            tx.Start();
            ElementId typeId = WallBuilder.GetOrCreateMatchingType(doc, baseType, wall.Thickness);
            Wall w = WallBuilder.Create(doc, wall, typeId, level);
            var ogs = new OverrideGraphicSettings()
                .SetProjectionLineColor(PreviewColor)
                .SetSurfaceForegroundPatternColor(PreviewColor)
                .SetSurfaceTransparency(35);
            doc.ActiveView.SetElementOverrides(w.Id, ogs);
            _previewId = w.Id;
            tx.Commit();
        }
        _pendingWall = wall;
        Panel!.ShowPreview(wall, confidence);
        Panel.SetStatus("Orange = the wall (real Revit Wall, pending). Choose thickness option, then Accept to keep it.");
    }

    // ── Accept ────────────────────────────────────────────────────────────────

    private void Accept(UIApplication app)
    {
        var doc = app.ActiveUIDocument?.Document;
        if (doc == null || _pendingWall == null) return;

        var settings = Panel!.ReadSettings();
        if (settings == null) return;
        if (doc.GetElement(settings.LevelId) is not Level level)
        { Panel.SetStatus("Level not found — Refresh."); return; }

        bool useScan = Panel.PreviewUseScanThickness;
        string typeUsed = "(wall lost — re-detect)";
        if (_previewId == ElementId.InvalidElementId || doc.GetElement(_previewId) is not Wall)
        { Panel.SetStatus("No pending wall to accept — click Detect Wall first."); return; }

        using (var tx = new Transaction(doc, "Scan to BIM – keep wall"))
        {
            tx.Start();
            var w = (Wall)doc.GetElement(_previewId);
            // Preview was built at the measured (as-scan) thickness; switch to the
            // standard panel type only if the user chose "Standard size".
            if (!useScan) w.ChangeTypeId(settings.WallTypeId);
            typeUsed = doc.GetElement(w.GetTypeId()).Name;
            doc.ActiveView.SetElementOverrides(w.Id, new OverrideGraphicSettings()); // drop the orange
            tx.Commit();
        }

        // Auto mode: let the first accepted wall define the building grid that
        // later walls snap to.
        string gridNote = "";
        if (settings.BuildingAngleDeg == null && _buildingAngleRad == null)
        {
            double gdx = _pendingWall.End.X - _pendingWall.Start.X;
            double gdy = _pendingWall.End.Y - _pendingWall.Start.Y;
            if (gdx * gdx + gdy * gdy > 1e-9)
            {
                _buildingAngleRad = Math.Atan2(gdy, gdx);
                gridNote = $" Building grid locked at {_buildingAngleRad.Value * 180.0 / Math.PI:0.0}° — later walls will snap to it.";
            }
        }

        _previewId = ElementId.InvalidElementId;   // it's now a permanent wall, not a pending preview
        _pendingWall = null;
        _wallsCreated++;
        Panel.HidePreview();
        Panel.SetWallCount(_wallsCreated);
        Panel.SetStatus($"Wall kept on {level.Name} as '{typeUsed}'.{gridNote} Click Detect Wall for the next one.");
    }

    // ── Reject ────────────────────────────────────────────────────────────────

    private void Reject(UIApplication app)
    {
        var doc = app.ActiveUIDocument?.Document;
        if (doc == null) return;
        ClearPreview(doc);
        Panel!.HidePreview();
        Panel.SetStatus("Preview discarded. Click Detect Wall to try again.");
    }

    // ── Preview cleanup ───────────────────────────────────────────────────────

    private void ClearPreview(Document doc)
    {
        if (_previewId == ElementId.InvalidElementId && _debugIds.Count == 0) { _pendingWall = null; return; }
        using var tx = new Transaction(doc, "Scan to BIM – clear preview");
        tx.Start();
        DeletePreviewElement(doc);
        DirectShapePreview.Delete(doc, _debugIds);
        tx.Commit();
        _pendingWall = null;
    }

    private void DeletePreviewElement(Document doc)
    {
        if (_previewId != ElementId.InvalidElementId && doc.GetElement(_previewId) != null)
            doc.Delete(_previewId);
        _previewId = ElementId.InvalidElementId;
    }
}
