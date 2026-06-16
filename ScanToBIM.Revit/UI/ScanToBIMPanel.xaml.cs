using System.Windows.Controls;
using Autodesk.Revit.DB;
using Autodesk.Revit.UI;
using ScanToBIM.Core;
using ComboBox = System.Windows.Controls.ComboBox;
using Visibility = System.Windows.Visibility;

namespace ScanToBIM.Revit.UI;

public sealed class PanelSettings
{
    public required ElementId LevelId    { get; init; }
    public required ElementId WallTypeId { get; init; }
    public ElementId?         CloudId    { get; init; }   // null = none selected
    public required double    HeightMm   { get; init; }
    public double             PrecisionMm { get; init; } = 25;
    public double             SearchRadiusM { get; init; } = 2.5;

    /// <summary>Expected wall width/thickness (mm) the user sets before detecting —
    /// the density detector searches for two faces this far apart.</summary>
    public double             ExpectedWidthMm { get; init; } = 230;

    /// <summary>How long a segment to build at the click (mm) — a short, reliable
    /// piece rather than the whole run.</summary>
    public double             SegmentLengthMm { get; init; } = 1500;

    /// <summary>Snap detected walls to the building's orthogonal axes.</summary>
    public bool               SnapEnabled { get; init; } = true;

    /// <summary>Explicit building-grid angle (degrees from model +X). Null = "auto":
    /// learn the grid from the first accepted wall.</summary>
    public double?            BuildingAngleDeg { get; init; }
}

public partial class ScanToBIMPanel : UserControl, IDockablePaneProvider
{
    private readonly List<ElementId> _levelIds    = new();
    private readonly List<ElementId> _wallTypeIds = new();
    private readonly List<ElementId> _cloudIds    = new();

    public ScanToBIMPanel() => InitializeComponent();

    public bool PreviewUseScanThickness => MatchScanRadio.IsChecked == true;

    public void SetupDockablePane(DockablePaneProviderData data)
    {
        data.FrameworkElement = this;
        data.InitialState = new DockablePaneState { DockPosition = DockPosition.Right };
    }

    // ── Called by the handler (UI thread) ────────────────────────────────────

    public void PopulateDocumentData(
        IList<(string Name, ElementId Id)> levels,
        IList<(string Name, ElementId Id)> wallTypes,
        IList<(string Name, ElementId Id)> pointClouds)
    {
        void Fill(ComboBox combo, IList<(string Name, ElementId Id)> items, List<ElementId> ids)
        {
            var selected = combo.SelectedIndex;
            combo.Items.Clear();
            ids.Clear();
            foreach (var (name, id) in items) { combo.Items.Add(name); ids.Add(id); }
            if (combo.Items.Count > 0)
                combo.SelectedIndex = selected >= 0 && selected < combo.Items.Count ? selected : 0;
        }
        Fill(LevelCombo,    levels,      _levelIds);
        Fill(WallTypeCombo, wallTypes,   _wallTypeIds);
        Fill(CloudCombo,    pointClouds, _cloudIds);
    }

    public PanelSettings? ReadSettings()
    {
        if (LevelCombo.SelectedIndex < 0 || WallTypeCombo.SelectedIndex < 0)
        {
            SetStatus("Select a level and wall type first (click Refresh).");
            return null;
        }
        if (!double.TryParse(HeightBox.Text, out double height) || height < 100 || height > 30000)
        {
            SetStatus("Wall height must be 100–30000 mm.");
            return null;
        }

        if (!double.TryParse(PrecisionBox.Text, out double precision) || precision < 5 || precision > 100)
            precision = 25;

        if (!double.TryParse(RadiusBox.Text, out double radius) || radius < 0.5 || radius > 10)
            radius = 2.5;

        if (!double.TryParse(ExpectedWidthBox.Text, out double width) || width < 40 || width > 1200)
        {
            SetStatus("Expected width must be 40–1200 mm.");
            return null;
        }
        if (!double.TryParse(SegmentLengthBox.Text, out double segLen) || segLen < 300 || segLen > 10000)
            segLen = 1500;

        double? buildingAngle = double.TryParse(BuildingAngleBox.Text?.Trim(), out double ba)
            ? ba : null;   // unparseable / "auto" / blank → learn from first wall

        return new PanelSettings
        {
            LevelId          = _levelIds[LevelCombo.SelectedIndex],
            WallTypeId       = _wallTypeIds[WallTypeCombo.SelectedIndex],
            CloudId          = CloudCombo.SelectedIndex >= 0 ? _cloudIds[CloudCombo.SelectedIndex] : null,
            HeightMm         = height,
            PrecisionMm      = precision,
            SearchRadiusM    = radius,
            ExpectedWidthMm  = width,
            SegmentLengthMm  = segLen,
            SnapEnabled      = SnapCheck.IsChecked == true,
            BuildingAngleDeg = buildingAngle,
        };
    }

    public void SetStatus(string message) => StatusText.Text = message;
    public void SetDiagnostics(string message) => DiagText.Text = message;

    public void ShowPreview(WallGeometry wall, string confidence)
    {
        PreviewThickness.Text  = $"Thickness:  {wall.Thickness * 1000:F0} mm";
        PreviewHeight.Text     = $"Height:     {wall.Height    * 1000:F0} mm";
        PreviewLength.Text     = $"Length:     {wall.Length    * 1000:F0} mm";
        PreviewConfidence.Text = $"Result: {confidence}";

        MatchScanText.Text = $"As per scan — {wall.Thickness * 1000:F0} mm "
                           + "(creates a wall type matched to this exact thickness)";
        string standardName = WallTypeCombo.SelectedItem?.ToString() ?? "Wall type above";
        StandardText.Text  = $"Standard size — \"{standardName}\"";
        MatchScanRadio.IsChecked = true;

        PreviewBox.Visibility = Visibility.Visible;
    }

    public void HidePreview()           => PreviewBox.Visibility = Visibility.Collapsed;
    public void SetWallCount(int count) => WallCountText.Text = $"Walls created this session: {count}";

    // ── Button clicks ─────────────────────────────────────────────────────────

    private void Refresh_Click(object sender, System.Windows.RoutedEventArgs e)  => App.Raise(RequestType.Refresh);
    private void ResetAlign_Click(object sender, System.Windows.RoutedEventArgs e) => App.Raise(RequestType.ResetAlign);
    private void SlabView_Click(object sender, System.Windows.RoutedEventArgs e) => App.Raise(RequestType.SetSlabView);
    private void Detect_Click(object sender, System.Windows.RoutedEventArgs e)   => App.Raise(RequestType.Detect);
    private void Diagnose_Click(object sender, System.Windows.RoutedEventArgs e) => App.Raise(RequestType.Diagnose);
    private void Accept_Click(object sender, System.Windows.RoutedEventArgs e)   => App.Raise(RequestType.Accept);
    private void Reject_Click(object sender, System.Windows.RoutedEventArgs e)   => App.Raise(RequestType.Reject);
}
