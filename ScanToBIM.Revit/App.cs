using System.Reflection;
using Autodesk.Revit.Attributes;
using Autodesk.Revit.DB;
using Autodesk.Revit.UI;

namespace ScanToBIM.Revit;

/// <summary>
/// Plugin entry point. Builds the "Scan to BIM" ribbon tab with a single "Wall"
/// button that opens the dockable wall tool, and wires the ExternalEvent the
/// panel uses to run Revit API work on the UI thread.
/// </summary>
public class App : IExternalApplication
{
    public static readonly DockablePaneId PaneId =
        new(new Guid("1B4E6C2A-9D7F-4A3B-8E5C-0F1A2B3C4D5E"));

    private static RevitRequestHandler? _handler;
    private static ExternalEvent? _event;
    private static UI.ScanToBIMPanel? _panel;

    public Result OnStartup(UIControlledApplication application)
    {
        _handler = new RevitRequestHandler();
        _event = ExternalEvent.Create(_handler);
        _panel = new UI.ScanToBIMPanel();
        _handler.Panel = _panel;

        application.RegisterDockablePane(PaneId, "Scan to BIM — Wall", _panel);

        const string tab = "Scan to BIM";
        try { application.CreateRibbonTab(tab); } catch { /* already exists */ }
        var ribbonPanel = application.CreateRibbonPanel(tab, "Modeling");

        string asm = Assembly.GetExecutingAssembly().Location;

        var wallButton = new PushButtonData(
            "ScanToBIMWall", "Wall", asm, "ScanToBIM.Revit.ShowWallToolCommand")
        {
            ToolTip = "Wall — open the Scan to BIM panel, then click once on a scanned "
                    + "wall. RANSAC finds the two faces and creates the wall automatically.",
            LongDescription = "Detects walls in a linked point cloud using RANSAC vertical-plane "
                    + "fitting: one click samples the cloud, finds the opposing wall faces, "
                    + "measures thickness and length, and builds a native Revit wall.",
            LargeImage = UI.IconFactory.Wall(32),
            Image = UI.IconFactory.Wall(16),
        };

        ribbonPanel.AddItem(wallButton);

        return Result.Succeeded;
    }

    public Result OnShutdown(UIControlledApplication application)
    {
        _event?.Dispose();
        return Result.Succeeded;
    }

    /// <summary>Called by panel buttons and ribbon commands: queue a request and wake Revit.</summary>
    public static void Raise(RequestType request)
    {
        if (_handler == null || _event == null) return;
        _handler.MakeRequest(request);
        _event.Raise();
    }
}

[Transaction(TransactionMode.Manual)]
public class ShowWallToolCommand : IExternalCommand
{
    public Result Execute(ExternalCommandData commandData, ref string message, ElementSet elements)
    {
        var pane = commandData.Application.GetDockablePane(App.PaneId);
        pane.Show();
        App.Raise(RequestType.Refresh);
        return Result.Succeeded;
    }
}
