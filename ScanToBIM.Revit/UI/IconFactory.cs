using System.Windows;
using System.Windows.Media;
using System.Windows.Media.Imaging;

namespace ScanToBIM.Revit.UI;

/// <summary>
/// Draws the ribbon button icon at runtime (WPF DrawingVisual → bitmap), so the
/// plugin ships no separate image files. Called on Revit's UI thread during
/// OnStartup.
/// </summary>
internal static class IconFactory
{
    public static ImageSource Wall(int size) => Render(size, DrawWall);

    private static ImageSource Render(int size, Action<DrawingContext, double> draw)
    {
        var visual = new DrawingVisual();
        using (DrawingContext dc = visual.RenderOpen())
            draw(dc, size);

        var bmp = new RenderTargetBitmap(size, size, 96, 96, PixelFormats.Pbgra32);
        bmp.Render(visual);
        bmp.Freeze();
        return bmp;
    }

    // ── Wall icon: an offset brick pattern ──────────────────────────────────
    private static void DrawWall(DrawingContext dc, double s)
    {
        var brick = new SolidColorBrush(Color.FromRgb(199, 92, 52));
        var mortar = new SolidColorBrush(Color.FromRgb(238, 232, 222));
        brick.Freeze();
        mortar.Freeze();

        dc.DrawRectangle(mortar, null, new Rect(0, 0, s, s));
        dc.PushClip(new RectangleGeometry(new Rect(0, 0, s, s)));

        const int rows = 4;
        double h = s / rows;
        double bw = s / 2.0;
        double gap = Math.Max(1.0, s * 0.05);

        for (int r = 0; r < rows; r++)
        {
            double y = r * h;
            double startX = (r % 2 == 0) ? 0 : -bw / 2;
            for (double x = startX; x < s; x += bw)
                dc.DrawRectangle(brick, null,
                    new Rect(x + gap, y + gap, bw - 2 * gap, h - 2 * gap));
        }

        dc.Pop();
    }
}
