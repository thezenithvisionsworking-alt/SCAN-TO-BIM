namespace ScanToBIM.Core;

/// <summary>
/// Reads wall faces out of a set of perpendicular distances (each point/cell's
/// signed distance to the traced/grown line). The two faces of a wall show up as
/// the two strongest density peaks in that 1-D distribution. Used by the
/// two-click <see cref="LineWallFitter"/> to measure wall thickness from a trace.
/// </summary>
public static class FaceFinder
{
    public readonly record struct Peak(double D, double Score);

    /// <summary>
    /// Density peaks in the perpendicular-distance distribution over
    /// [-half, +half] (metres). Peaks nearer 0 (where the user clicked) score
    /// higher, so the wall the user pointed at wins over neighbours in range.
    /// </summary>
    public static List<Peak> FindPeaks(IReadOnlyList<double> perpDistances, double half, double bin = 0.005)
    {
        int n = (int)(2 * half / bin) + 1;
        if (n < 3) return new List<Peak>();

        var hist = new int[n];
        foreach (double d in perpDistances)
        {
            int b = (int)((d + half) / bin);
            if (b >= 0 && b < n) hist[b]++;
        }

        var sm = new double[n];
        for (int i = 0; i < n; i++)
            sm[i] = (hist[Math.Max(0, i - 1)] + hist[i] + hist[Math.Min(n - 1, i + 1)]) / 3.0;

        double maxV = sm.Max();
        if (maxV <= 0) return new List<Peak>();

        var peaks = new List<Peak>();
        double floor = Math.Max(2.0, 0.25 * maxV);
        for (int i = 1; i < n - 1; i++)
        {
            if (sm[i] >= sm[i - 1] && sm[i] >= sm[i + 1] && sm[i] >= floor)
            {
                double d = -half + (i + 0.5) * bin;
                double score = sm[i] / (1.0 + Math.Abs(d) / 0.1);
                if (peaks.Count > 0 && Math.Abs(peaks[^1].D - d) < 0.03)
                {
                    if (score > peaks[^1].Score) peaks[^1] = new Peak(d, score);
                }
                else peaks.Add(new Peak(d, score));
            }
        }
        return peaks;
    }

    /// <summary>
    /// Picks the two peaks that form a wall: the strongest peak plus the strongest
    /// partner separated from it by a valid wall thickness.
    /// </summary>
    public static bool TryPickPair(List<Peak> peaks, double minThick, double maxThick, out double dA, out double dB)
    {
        dA = dB = 0;
        var ordered = peaks.OrderByDescending(p => p.Score).ToList();
        foreach (var best in ordered)
        {
            Peak? partner = null;
            foreach (var other in ordered)
            {
                double gap = Math.Abs(other.D - best.D);
                if (gap < minThick || gap > maxThick) continue;
                if (partner == null || other.Score > partner.Value.Score) partner = other;
            }
            if (partner != null)
            {
                dA = best.D;
                dB = partner.Value.D;
                return true;
            }
        }
        return false;
    }
}
