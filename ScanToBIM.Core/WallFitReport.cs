namespace ScanToBIM.Core;

public sealed class ToleranceRow
{
    public required double ToleranceMm { get; init; }
    public required int MatchedPoints { get; init; }
    /// <summary>0..100, share of wall-region points within this tolerance of a face.</summary>
    public required double Percent { get; init; }
}

/// <summary>
/// Fit-quality report for a detected wall: how many of the scan points around
/// the wall actually lie on the fitted faces, at a range of tolerances.
/// Lets the user judge what precision setting their scan supports.
/// </summary>
public sealed class WallFitReport
{
    public required IReadOnlyList<ToleranceRow> Rows { get; init; }

    /// <summary>Scan points considered part of the wall region (near either face).</summary>
    public required int RegionPointCount { get; init; }

    /// <summary>RMS distance (mm) of matched points to their face, at the working precision.</summary>
    public required double RmsMm { get; init; }

    public required double UsedPrecisionMm { get; init; }

    /// <summary>Smallest tested tolerance that matches at least 95% of wall-region points.</summary>
    public double? RecommendedToleranceMm { get; init; }

    /// <summary>
    /// Every wall-region point's distance (mm) to its nearest face. Held so the
    /// UI can recompute the match percentage LIVE at any tolerance the user
    /// dials in, without touching the point cloud again.
    /// </summary>
    public required IReadOnlyList<double> RegionDistancesMm { get; init; }

    /// <summary>Points within (and percentage at) the given tolerance — instant, in-memory.</summary>
    public (int Matched, double Percent) MatchAt(double toleranceMm)
    {
        if (RegionDistancesMm.Count == 0) return (0, 0);
        int matched = 0;
        foreach (double d in RegionDistancesMm)
            if (d <= toleranceMm) matched++;
        return (matched, 100.0 * matched / RegionDistancesMm.Count);
    }
}
