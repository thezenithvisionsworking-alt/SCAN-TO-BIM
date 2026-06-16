namespace ScanToBIM.Core;

public enum DetectionStatus
{
    /// <summary>High confidence — show the preview directly.</summary>
    AutoAccepted,

    /// <summary>A pair was found but confidence is marginal — let the user review it.</summary>
    NeedsReview,

    /// <summary>Surfaces were found but no trustworthy pair — ask the user to choose.</summary>
    Ambiguous,

    /// <summary>Nothing usable at this location.</summary>
    NotFound,
}

public sealed class DetectionResult
{
    public required DetectionStatus Status { get; init; }
    public WallGeometry? Wall { get; init; }
    public CandidateWallPair? Pair { get; init; }
    public IReadOnlyList<PlaneCandidate> Candidates { get; init; } = Array.Empty<PlaneCandidate>();
    public double Confidence { get; init; }
    public string Message { get; init; } = "";
}
