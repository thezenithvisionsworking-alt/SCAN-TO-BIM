namespace ScanToBIM.Core;

/// <summary>
/// Two opposing vertical surfaces that together form one wall, with a 0..1
/// confidence score used to decide whether to ask the user for confirmation.
/// </summary>
public sealed class CandidateWallPair
{
    public required PlaneCandidate FaceA { get; init; }
    public required PlaneCandidate FaceB { get; init; }

    /// <summary>Perpendicular distance between the two faces, in meters.</summary>
    public required double Thickness { get; init; }

    public required double Confidence { get; init; }
}
