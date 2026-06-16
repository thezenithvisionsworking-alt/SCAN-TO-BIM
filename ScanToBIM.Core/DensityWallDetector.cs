namespace ScanToBIM.Core;

public sealed class DensityWallResult
{
    public WallGeometry? Wall { get; init; }
    public bool SingleFace { get; init; }
    public double MatchPercent { get; init; }
    public double DirectionDeg { get; init; }
    public string Message { get; init; } = "";
    public string Debug { get; init; } = "";
    public bool Success => Wall != null;
}

/// <summary>
/// Density-based, width-constrained one-click wall detection.
///
/// The user gives the EXPECTED WALL WIDTH up front, which turns wall finding from
/// an open-ended fit into a constrained search the scan can answer reliably:
///
///   1. DIRECTION — rotate a "normal" through 0..180°. At each angle, project the
///      nearby points onto that normal and find the densest thin slice near the
///      click (weighted toward the click). The angle whose face is the sharpest,
///      densest line is the wall's normal — i.e. the wall direction. No free
///      plane fit, so clutter can't tilt it.
///   2. FACES — at that direction, the clicked face is the densest slice; the
///      second face is exactly the expected width away (whichever side has more
///      points). Thickness is the user's width by construction, so it never
///      guesses thickness or lands offset.
///   3. SHORT SEGMENT — build only a short stretch around the click (not the whole
///      run), clamped to where points actually exist, so it can't drift over
///      distance or overshoot into furniture.
/// </summary>
public static class DensityWallDetector
{
    public static DensityWallResult Detect(
        IReadOnlyList<Point3D> points, Point3D click,
        double widthM, double precisionM, double segmentLengthM,
        double angleStepDeg = 2.0,
        double minWidthM = 0.04, double maxWidthM = 1.2,
        int maxSample = 6000, int randomSeed = 1234)
    {
        if (points.Count < 25)
            return Fail($"Only {points.Count} scan points here — click directly on the wall surface.");
        if (widthM < minWidthM || widthM > maxWidthM)
            return Fail($"Expected width {widthM * 1000:F0} mm is out of range — set a sensible wall width.");

        var pts = Subsample(points, maxSample, randomSeed);
        double tol = Math.Max(precisionM, 0.01);
        double range = widthM + 0.4;   // perpendicular offset window around the click

        // 1. DIRECTION — coarse sweep, then refine around the best angle.
        double bestAng = 0, bestScore = -1, bestFaceA = 0;
        for (double aDeg = 0; aDeg < 180.0; aDeg += angleStepDeg)
        {
            var (score, faceA) = PeakNearClick(pts, click, aDeg * Math.PI / 180.0, tol, range);
            if (score > bestScore) { bestScore = score; bestAng = aDeg; bestFaceA = faceA; }
        }
        for (double aDeg = bestAng - angleStepDeg; aDeg <= bestAng + angleStepDeg + 1e-9; aDeg += 0.5)
        {
            double a = Norm180(aDeg);
            var (score, faceA) = PeakNearClick(pts, click, a * Math.PI / 180.0, tol, range);
            if (score > bestScore) { bestScore = score; bestAng = a; bestFaceA = faceA; }
        }
        if (bestScore <= 0)
            return Fail("No wall surface found at the click — try a different precision, or click on a clearer face.");

        double angRad = bestAng * Math.PI / 180.0;
        var normal = new Point3D(Math.Cos(angRad), Math.Sin(angRad), 0);
        var axis = new Point3D(-Math.Sin(angRad), Math.Cos(angRad), 0);

        double refineBand = Math.Max(tol * 2.5, 0.045);

        // 1b. REFINE DIRECTION by fitting the clicked face's points. The template
        // sweep is only accurate to ~0.5°, and over a long wall even that drifts the
        // ends off the scan. A line fit (2D PCA) through the actual face points,
        // constrained to stay within 20° of the template, snaps the angle onto the
        // scanned surface so the wall follows it along its whole length.
        double seed0 = RefineFace(pts, click, normal, bestFaceA, refineBand);
        var facePts0 = pts.Where(p => Math.Abs(Point3D.Dot(normal, p - click) - seed0) <= refineBand).ToList();
        if (facePts0.Count >= 12)
        {
            var dir = PrincipalDir2D(facePts0);
            if (Dot2(dir, axis) < 0) dir = new Point3D(-dir.X, -dir.Y, 0);
            if (Math.Abs(Dot2(dir, axis)) > Math.Cos(20 * Math.PI / 180.0))
            {
                axis = dir;
                normal = new Point3D(-axis.Y, axis.X, 0).Normalized();
            }
        }

        // 2. FACES via density PEAKS (local maxima) in the perpendicular profile.
        // A wall's two faces are the two strongest, well-separated density peaks.
        // Using PEAKS (not "first slice over a threshold") is what makes it ignore
        // the clicked face's own spread AND weak clutter between the faces, and lock
        // the second face where the point density is genuinely highest.
        // Range: from a thin wall up to a generous cap. The guide only LOOSELY caps
        // the far side (so it can't grab a wall across the room); it never sets the
        // lower bound and never biases the choice, so a guide that's way off can't
        // pull the second face too far out or exclude the real near one.
        double minThick = minWidthM;
        double maxThick = Math.Min(maxWidthM, Math.Max(0.6, widthM * 1.5));
        var hist = new PerpHistogram(pts, click, normal, maxThick + 0.1, tol);
        var peaks = DensityPeaks(hist, -(maxThick + 0.05), maxThick + 0.05, tol);
        if (peaks.Count == 0)
            return Fail("No dense wall surface found at the click — click on a clearer face.");

        // Clicked face = the peak nearest the click; snap it to its points' mean.
        var clickedPeak = peaks.OrderBy(p => Math.Abs(p.offset)).First();
        double clickedFace = RefineFace(pts, click, normal, clickedPeak.offset, refineBand);
        int facePeak = clickedPeak.height;
        int faceFloor = Math.Max(6, (int)(facePeak * 0.15));

        // Other face = the NEAREST dense peak across the gap. Score = density with a
        // strong NEARNESS weight, so the immediate opposite face wins over a farther
        // (even denser) surface. The typed width does NOT enter the score.
        (double offset, int height)? best = null;
        double bestFaceScore = 0;
        foreach (var pk in peaks)
        {
            double dist = Math.Abs(pk.offset - clickedFace);
            if (dist < minThick || dist > maxThick) continue;
            if (pk.height < faceFloor) continue;                 // must be a genuine face, not clutter
            double score = pk.height / (1.0 + dist / 0.2);        // nearest + dense wins; no width bias
            if (score > bestFaceScore) { bestFaceScore = score; best = pk; }
        }

        bool single;
        double centerOffset, faceB, thickness;
        if (best.HasValue)
        {
            // Found the other face → fit the wall BETWEEN the two faces, thickness
            // measured from where the two density peaks actually are.
            faceB = RefineFace(pts, click, normal, best.Value.offset, refineBand);
            thickness = Math.Abs(faceB - clickedFace);
            centerOffset = (clickedFace + faceB) / 2.0;
            single = false;
        }
        else
        {
            // No opposite peak in range → one-sided here. Use the guide width, body
            // toward the side with more points (the scan side), never the empty side.
            int sideSign = hist.CountBetween(clickedFace + minThick, clickedFace + maxThick)
                         >= hist.CountBetween(clickedFace - maxThick, clickedFace - minThick) ? 1 : -1;
            thickness = widthM;
            faceB = clickedFace + sideSign * widthM;
            centerOffset = clickedFace + sideSign * widthM / 2.0;
            single = true;
        }

        // 3. SHORT SEGMENT — extent of the face points along the wall, clamped.
        double faceBand = Math.Max(tol * 1.5, 0.03);
        var onWall = pts.Where(p =>
        {
            double d = Point3D.Dot(normal, p - click);
            return Math.Abs(d - clickedFace) <= faceBand || (!single && Math.Abs(d - faceB) <= faceBand);
        }).ToList();
        if (onWall.Count < 10)
            return Fail("Too few points on the wall face here — adjust the expected width or precision.");

        double half = segmentLengthM / 2.0;
        var (occLo, occHi) = ContiguousExtent(onWall, axis, click, half);
        double tLo = Math.Max(occLo, -half);
        double tHi = Math.Min(occHi, half);
        if (tHi - tLo < 0.2) { tLo = -Math.Min(half, 0.4); tHi = Math.Min(half, 0.4); }

        double minZ = double.MaxValue, maxZ = double.MinValue;
        foreach (var p in onWall) { if (p.Z < minZ) minZ = p.Z; if (p.Z > maxZ) maxZ = p.Z; }

        var center = click + normal * centerOffset;
        var wall = new WallGeometry
        {
            Start = (center + axis * tLo).WithZ(minZ),
            End = (center + axis * tHi).WithZ(minZ),
            Thickness = thickness,
            Height = maxZ - minZ,
            BaseElevation = minZ,
        };
        if (wall.Height < 0.4) return Fail($"Detected surface is only {wall.Height * 1000:F0} mm tall — not a wall.");

        double match = MatchPercent(pts, click, normal, clickedFace, faceB, single, thickness, tol);
        double dirDeg = Math.Atan2(axis.Y, axis.X) * 180.0 / Math.PI;

        return new DensityWallResult
        {
            Wall = wall,
            SingleFace = single,
            MatchPercent = match,
            DirectionDeg = dirDeg,
            Message = single
                ? $"One face found — used your {widthM * 1000:F0} mm width. {match:F0}% density match."
                : $"Wall measured at {thickness * 1000:F0} mm thick, {match:F0}% of face points matched within {precisionM * 1000:F0} mm.",
            Debug = single
                ? $"SINGLE · no 2nd-face peak in {minThick * 1000:F0}–{maxThick * 1000:F0} mm · guide width {thickness * 1000:F0} mm"
                : $"PAIR · t={thickness * 1000:F0} mm · face peaks {facePeak} & {best!.Value.height} pts",
        };
    }

    // ── direction scoring ──────────────────────────────────────────────────────

    /// <summary>
    /// For a candidate normal angle, returns the strength of the densest thin
    /// slice near the click (weighted toward the click) and its offset. The wall
    /// normal is the angle that maximises this — that's where a face shows up as a
    /// sharp, dense line instead of a smear.
    /// </summary>
    private static (double score, double faceOffset) PeakNearClick(
        IReadOnlyList<Point3D> pts, Point3D click, double angRad, double tol, double range)
    {
        var n = new Point3D(Math.Cos(angRad), Math.Sin(angRad), 0);
        var hist = new PerpHistogram(pts, click, n, range, tol);

        double best = 0, bestX = 0;
        for (double x = -range; x <= range + 1e-9; x += tol)
        {
            int c = hist.CountNear(x);
            double w = c / (1.0 + Math.Abs(x) / 0.5);   // mild bias toward the face nearest the click
            if (w > best) { best = w; bestX = x; }
        }
        return (best, bestX);
    }

    /// <summary>Binned signed perpendicular distances with O(1) windowed counts.</summary>
    private sealed class PerpHistogram
    {
        private readonly int[] _prefix;
        private readonly double _lo;
        private readonly double _bin;
        private readonly int _n;
        private readonly double _tol;

        public PerpHistogram(IReadOnlyList<Point3D> pts, Point3D origin, Point3D normal, double halfRange, double tol)
        {
            _tol = tol;
            _bin = tol;
            _lo = -halfRange - tol;
            double hi = halfRange + tol;
            _n = Math.Max(1, (int)((hi - _lo) / _bin) + 1);
            var hist = new int[_n];
            foreach (var p in pts)
            {
                double d = Point3D.Dot(normal, p - origin);
                int b = (int)((d - _lo) / _bin);
                if (b >= 0 && b < _n) hist[b]++;
            }
            _prefix = new int[_n + 1];
            for (int i = 0; i < _n; i++) _prefix[i + 1] = _prefix[i] + hist[i];
        }

        public int CountNear(double x)
        {
            int b0 = (int)((x - _tol - _lo) / _bin);
            int b1 = (int)((x + _tol - _lo) / _bin);
            b0 = Math.Clamp(b0, 0, _n);
            b1 = Math.Clamp(b1 + 1, 0, _n);
            return _prefix[b1] - _prefix[b0];
        }

        public int CountBetween(double a, double b)
        {
            int b0 = Math.Clamp((int)((a - _lo) / _bin), 0, _n);
            int b1 = Math.Clamp((int)((b - _lo) / _bin) + 1, 0, _n);
            return b1 <= b0 ? 0 : _prefix[b1] - _prefix[b0];
        }
    }

    // ── helpers ──────────────────────────────────────────────────────────────

    private static (double lo, double hi) ContiguousExtent(
        IReadOnlyList<Point3D> pts, Point3D axis, Point3D origin, double reach)
    {
        const double bin = 0.12;
        const int minPts = 2;
        const int maxGap = 2;
        var bins = new Dictionary<int, int>();
        foreach (var p in pts)
        {
            double t = Point3D.Dot(axis, p - origin);
            if (t < -reach - 1 || t > reach + 1) continue;
            int b = (int)Math.Floor(t / bin);
            bins[b] = bins.TryGetValue(b, out int c) ? c + 1 : 1;
        }
        if (bins.Count == 0) return (0, 0);
        bool Occ(int b) => bins.TryGetValue(b, out int c) && c >= minPts;

        int seed = 0;
        if (!Occ(seed))
        {
            for (int o = 1; o <= 4 && !Occ(seed); o++)
            {
                if (Occ(o)) seed = o; else if (Occ(-o)) seed = -o;
            }
        }
        int lo = seed, hi = seed;
        for (int b = seed - 1, gap = 0; gap <= maxGap; b--) { if (Occ(b)) { lo = b; gap = 0; } else gap++; }
        for (int b = seed + 1, gap = 0; gap <= maxGap; b++) { if (Occ(b)) { hi = b; gap = 0; } else gap++; }
        return (lo * bin, (hi + 1) * bin);
    }

    private static double Dot2(Point3D a, Point3D b) => a.X * b.X + a.Y * b.Y;

    /// <summary>Largest-eigenvector (principal) horizontal direction of a point set — the
    /// direction the points spread along, i.e. the wall's run.</summary>
    private static Point3D PrincipalDir2D(IReadOnlyList<Point3D> pts)
    {
        double cx = 0, cy = 0;
        foreach (var p in pts) { cx += p.X; cy += p.Y; }
        cx /= pts.Count; cy /= pts.Count;
        double sxx = 0, sxy = 0, syy = 0;
        foreach (var p in pts)
        {
            double dx = p.X - cx, dy = p.Y - cy;
            sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
        }
        double tr = sxx + syy;
        double det = sxx * syy - sxy * sxy;
        double bigEig = tr / 2 + Math.Sqrt(Math.Max(0, tr * tr / 4 - det));
        var dir = Math.Abs(sxy) > 1e-12
            ? new Point3D(bigEig - syy, sxy, 0)
            : (sxx >= syy ? new Point3D(1, 0, 0) : new Point3D(0, 1, 0));
        return dir.Normalized();
    }

    /// <summary>Mean perpendicular distance of the points within <paramref name="band"/> of an
    /// approximate face offset — the accurate face-centre, free of histogram bin error.</summary>
    private static double RefineFace(
        IReadOnlyList<Point3D> pts, Point3D click, Point3D normal, double approx, double band)
    {
        double sum = 0; int n = 0;
        foreach (var p in pts)
        {
            double d = Point3D.Dot(normal, p - click);
            if (Math.Abs(d - approx) <= band) { sum += d; n++; }
        }
        return n > 0 ? sum / n : approx;
    }

    /// <summary>
    /// Local maxima ("peaks") of the windowed point density across [lo, hi]. Each
    /// peak is a candidate wall face. A peak must clear 15% of the strongest peak
    /// in range (so faint clutter is dropped but a sparser back face survives), and
    /// peaks closer than ~2.5 bins are merged (keeping the taller).
    /// </summary>
    private static List<(double offset, int height)> DensityPeaks(
        PerpHistogram hist, double lo, double hi, double step)
    {
        var samples = new List<(double off, int h)>();
        for (double x = lo; x <= hi + 1e-9; x += step) samples.Add((x, hist.CountNear(x)));
        if (samples.Count < 3) return new List<(double, int)>();

        int maxH = 0;
        foreach (var s in samples) if (s.h > maxH) maxH = s.h;
        double floor = Math.Max(6, 0.15 * maxH);

        var peaks = new List<(double offset, int height)>();
        for (int i = 1; i < samples.Count - 1; i++)
        {
            var s = samples[i];
            if (s.h < floor || s.h < samples[i - 1].h || s.h < samples[i + 1].h) continue;
            if (peaks.Count > 0 && Math.Abs(peaks[^1].offset - s.off) < 2.5 * step)
            {
                if (s.h > peaks[^1].height) peaks[^1] = (s.off, s.h);
            }
            else peaks.Add((s.off, s.h));
        }
        return peaks;
    }

    private static double MatchPercent(
        IReadOnlyList<Point3D> pts, Point3D click, Point3D normal,
        double faceA, double faceB, bool single, double width, double tol)
    {
        int region = 0, matched = 0;
        foreach (var p in pts)
        {
            double d = Point3D.Dot(normal, p - click);
            double distA = Math.Abs(d - faceA);
            double distB = single ? double.MaxValue : Math.Abs(d - faceB);
            double dist = Math.Min(distA, distB);
            if (dist <= 0.10) { region++; if (dist <= tol) matched++; }
        }
        return region == 0 ? 0 : 100.0 * matched / region;
    }

    private static List<Point3D> Subsample(IReadOnlyList<Point3D> pts, int max, int seed)
    {
        if (pts.Count <= max) return new List<Point3D>(pts);
        var rng = new Random(seed);
        var idx = new int[pts.Count];
        for (int i = 0; i < idx.Length; i++) idx[i] = i;
        var result = new List<Point3D>(max);
        for (int i = 0; i < max; i++)
        {
            int j = i + rng.Next(idx.Length - i);
            (idx[i], idx[j]) = (idx[j], idx[i]);
            result.Add(pts[idx[i]]);
        }
        return result;
    }

    private static double Norm180(double deg)
    {
        while (deg < 0) deg += 180;
        while (deg >= 180) deg -= 180;
        return deg;
    }

    private static DensityWallResult Fail(string msg) => new() { Message = msg };
}
