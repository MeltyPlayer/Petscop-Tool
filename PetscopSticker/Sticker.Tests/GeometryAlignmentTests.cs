using Sticker.Core;
using Sticker.Geometry;
using Sticker.Video;

namespace Sticker.Tests;

public class GeometryAlignmentTests
{
    [Fact]
    public void MultiScaleDetector_And_HomographyTracker_RecoverSubpixelShiftAndSpotlight()
    {
        // Build a synthetic 960x720 frame with a distinct oval sticker + purple vertical ribbon
        var refFrame = CreateSyntheticFrame(cx: 340.0f, cy: 450.0f, sx: 1.0f, sy: 1.0f, gradX: 0.0f, bias: 0.0f);
        var template = StickerTemplate.FromReferenceFrame(refFrame, 340.0f, 450.0f);

        // Move sticker to right side of screen (x=660, y=420) with scale=0.85, spotlight tilt, and occluder bar!
        const float targetX = 660.37f;
        const float targetY = 420.64f;
        const float targetScale = 0.85f;
        var movedFrame = CreateSyntheticFrame(
            cx: targetX, cy: targetY,
            sx: targetScale, sy: targetScale,
            gradX: 0.04f, bias: 0.03f,
            addCensorBoxAboveY: 380);

        var detector = new MultiScaleStickerDetector(template);
        CoarseDetection? coarse = detector.Detect(movedFrame, minNcc: 0.55f);
        Assert.NotNull(coarse);
        Assert.InRange(coarse.Value.CenterX, targetX - 8.0f, targetX + 8.0f);
        Assert.InRange(coarse.Value.CenterY, targetY - 8.0f, targetY + 8.0f);

        var tracker = new HomographyTracker(template);
        AlignedFrame? aligned = tracker.Align(movedFrame, coarse.Value);
        Assert.NotNull(aligned);

        Assert.InRange((float)aligned.Homography[2], targetX - 0.45f, targetX + 0.45f);
        Assert.InRange((float)aligned.Homography[5], targetY - 0.45f, targetY + 0.45f);
        (float localSx, _) = HomographyTracker.GetLocalScale(aligned.Homography);
        Assert.InRange(localSx, targetScale - 0.03f, targetScale + 0.03f);
        Assert.True(aligned.NccScore > 0.90f);
    }

    [Fact]
    public void RealVideoAlignment_TracksMovingStickerFramesInPetscop9()
    {
        string? repoRoot = FindRepoRoot();
        string videoPath = repoRoot is null ? string.Empty : Path.Combine(repoRoot, "Episodes", "Petscop 9.mp4");
        if (!File.Exists(videoPath)) return;

        var extractor = new FfmpegYuvFrameExtractor();
        IReadOnlyList<YuvFrame> frames = extractor.ExtractSegment(videoPath, new TimeWindow("segB_sample", 490.7, 0.7));
        Assert.True(frames.Count >= 15);

        // At t=490.7s, sticker center is near (187, 498)
        var template = StickerTemplate.FromReferenceFrame(frames[0], 187.0f, 498.0f);
        var detector = new MultiScaleStickerDetector(template);
        var tracker = new HomographyTracker(template);

        var alignedList = new List<AlignedFrame>();
        foreach (YuvFrame f in frames)
        {
            CoarseDetection? det = detector.Detect(f, minNcc: 0.65f);
            if (det is null) continue;
            AlignedFrame? af = tracker.Align(f, det.Value);
            if (af is not null) alignedList.Add(af);
        }

        Assert.True(alignedList.Count >= 10, $"Expected >= 10 aligned frames, got {alignedList.Count}");
        IReadOnlyList<AlignedFrame> weighted = FrameDeduplicatorAndWeighter.DeduplicateAndWeight(alignedList);
        Assert.True(weighted.Count >= 10);
        Assert.All(weighted, w => Assert.True(w.Weight > 0.0f));
    }

    private static string? FindRepoRoot()
    {
        DirectoryInfo? dir = new(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Episodes", "Petscop 9.mp4"))) return dir.FullName;
            dir = dir.Parent;
        }
        return null;
    }

    [Fact]
    public void Deduplicator_CollapsesStaticClusterAndBalancesPhaseWeights()
    {
        var frame = CreateSyntheticFrame(340, 450, 1.0f, 1.0f, 0, 0);
        var list = new List<AlignedFrame>();
        // 10 identical frames at phase (0, 0)
        for (int i = 0; i < 10; i++)
        {
            var f = new YuvFrame(100 + i, "segB", 0, 'P', 500, frame.Width, frame.Height, frame.Y, frame.Cb, frame.Cr);
            list.Add(new AlignedFrame(f, [1, 0, 300.1, 0, 1, 400.1, 0, 0], 1, 0, 0, 0, 0.95f, 0.03f, 0.98f, 1));
        }
        // 1 moving frame at a distinct phase
        var fm = new YuvFrame(200, "segA", 0, 'I', 2000, frame.Width, frame.Height, frame.Y, frame.Cb, frame.Cr);
        list.Add(new AlignedFrame(fm, [1, 0, 301.4, 0, 1, 401.6, 0, 0], 1, 0, 0, 0, 0.95f, 0.03f, 0.98f, 1));

        IReadOnlyList<AlignedFrame> result = FrameDeduplicatorAndWeighter.DeduplicateAndWeight(list);
        Assert.Equal(2, result.Count);
    }

    private static YuvFrame CreateSyntheticFrame(
        float cx, float cy, float sx, float sy, float gradX, float bias, int addCensorBoxAboveY = -1)
    {
        int w = CalibratedConstants.VideoWidth;
        int h = CalibratedConstants.VideoHeight;
        float[] y = new float[w * h];
        float[] cb = new float[(w / 2) * (h / 2)];
        float[] cr = new float[(w / 2) * (h / 2)];

        Array.Fill(y, 0.12f);

        for (int py = 0; py < h; py++)
        {
            float v = (py - cy) / sy;
            for (int px = 0; px < w; px++)
            {
                float u = (px - cx) / sx;
                float val = 0.25f;
                // Purple vertical ribbon on left of sticker
                if (u >= -35.0f && u <= -18.0f && MathF.Abs(v) < 60.0f)
                {
                    val = 0.16f;
                }

                float rn = (u / 43.0f) * (u / 43.0f) + (v / 28.0f) * (v / 28.0f);
                if (rn <= 1.15f && rn >= 0.72f)
                {
                    val = 0.02f; // black border ring
                }
                else if (rn < 0.72f)
                {
                    val = 0.45f; // white sticker background
                    if (MathF.Abs(u) < 28.0f && (MathF.Abs(v + 5.0f) < 3.0f || MathF.Abs(v - 6.0f) < 3.0f))
                    {
                        val = 0.22f; // synthetic two text bands
                    }
                }

                float light = 1.0f + gradX * (u / 43.0f);
                y[py * w + px] = Math.Clamp(val * light + bias, 0.0f, 1.0f);
            }
        }

        // Apply realistic calibrated game blur first, then post-edit censor box (matching Petscop 9.mp4)
        y = StickerTemplate.GaussianBlur(y, w, h, 1.05f);
        if (addCensorBoxAboveY > 0)
        {
            for (int py = 0; py < Math.Min(addCensorBoxAboveY, h); py++)
            {
                Array.Fill(y, 0.0f, py * w, w);
            }
        }
        return new YuvFrame(0, "synth", 0.0, 'I', 1000, w, h, y, cb, cr);
    }
}
