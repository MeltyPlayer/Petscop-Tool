using Sticker.Core;
using Sticker.Geometry;
using Sticker.Reconstruction;
using Sticker.Video;

string repoRoot = FindRepoRoot() ?? Environment.CurrentDirectory;
string videoPath = args.Length >= 1
    ? args[0]
    : Path.Combine(repoRoot, "Episodes", "Petscop 9.mp4");
string outDir = args.Length >= 2
    ? args[1]
    : Path.Combine(repoRoot, "PetscopSticker", "out");

if (!File.Exists(videoPath))
{
    Console.Error.WriteLine($"Video not found: {videoPath}");
    return 1;
}

Directory.CreateDirectory(outDir);
Console.WriteLine($"Extracting visibility windows from: {videoPath}");

var extractor = new FfmpegYuvFrameExtractor();
var allFrames = new List<YuvFrame>();
foreach (TimeWindow win in CalibratedConstants.StickerVisibilityWindows)
{
    IReadOnlyList<YuvFrame> segFrames = extractor.ExtractSegment(videoPath, win);
    Console.WriteLine($"  {win.Name}: extracted {segFrames.Count} frames ({win.StartSeconds:F1}s + {win.DurationSeconds:F1}s)");
    allFrames.AddRange(segFrames);
}

// Build canonical template from clean close-up frame in segB (~490.7s, sticker near (187, 498))
YuvFrame? anchorFrame = allFrames.FirstOrDefault(f => f.SegmentName == "segB_open_and_censor" && f.PtsSeconds >= 490.68);
if (anchorFrame is null)
{
    Console.Error.WriteLine("Could not locate segB anchor frame.");
    return 1;
}

(float anchorX, float anchorY) = LocateInitialStickerCenter(anchorFrame);
Console.WriteLine($"Anchor frame #{anchorFrame.FrameIndex} (t={anchorFrame.PtsSeconds:F2}s) initial center=({anchorX:F1}, {anchorY:F1})");

var template = StickerTemplate.FromReferenceFrame(anchorFrame, anchorX, anchorY);
var detector = new MultiScaleStickerDetector(template);
var tracker = new HomographyTracker(template);

Console.WriteLine("Detecting and aligning sticker frames...");
var aligned = new List<AlignedFrame>();
foreach (YuvFrame f in allFrames)
{
    CoarseDetection? det = detector.Detect(f, minNcc: 0.65f);
    if (det is null) continue;
    AlignedFrame? af = tracker.Align(f, det.Value);
    if (af is not null) aligned.Add(af);
}

Console.WriteLine($"Aligned inliers before deduplication: {aligned.Count} / {allFrames.Count}");
IReadOnlyList<AlignedFrame> weighted = FrameDeduplicatorAndWeighter.DeduplicateAndWeight(aligned);
Console.WriteLine($"Frames after static deduplication: {weighted.Count}");

PhaseAuditReport audit = PhaseCoverageAuditor.Audit(weighted);
Console.WriteLine($"Phase coverage X (mod 3): [{string.Join(", ", audit.XMod3Bins)}]");
Console.WriteLine($"Phase coverage Y (mod 3): [{string.Join(", ", audit.YMod3Bins)}]");

if (weighted.Count < 5)
{
    Console.Error.WriteLine("Too few aligned frames for reconstruction.");
    return 1;
}

var rectifier = new AspectRectifier(template, supersample: 4.0f);
var drizzle = new DrizzleReconstructor();
Console.WriteLine($"Running Drizzle on rectified {rectifier.HrWidth}x{rectifier.HrHeight} grid...");
ReconstructionResult drizResult = drizzle.Reconstruct(weighted, template, rectifier, out float[] avgPullY);

Console.WriteLine("Running physically ordered sensor-space MAP-SR (Adam, 90 iterations)...");
var solver = new MapSuperResolver();
float[] mapSrY = solver.Solve(weighted, template, rectifier, avgPullY, iterations: 90, tvLambda: 0.020f);

YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "avg_pull_Y.png"), drizResult.Width, drizResult.Height, avgPullY);
YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "drizzle_Y.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleY);
YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "drizzle_rgb.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleY, drizResult.Cb, drizResult.Cr);
YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "map_sr_Y.png"), drizResult.Width, drizResult.Height, mapSrY);
YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "map_sr_rgb.png"), drizResult.Width, drizResult.Height, mapSrY, drizResult.Cb, drizResult.Cr);

float maxDrizW = drizResult.DrizzleWeight.Max();
PngWriter.SaveGrayscaleNormalized(Path.Combine(outDir, "drizzle_weights.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleWeight, 0.0f, Math.Max(maxDrizW, 1e-4f));

Console.WriteLine($"Saved outputs to {outDir}");
return 0;

static (float Cx, float Cy) LocateInitialStickerCenter(YuvFrame frame)
{
    double sumX = 0, sumY = 0;
    int count = 0;
    for (int y = 430; y <= 560; y++)
    {
        for (int x = 110; x <= 270; x++)
        {
            float luma = frame.Y[y * frame.Width + x];
            float cb = frame.SampleCbBilinear(x, y);
            float cr = frame.SampleCrBilinear(x, y);
            if (luma > 0.14f && luma < 0.45f && cb + cr > 0.02f)
            {
                sumX += x;
                sumY += y;
                count++;
            }
        }
    }
    return count > 50 ? ((float)(sumX / count), (float)(sumY / count)) : (187.0f, 498.0f);
}

static string? FindRepoRoot()
{
    DirectoryInfo? dir = new(AppContext.BaseDirectory);
    while (dir is not null)
    {
        if (File.Exists(Path.Combine(dir.FullName, "Episodes", "Petscop 9.mp4"))) return dir.FullName;
        dir = dir.Parent;
    }
    return null;
}
