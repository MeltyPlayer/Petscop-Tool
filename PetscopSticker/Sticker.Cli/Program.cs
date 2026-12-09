using Sticker.Core;
using Sticker.ForwardModel;
using Sticker.Geometry;
using Sticker.Geometry.Scene3D;
using Sticker.Reconstruction;
using Sticker.Video;

string repoRoot = FindRepoRoot() ?? Environment.CurrentDirectory;
string videoPath = Path.Combine(repoRoot, "Episodes", "Petscop 9.mp4");
string outDir = Path.Combine(repoRoot, "PetscopSticker", "out");
string? wordlistPath = null;
bool useScene3D = false;
bool useNnTexel = false;
bool useCrispOval = false;
float supersample = 4.0f;
float sigmaH = CalibratedConstants.HorizontalPsfSigma;
float sigmaV = CalibratedConstants.VerticalBleedSigma;
float tvLambda = 0.020f;
int mapIters = 90;

int positional = 0;
for (int i = 0; i < args.Length; i++)
{
    if (args[i] == "--wordlist" && i + 1 < args.Length)
    {
        wordlistPath = args[++i];
    }
    else if (args[i] == "--3d")
    {
        useScene3D = true;
    }
    else if (args[i] == "--nn-texel")
    {
        useNnTexel = true;
    }
    else if (args[i] == "--crisp-oval")
    {
        useCrispOval = true;
    }
    else if (args[i] == "--supersample" && i + 1 < args.Length &&
             float.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture, out float ss))
    {
        supersample = Math.Clamp(ss, 2.0f, 12.0f);
    }
    else if (args[i] == "--sigma-h" && i + 1 < args.Length &&
             float.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture, out float shVal))
    {
        sigmaH = Math.Clamp(shVal, 0.2f, 3.5f);
    }
    else if (args[i] == "--sigma-v" && i + 1 < args.Length &&
             float.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture, out float svVal))
    {
        sigmaV = Math.Clamp(svVal, 0.0f, 2.0f);
    }
    else if (args[i] == "--tv" && i + 1 < args.Length &&
             float.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture, out float tvVal))
    {
        tvLambda = Math.Clamp(tvVal, 0.0f, 0.1f);
    }
    else if (args[i] == "--iters" && i + 1 < args.Length &&
             int.TryParse(args[++i], System.Globalization.CultureInfo.InvariantCulture, out int itVal))
    {
        mapIters = Math.Clamp(itVal, 10, 600);
    }
    else if (!args[i].StartsWith("--"))
    {
        if (positional == 0) videoPath = args[i];
        else if (positional == 1) outDir = args[i];
        positional++;
    }
}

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
if (useScene3D)
{
    Console.WriteLine("Calibrating 3D pinhole camera & room floor (Option A)...");
    float appWidthPx = template.OvalRadiusX * 2.0f;
    float junctionY = Scene3DCalibrator.DetectFloorJunctionY(anchorFrame, anchorX, anchorY);
    Camera3DModel camModel = Scene3DCalibrator.Calibrate(anchorFrame, anchorX, anchorY, appWidthPx, aligned);
    Console.WriteLine($"  Calibrated Camera3D: fov={camModel.FovDegrees:F2} deg, pitch={camModel.PitchDegrees:F2} deg, zFloor={camModel.ZFloor:F3} (junctionY={junctionY:F1})");

    var sceneTracker = new Scene3DTracker(camModel, anchorFrame, anchorX, anchorY, appWidthPx, junctionY);
    Scene3DResult sceneRes = sceneTracker.TrackSequence(allFrames, template, aligned, appWidthPx);
    Console.WriteLine($"  Scene3D tracked {sceneRes.AlignedFrames.Count} / {sceneRes.TotalFrames} frames (recovered {sceneRes.RecoveredGapFrames} occluded/gap frames, meanFloorNCC={sceneRes.MeanFloorNcc:F4})");
    aligned = sceneRes.AlignedFrames.ToList();
}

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

var rectifier = new AspectRectifier(template, supersample: supersample);
var drizzle = new DrizzleReconstructor();
Console.WriteLine($"Running Drizzle on rectified {rectifier.HrWidth}x{rectifier.HrHeight} grid...");
ReconstructionResult drizResult = drizzle.Reconstruct(weighted, template, rectifier, out float[] avgPullY);

var solver = new MapSuperResolver(sigmaH, sigmaV);
float[] mapSrY;
if (useCrispOval)
{
    Console.WriteLine($"Running CrispOvalRefiner (bundle-adjusting shifts, PSF, and sharpness reweighting; tv={tvLambda:F4}, iters={mapIters})...");
    var refiner = new CrispOvalRefiner();
    CrispOvalResult crispRes = refiner.RefineAndReconstruct(
        weighted, template, rectifier, avgPullY,
        initSigmaH: sigmaH, initSigmaV: sigmaV, tvLambda: tvLambda, mapIterations: mapIters, outerCycles: 2);
    weighted = crispRes.RefinedFrames;
    sigmaH = crispRes.CalibratedSigmaH;
    sigmaV = crispRes.CalibratedSigmaV;
    solver = new MapSuperResolver(sigmaH, sigmaV);
    drizResult = drizzle.Reconstruct(weighted, template, rectifier, out avgPullY);
    mapSrY = crispRes.FinalHrY;

    var b = crispRes.BeforeMetrics;
    var a = crispRes.AfterMetrics;
    Console.WriteLine($"  CrispOval calibrated PSF: sigmaH={sigmaH:F2}, sigmaV={sigmaV:F2}");
    Console.WriteLine($"  Oval edge BEFORE -> ringMin={b.RingMinLuma:F4}, contrast={b.RingContrast:F4}, maxSlope={b.EdgeMaxSlopePerVideoPx:F4}, width={b.TransitionWidthVideoPx:F1}px, ringRMSE={b.MeanRingObsRmse:F5}");
    Console.WriteLine($"  Oval edge AFTER  -> ringMin={a.RingMinLuma:F4}, contrast={a.RingContrast:F4}, maxSlope={a.EdgeMaxSlopePerVideoPx:F4}, width={a.TransitionWidthVideoPx:F1}px, ringRMSE={a.MeanRingObsRmse:F5}");
}
else
{
    Console.WriteLine($"Running physically ordered sensor-space MAP-SR (Adam, {mapIters} iterations, sigmaH={sigmaH:F2}, sigmaV={sigmaV:F2}, tv={tvLambda:F4})...");
    mapSrY = solver.Solve(weighted, template, rectifier, avgPullY, iterations: mapIters, tvLambda: tvLambda);
}

YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "avg_pull_Y.png"), drizResult.Width, drizResult.Height, avgPullY);
YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "drizzle_Y.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleY);
YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "drizzle_rgb.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleY, drizResult.Cb, drizResult.Cr);
YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "map_sr_Y.png"), drizResult.Width, drizResult.Height, mapSrY);
YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "map_sr_rgb.png"), drizResult.Width, drizResult.Height, mapSrY, drizResult.Cb, drizResult.Cr);

float maxDrizW = drizResult.DrizzleWeight.Max();
PngWriter.SaveGrayscaleNormalized(Path.Combine(outDir, "drizzle_weights.png"), drizResult.Width, drizResult.Height, drizResult.DrizzleWeight, 0.0f, Math.Max(maxDrizW, 1e-4f));

// Step 4: Orthogonal rectification + PetscopWide forward-model matching
var ortho = OrthoRectifier.Estimate(mapSrY, drizResult.Cb, drizResult.Cr, drizResult.Width, drizResult.Height);
float[] orthoY = ortho.RectifyPlane(mapSrY);
float[] orthoCb = ortho.RectifyPlane(drizResult.Cb);
float[] orthoCr = ortho.RectifyPlane(drizResult.Cr);
Console.WriteLine($"OrthoRectifier estimated ribbon slopeV={ortho.SlopeV:F4} ({MathF.Atan(ortho.SlopeV) * 180 / MathF.PI:F2} deg), text slopeH={ortho.SlopeH:F4} ({MathF.Atan(ortho.SlopeH) * 180 / MathF.PI:F2} deg)");
YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "ortho_map_sr_Y.png"), ortho.Width, ortho.Height, orthoY);
YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "ortho_map_sr_rgb.png"), ortho.Width, ortho.Height, orthoY, orthoCb, orthoCr);

if (useNnTexel)
{
    Console.WriteLine("Sweeping discrete nearest-neighbor texel lattices via held-out CV...");
    var nnSolver = new NearestNeighborTexelSolver(solver);
    TexelReconstructionResult nnRes = nnSolver.SweepAndSolve(weighted, template, rectifier, ortho, ovalWorldWidthHr: 86.0f * supersample, ovalWorldHeightHr: 61.0f * supersample);
    var cfg = nnRes.Config;
    Console.WriteLine($"  Best discrete NN lattice: texGrid={cfg.TexWidth}x{cfg.TexHeight}, ovalTex~={cfg.OvalTexWidth}x{cfg.OvalTexHeight}, pitch=({cfg.PitchX:F2},{cfg.PitchY:F2}), phase=({cfg.PhaseX:F2},{cfg.PhaseY:F2})");
    Console.WriteLine($"  Train RMSE={nnRes.TrainRmse:F5}, HeldOut RMSE={nnRes.HeldOutRmse:F5}, HeldOut NCC={nnRes.HeldOutNcc:F4}");
    Console.WriteLine("  Top coarse candidates (held-out RMSE):");
    foreach (var cand in nnRes.TopCandidates.Take(8))
    {
        Console.WriteLine($"    pitch={cand.Config.PitchX,5:F2} (oval~{cand.Config.OvalTexWidth,2}x{cand.Config.OvalTexHeight,2}) phase=({cand.Config.PhaseX:F2},{cand.Config.PhaseY:F2}) -> RMSE={cand.HeldOutRmse:F5}, NCC={cand.HeldOutNcc:F4}");
    }

    YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "nn_texel_Y.png"), cfg.TexWidth, cfg.TexHeight, nnRes.TexelY);
    YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "nn_texel_rgb.png"), cfg.TexWidth, cfg.TexHeight, nnRes.TexelY, nnRes.TexelCb, nnRes.TexelCr);
    YuvColorizer.SaveStretchedGray(Path.Combine(outDir, "nn_ortho_4x_Y.png"), ortho.Width, ortho.Height, nnRes.Ortho4xY);
    YuvColorizer.SaveStretchedRgb(Path.Combine(outDir, "nn_ortho_4x_rgb.png"), ortho.Width, ortho.Height, nnRes.Ortho4xY, nnRes.Ortho4xCb, nnRes.Ortho4xCr);

    orthoY = nnRes.Ortho4xY;
}

IReadOnlyList<string> candidates = CandidateGenerator.Generate(wordlistPath);
Console.WriteLine($"Running PetscopWide forward-model search over {candidates.Count} width-filtered candidates...");
var matcher = new LineMatcher();
(LineSearchResult l1Res, LineSearchResult l2Res) = matcher.Search(orthoY, ortho.Width, ortho.Height, candidates, topK: 10);

Console.WriteLine($"Line 1 (mean={l1Res.MeanScore:F4}, std={l1Res.StdScore:F4}, topZ={l1Res.TopZScore:F2}):");
foreach (var c in l1Res.TopCandidates.Take(8))
{
    Console.WriteLine($"  {c.Score:F4}  \"{c.Text}\"");
}

Console.WriteLine($"Line 2 (mean={l2Res.MeanScore:F4}, std={l2Res.StdScore:F4}, topZ={l2Res.TopZScore:F2}):");
foreach (var c in l2Res.TopCandidates.Take(8))
{
    Console.WriteLine($"  {c.Score:F4}  \"{c.Text}\"");
}

// Stage 2: Frame-space verification on top 3x3 pairs + 2 length-matched decoy pairs
var verifyPairs = new List<(string Line1, string Line2, bool IsDecoy)>();
foreach (var a in l1Res.TopCandidates.Take(3))
{
    foreach (var b in l2Res.TopCandidates.Take(3))
    {
        verifyPairs.Add((a.Text, b.Text, false));
    }
}
verifyPairs.Add(("zzzzzzzzzz", "xxxxxxxxxx", true));
verifyPairs.Add(("iiiiiiiiii", "llllllllll", true));

var verifier = new FrameSpaceVerifier();
IReadOnlyList<FrameVerifiedMatch> verified = verifier.VerifyPairs(verifyPairs, orthoY, ortho, weighted, template, rectifier, solver);
Console.WriteLine("Stage 2 raw-frame observation-space verification (top pairs vs decoys):");
foreach (var v in verified)
{
    string tag = v.IsDecoy ? "[DECOY]" : "       ";
    Console.WriteLine($"  {tag} NCC={v.FrameSpaceNcc:F4}, RMSE={v.FrameSpaceRmse:F4} | \"{v.Line1}\" / \"{v.Line2}\"");
}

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
