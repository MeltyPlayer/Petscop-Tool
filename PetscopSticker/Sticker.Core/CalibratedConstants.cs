namespace Sticker.Core;

/// <summary>
/// Empirically calibrated video, rendering, and PSF constants measured from Petscop 9 (7:39-9:04).
/// </summary>
public static class CalibratedConstants
{
    public const int VideoWidth = 960;
    public const int VideoHeight = 720;

    public const int NativeWidth = 320;
    public const int NativeHeight = 240;
    public const int ScaleFactor = 3;

    public const int ChromaWidth = VideoWidth / 2;
    public const int ChromaHeight = VideoHeight / 2;

    public const double FramesPerSecond = 30.0;

    // TV/limited-range YUV420p normalization (censor box black measured at Y=16).
    public const float TvLumaOffset = 16.0f;
    public const float TvLumaScale = 219.0f;
    public const float TvChromaOffset = 128.0f;
    public const float TvChromaScale = 224.0f;
    public const byte CensorBoxRawLumaCeiling = 18;

    // Measured anisotropic PSF (video pixel units):
    // Horizontal interpolation from 320 -> 960; vertical 3x NN + minor H.264 bleed.
    public const float HorizontalPsfSigma = 1.05f;
    public const float VerticalBleedSigma = 0.40f;
    public const int VerticalScanlineCenterPhase = 1; // y % 3 == 1

    // Front-face perspective pitch (~22-24 deg) vertical rectification (~1.09x),
    // preserving the sticker's intrinsic ~3:2 oval shape rather than forcing 1:1 circularity.
    public const float FrontFacePitchRectification = 1.09f;

    // Minimum Y coordinate for coarse sticker detection to reject party hats near y~278.
    public const float CoarseDetectionMinY = 305.0f;
    public const float CoarseDetectionMaxY = 620.0f;

    public static readonly TimeWindow[] StickerVisibilityWindows =
    [
        new("segA_approach", 461.0, 10.0),
        new("segB_open_and_censor", 490.0, 16.0),
        new("segC_return", 540.0, 4.5),
    ];
}

/// <summary>
/// A contiguous video segment where the left present sticker is visible.
/// </summary>
public readonly record struct TimeWindow(string Name, double StartSeconds, double DurationSeconds);
