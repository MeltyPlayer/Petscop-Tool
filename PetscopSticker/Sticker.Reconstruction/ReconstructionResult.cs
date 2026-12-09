namespace Sticker.Reconstruction;

public sealed record ReconstructionResult(
    int Width,
    int Height,
    float[] DrizzleY,
    float[] DrizzleWeight,
    float[] MapSrY,
    float[] Cb,
    float[] Cr);

