namespace Sticker.Geometry;

public sealed record AlignedFrame(
    Sticker.Core.YuvFrame Frame,
    double[] Homography,
    float Gain,
    float GradU,
    float GradV,
    float Bias,
    float NccScore,
    float ResidualRmse,
    float InlierFraction,
    float Weight);

