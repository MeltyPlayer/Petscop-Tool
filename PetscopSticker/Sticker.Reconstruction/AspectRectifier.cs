using Sticker.Core;
using Sticker.Geometry;

namespace Sticker.Reconstruction;

/// <summary>
/// Maps between aspect-rectified canonical HR texture coordinates and reference-template coordinates,
/// compensating for Petscop's ~22-24 deg downward camera pitch (~1.09x) while preserving the sticker's
/// intrinsic ~3:2 oval aspect ratio.
/// </summary>
public sealed class AspectRectifier
{
    public int HrWidth { get; }
    public int HrHeight { get; }
    public float Supersample { get; }
    public float PitchRectification { get; }
    public float TemplateHalfWidth { get; }
    public float TemplateHalfHeight { get; }

    public AspectRectifier(StickerTemplate template, float supersample = 4.0f, float? pitchRectification = null)
    {
        Supersample = supersample;
        PitchRectification = pitchRectification ?? CalibratedConstants.FrontFacePitchRectification;
        TemplateHalfWidth = template.HalfWidth;
        TemplateHalfHeight = template.HalfHeight;

        HrWidth = (int)MathF.Round(template.Width * supersample);
        HrHeight = (int)MathF.Round(template.Height * supersample * PitchRectification);
    }

    public (float U, float V) HrToTemplate(float hx, float hy)
    {
        float u = (hx - HrWidth * 0.5f) / Supersample;
        float v = (hy - HrHeight * 0.5f) / (Supersample * PitchRectification);
        return (u, v);
    }

    public (float Hx, float Hy) TemplateToHr(float u, float v)
    {
        float hx = u * Supersample + HrWidth * 0.5f;
        float hy = v * (Supersample * PitchRectification) + HrHeight * 0.5f;
        return (hx, hy);
    }
}

