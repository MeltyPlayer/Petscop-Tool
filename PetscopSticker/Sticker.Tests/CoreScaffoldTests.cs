using Sticker.Core;

namespace Sticker.Tests;

public class CoreScaffoldTests
{
    [Fact]
    public void CalibratedConstants_MatchMeasuredVideoDimensions()
    {
        Assert.Equal(CalibratedConstants.NativeWidth * CalibratedConstants.ScaleFactor, CalibratedConstants.VideoWidth);
        Assert.Equal(CalibratedConstants.NativeHeight * CalibratedConstants.ScaleFactor, CalibratedConstants.VideoHeight);
        Assert.Equal(3, CalibratedConstants.StickerVisibilityWindows.Length);
    }

    [Fact]
    public void PngWriter_ProducesValidPngHeader()
    {
        string tmp = Path.Combine(Path.GetTempPath(), $"sticker_test_{Guid.NewGuid():N}.png");
        try
        {
            float[] data = [0.0f, 0.5f, 1.0f, 0.25f];
            PngWriter.SaveGrayscaleNormalized(tmp, 2, 2, data, 0.0f, 1.0f);
            byte[] bytes = File.ReadAllBytes(tmp);
            Assert.True(bytes.Length > 24);
            Assert.Equal(new byte[] { 137, 80, 78, 71, 13, 10, 26, 10 }, bytes[..8]);
        }
        finally
        {
            if (File.Exists(tmp)) File.Delete(tmp);
        }
    }
}
