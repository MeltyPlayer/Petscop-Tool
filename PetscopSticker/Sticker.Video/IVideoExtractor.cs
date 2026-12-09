namespace Sticker.Video;

public interface IVideoExtractor
{
    IReadOnlyList<Sticker.Core.YuvFrame> ExtractSegment(string videoPath, Sticker.Core.TimeWindow window);
}
