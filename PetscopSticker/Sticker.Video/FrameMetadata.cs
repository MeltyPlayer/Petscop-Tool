namespace Sticker.Video;

public readonly record struct FrameMetadata(int GlobalIndex, double PtsSeconds, int PacketSizeBytes, char PictType);
