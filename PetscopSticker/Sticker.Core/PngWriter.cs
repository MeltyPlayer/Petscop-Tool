using System.Buffers.Binary;
using System.IO.Compression;

namespace Sticker.Core;

/// <summary>
/// Dependency-free 24-bit RGB PNG writer backed by BCL ZLibStream.
/// </summary>
public static class PngWriter
{
    private static readonly uint[] CrcTable = BuildCrcTable();

    public static void SaveRgb(string path, int width, int height, ReadOnlySpan<byte> rgb24)
    {
        if (rgb24.Length != width * height * 3)
        {
            throw new ArgumentException($"Expected {width * height * 3} RGB bytes, got {rgb24.Length}.", nameof(rgb24));
        }

        string? dir = Path.GetDirectoryName(path);
        if (!string.IsNullOrEmpty(dir))
        {
            Directory.CreateDirectory(dir);
        }

        using var fs = File.Create(path);
        fs.Write([137, 80, 78, 71, 13, 10, 26, 10]);

        Span<byte> ihdr = stackalloc byte[13];
        BinaryPrimitives.WriteInt32BigEndian(ihdr[0..4], width);
        BinaryPrimitives.WriteInt32BigEndian(ihdr[4..8], height);
        ihdr[8] = 8; // bit depth
        ihdr[9] = 2; // RGB
        ihdr[10] = 0;
        ihdr[11] = 0;
        ihdr[12] = 0;
        WriteChunk(fs, "IHDR"u8, ihdr);

        using var compressed = new MemoryStream();
        using (var zlib = new ZLibStream(compressed, CompressionLevel.Fastest, leaveOpen: true))
        {
            byte[] row = new byte[1 + width * 3];
            for (int y = 0; y < height; y++)
            {
                row[0] = 0; // filter None
                rgb24.Slice(y * width * 3, width * 3).CopyTo(row.AsSpan(1));
                zlib.Write(row);
            }
        }

        WriteChunk(fs, "IDAT"u8, compressed.ToArray());
        WriteChunk(fs, "IEND"u8, ReadOnlySpan<byte>.Empty);
    }

    public static void SaveGrayscaleNormalized(string path, int width, int height, ReadOnlySpan<float> values, float minVal, float maxVal)
    {
        float invRange = 1.0f / MathF.Max(maxVal - minVal, 1e-6f);
        byte[] rgb = new byte[width * height * 3];
        for (int i = 0; i < width * height; i++)
        {
            float norm = Math.Clamp((values[i] - minVal) * invRange, 0.0f, 1.0f);
            byte b = (byte)MathF.Round(norm * 255.0f);
            rgb[i * 3 + 0] = b;
            rgb[i * 3 + 1] = b;
            rgb[i * 3 + 2] = b;
        }
        SaveRgb(path, width, height, rgb);
    }

    private static void WriteChunk(Stream dst, ReadOnlySpan<byte> type, ReadOnlySpan<byte> data)
    {
        Span<byte> lenBytes = stackalloc byte[4];
        BinaryPrimitives.WriteInt32BigEndian(lenBytes, data.Length);
        dst.Write(lenBytes);
        dst.Write(type);
        dst.Write(data);

        uint crc = 0xFFFFFFFFu;
        crc = UpdateCrc(crc, type);
        crc = UpdateCrc(crc, data);
        crc ^= 0xFFFFFFFFu;

        Span<byte> crcBytes = stackalloc byte[4];
        BinaryPrimitives.WriteUInt32BigEndian(crcBytes, crc);
        dst.Write(crcBytes);
    }

    private static uint UpdateCrc(uint crc, ReadOnlySpan<byte> data)
    {
        foreach (byte b in data)
        {
            crc = CrcTable[(crc ^ b) & 0xFF] ^ (crc >> 8);
        }
        return crc;
    }

    private static uint[] BuildCrcTable()
    {
        uint[] table = new uint[256];
        for (uint n = 0; n < 256; n++)
        {
            uint c = n;
            for (int k = 0; k < 8; k++)
            {
                c = (c & 1) != 0 ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            table[n] = c;
        }
        return table;
    }
}
