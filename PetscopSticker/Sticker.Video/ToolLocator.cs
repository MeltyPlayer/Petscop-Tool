namespace Sticker.Video;

/// <summary>
/// Locates native ffmpeg.exe / ffprobe.exe binaries, resolving through pyenv-win shims if needed.
/// </summary>
public static class ToolLocator
{
    public static string FindExecutable(string toolName)
    {
        string exeName = toolName.EndsWith(".exe", StringComparison.OrdinalIgnoreCase)
            ? toolName
            : $"{toolName}.exe";

        // 1. Check pyenv-win real version binaries first so we never invoke .bat shims
        //    (batch shims corrupt arguments containing '%').
        string userProfile = Environment.GetFolderPath(Environment.SpecialFolder.UserProfile);
        string pyenvVersions = Path.Combine(userProfile, ".pyenv", "pyenv-win", "versions");
        if (Directory.Exists(pyenvVersions))
        {
            foreach (string dir in Directory.EnumerateDirectories(pyenvVersions))
            {
                string candidate = Path.Combine(dir, "Scripts", exeName);
                if (File.Exists(candidate))
                {
                    return candidate;
                }
            }
        }

        // 2. Search PATH for .exe directly.
        string? pathEnv = Environment.GetEnvironmentVariable("PATH");
        if (!string.IsNullOrEmpty(pathEnv))
        {
            foreach (string segment in pathEnv.Split(Path.PathSeparator, StringSplitOptions.RemoveEmptyEntries))
            {
                string trimmed = segment.Trim('"');
                string candidate = Path.Combine(trimmed, exeName);
                if (File.Exists(candidate))
                {
                    return candidate;
                }
            }
        }

        throw new FileNotFoundException($"Could not locate '{exeName}' in pyenv-win or PATH.");
    }
}
