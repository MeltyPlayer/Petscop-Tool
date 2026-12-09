namespace Sticker.ForwardModel;

/// <summary>
/// Generates width-filtered single words, 2-word phrases, and URL candidates for PetscopWide matching.
/// </summary>
public static class CandidateGenerator
{
    private static readonly string[] BuiltInPetscopAndCoreWords =
    [
        "petscop", "care", "paul", "marvin", "tiara", "belle", "michael", "rainer", "windmill", "newmaker",
        "giftscop", "discovery", "garalina", "website", "sticker", "present", "birthday", "pages",
        "yourdiscovery", "discoverypages", "mywebsite", "yoursite", "quitter", "guardian", "rebecca",
        "the", "of", "and", "to", "a", "in", "for", "is", "on", "that", "by", "this", "with", "you", "it",
        "not", "or", "be", "are", "from", "at", "as", "your", "all", "have", "new", "more", "was", "we",
        "will", "home", "can", "us", "about", "if", "page", "my", "has", "search", "free", "but", "our",
        "one", "other", "do", "no", "time", "they", "site", "he", "up", "may", "what", "which", "their",
        "out", "use", "any", "there", "see", "only", "so", "his", "when", "here", "who", "web", "also",
        "now", "help", "get", "view", "online", "first", "been", "would", "how", "were", "me", "some",
        "these", "click", "its", "like", "than", "find", "back", "top", "had", "list", "name", "just",
        "over", "year", "day", "into", "two", "go", "visit", "check", "look", "open", "gift", "box",
        "room", "door", "key", "house", "school", "family", "remember", "born", "dead", "shadow", "monster",
        "secret", "hidden", "found", "note", "message", "letter", "read", "write", "inside", "outside",
        "years", "days", "left", "right", "under", "above", "hello", "goodbye", "welcome", "please", "thank"
    ];

    public static IReadOnlyList<string> Generate(
        string? wordlistPath = null,
        int minWidthPx = 38,
        int maxWidthPx = 116,
        int maxTwoWordBase = 200)
    {
        var baseWords = new List<string>();
        var seen = new HashSet<string>(StringComparer.Ordinal);

        void AddBase(string w)
        {
            string clean = w.Trim().ToLowerInvariant();
            if (clean.Length >= 1 && clean.Length <= 16 && clean.All(c => char.IsAsciiLetterOrDigit(c)))
            {
                if (seen.Add(clean)) baseWords.Add(clean);
            }
        }

        foreach (string w in BuiltInPetscopAndCoreWords) AddBase(w);

        if (!string.IsNullOrEmpty(wordlistPath) && File.Exists(wordlistPath))
        {
            foreach (string line in File.ReadLines(wordlistPath))
            {
                AddBase(line);
            }
        }

        var results = new List<string>();
        var resultSet = new HashSet<string>(StringComparer.Ordinal);

        void TryAdd(string cand)
        {
            int w = PetscopFontAtlas.MeasureWidth(cand);
            if (w >= minWidthPx && w <= maxWidthPx && resultSet.Add(cand))
            {
                results.Add(cand);
            }
        }

        foreach (string w in baseWords)
        {
            TryAdd(w);
            TryAdd($"{w}.com");
            TryAdd($"www.{w}.com");
            TryAdd($"{w}.net");
            TryAdd($"{w}.org");
            TryAdd($"www.{w}");
            TryAdd($"/{w}");
            TryAdd($"{w}.html");
        }

        int limit = Math.Min(maxTwoWordBase, baseWords.Count);
        for (int i = 0; i < limit; i++)
        {
            string w1 = baseWords[i];
            for (int j = 0; j < limit; j++)
            {
                string w2 = baseWords[j];
                TryAdd($"{w1} {w2}");
                TryAdd($"{w1}{w2}.com");
                TryAdd($"www.{w1}{w2}");
                TryAdd($"www.{w1}{w2}.com");
            }
        }

        return results;
    }
}

