using System.Text;

namespace Robots;

static class ProgramFile
{
    static readonly Encoding Utf8 = new UTF8Encoding(false);
    public static Encoding Utf8WithBom { get; } = new UTF8Encoding(true);

    public static List<List<List<string>>> RequireCode(IProgram program, int groupCount = 1, int? filesPerGroup = null)
    {
        var code = program.Code ?? throw new InvalidOperationException("Program code was not generated.");

        if (!Program.IsValidIdentifier(program.Name, out string error))
            throw new ArgumentException($"Program {error}", nameof(program));

        if (code.Count != groupCount)
            throw new InvalidOperationException($"Expected {groupCount} program group(s), found {code.Count}.");

        for (int i = 0; i < code.Count; i++)
        {
            if (code[i].Count == 0)
                throw new InvalidOperationException($"Program group {i} contains no files.");

            if (filesPerGroup is int expected && code[i].Count != expected)
                throw new InvalidOperationException($"Expected {expected} file(s) in program group {i}, found {code[i].Count}.");
        }

        return code;
    }

    public static void ValidateFolder(string folder) => ArgumentException.ThrowIfNullOrWhiteSpace(folder);

    public static string CreateDirectory(string folder, string programName)
    {
        string path = Path.Combine(folder, programName);
        _ = Directory.CreateDirectory(path);
        return path;
    }

    public static void WriteText(string file, string text, Encoding? encoding = null)
    {
        if (encoding is null)
            File.WriteAllText(file, text);
        else
            File.WriteAllText(file, text, encoding);
    }

    public static void WriteCode(
        string file,
        IEnumerable<string> code,
        string lineEnding = "\r\n",
        Encoding? encoding = null,
        bool trailingNewline = false)
    {
        using StreamWriter writer = new(file, false, encoding ?? Utf8, 4096);
        bool first = true;

        foreach (var line in code)
        {
            if (!first)
                writer.Write(lineEnding);

            writer.Write(line);
            first = false;
        }

        if (trailingNewline)
            writer.Write(lineEnding);
    }
}

public static class PythonProgramFile
{
    public static void Save(IProgram program, string folder)
    {
        ProgramFile.ValidateFolder(folder);
        var code = ProgramFile.RequireCode(program, filesPerGroup: 1);
        string file = Path.Combine(folder, $"{program.Name}.py");
        ProgramFile.WriteCode(file, code[0][0], "\n");
    }
}
