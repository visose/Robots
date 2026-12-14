using System.Globalization;
using System.Security.Cryptography;
using System.Text;
using System.Text.Json;

namespace Robots;

public class LibraryItem
{
    public LibraryItem(string name)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(name);

        if (Path.GetFileName(name) != name || name.Contains('\\') || name.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0)
            throw new ArgumentException("Library name must be a file name.", nameof(name));

        Name = name;
    }

    public string Name { get; }
    public bool IsLocal { get; internal set; }
    internal string? OnlineSha { get; set; }
    internal string? DownloadedSha { get; set; }

    public bool IsOnline => OnlineSha is not null;
    public bool IsDownloaded => DownloadedSha is not null;
    public bool IsUpdateAvailable => IsOnline && (OnlineSha != DownloadedSha);
}

public class OnlineLibrary : IDisposable
{
    record FileDto(string Name, string Sha);

    static readonly JsonSerializerOptions JsonOptions = new() { PropertyNamingPolicy = JsonNamingPolicy.CamelCase };

    readonly HttpClient _http = new();
    public Dictionary<string, LibraryItem> Libraries { get; } = new(StringComparer.OrdinalIgnoreCase);
    public event Action? LibraryChanged;

    public OnlineLibrary()
    {
        var headers = _http.DefaultRequestHeaders;
        headers.Add("Accept", "application/vnd.github.v3+json");
        headers.Add("User-Agent", "request");
    }

    public Task UpdateLibrary() => UpdateLibrary(_http, RobotLibrary.OnlinePath, RobotLibrary.LocalPath);

    internal void SetLocalPath(string path)
    {
        Settings.Save(Settings.Load() with { LocalLibraryPath = path });
        LibraryChanged?.Invoke();
    }

    internal async Task UpdateLibrary(HttpClient http, string onlinePath, string localPath)
    {
        var installed = await Task.Run(() => ReadDiskLibraries(onlinePath, localPath));
        Libraries.Clear();

        foreach (var item in installed.Values)
            Libraries.Add(item.Name, item);

        await AddOnlineLibraries(http);
    }

    public async Task DownloadLibrary(LibraryItem library)
    {
        await DownloadLibrary(library, _http, RobotLibrary.OnlinePath);
        LibraryChanged?.Invoke();
    }

    internal static async Task DownloadLibrary(LibraryItem library, HttpClient http, string folder)
    {
        if (!library.IsUpdateAvailable)
            throw new ArgumentException("Library does not require update.", nameof(library));

        var staging = Path.Combine(folder, $".download-{Guid.NewGuid():N}");
        _ = Directory.CreateDirectory(staging);
        string[] files = [library.Name + ".xml", library.Name + ".3dm"];
        int installed = 0;

        try
        {
            foreach (var file in files)
            {
                Uri uri = new("https://raw.githubusercontent.com/visose/Robots/libraries/" + Uri.EscapeDataString(file));
                using var content = await http.GetStreamAsync(uri);
                using var output = File.Create(Path.Combine(staging, file));
                await content.CopyToAsync(output);
            }

            var sha = GetLocalSha(Path.Combine(staging, files[0]));

            if (sha != library.OnlineSha)
                throw new InvalidOperationException("Downloaded files do not match the online library.");

            foreach (var file in files)
            {
                var source = Path.Combine(staging, file);
                var destination = Path.Combine(folder, file);

                if (File.Exists(destination))
                    File.Replace(source, destination, source + ".bak");
                else
                    File.Move(source, destination);

                installed++;
            }

            library.DownloadedSha = sha;
        }
        catch
        {
            while (installed > 0)
            {
                var file = files[installed - 1];
                var backup = Path.Combine(staging, file + ".bak");
                var destination = Path.Combine(folder, file);

                if (File.Exists(backup))
                    File.Move(backup, destination, overwrite: true);
                else
                    File.Delete(destination);

                installed--;
            }

            throw;
        }
        finally
        {
            // Keep backups if rollback itself failed.
            if (installed == 0 || installed == files.Length)
                Directory.Delete(staging, recursive: true);
        }
    }

    public void RemoveDownloadedLibrary(LibraryItem item)
    {
        var folder = RobotLibrary.OnlinePath;
        string pathXml = Path.Combine(folder, item.Name + ".xml");
        string path3dm = Path.Combine(folder, item.Name + ".3dm");

        File.Delete(pathXml);
        File.Delete(path3dm);

        item.DownloadedSha = null;
        LibraryChanged?.Invoke();
    }

    async Task AddOnlineLibraries(HttpClient http)
    {
        Uri uri = new("https://api.github.com/repos/visose/robots/contents?ref=libraries");
        var json = await http.GetStringAsync(uri);
        var files = JsonSerializer.Deserialize<FileDto[]>(json, JsonOptions)
            ?? throw new InvalidOperationException("Could not list libraries.");
        Dictionary<string, string> hashes = new(StringComparer.OrdinalIgnoreCase);

        foreach (var file in files)
        {
            if (file is null || string.IsNullOrWhiteSpace(file.Name) || string.IsNullOrWhiteSpace(file.Sha)
                || Path.GetFileName(file.Name) != file.Name || !hashes.TryAdd(file.Name, file.Sha))
            {
                throw new InvalidDataException("Invalid or duplicate file in the online library list.");
            }
        }

        foreach (var (file, sha) in hashes)
        {
            if (!Path.GetExtension(file).EqualsIgnoreCase(".xml")
                || !hashes.TryGetValue(Path.ChangeExtension(file, ".3dm"), out var meshSha))
            {
                continue;
            }

            GetItem(Libraries, file).OnlineSha = sha + meshSha;
        }
    }

    static Dictionary<string, LibraryItem> ReadDiskLibraries(string onlinePath, string localPath)
    {
        Dictionary<string, LibraryItem> installed = new(StringComparer.OrdinalIgnoreCase);

        if (Directory.Exists(onlinePath))
        {
            var pairs = Directory.EnumerateFiles(onlinePath, "*.xml")
                .AsParallel().AsOrdered()
                .Where(file => File.Exists(Path.ChangeExtension(file, ".3dm")))
                .Select(file => (File: file, Sha: GetLocalSha(file)));

            foreach (var pair in pairs)
                GetItem(installed, pair.File).DownloadedSha = pair.Sha;
        }

        if (Directory.Exists(localPath))
        {
            foreach (var file in Directory.EnumerateFiles(localPath, "*.xml"))
                GetItem(installed, file).IsLocal = true;
        }

        return installed;
    }

    static LibraryItem GetItem(Dictionary<string, LibraryItem> libraries, string file)
    {
        var name = Path.GetFileNameWithoutExtension(file);

        if (!libraries.TryGetValue(name, out var item))
            libraries.Add(name, item = new(name));

        return item;
    }

    static string GetLocalSha(string xmlPath)
    {
        var shaXml = GetSha1(xmlPath);
        var sha3dm = GetSha1(Path.ChangeExtension(xmlPath, ".3dm"));
        return shaXml + sha3dm;
    }

    static string GetSha1(string file)
    {
        using var stream = File.OpenRead(file);
        var header = Encoding.UTF8.GetBytes($"blob {stream.Length.ToString(CultureInfo.InvariantCulture)}\0");
#pragma warning disable CA5350 // GitHub content API uses Git blob SHA-1s; this is not used for security.
        using var hash = IncrementalHash.CreateHash(HashAlgorithmName.SHA1);
#pragma warning restore CA5350
        hash.AppendData(header);
        Span<byte> buffer = stackalloc byte[8192];
        int count;

        while ((count = stream.Read(buffer)) > 0)
            hash.AppendData(buffer[..count]);

        return Convert.ToHexString(hash.GetHashAndReset()).ToLowerInvariant();
    }

    public void Dispose()
    {
        _http.Dispose();
        GC.SuppressFinalize(this);
    }
}
