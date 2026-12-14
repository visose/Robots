using System.Net.Sockets;
using System.Text;

namespace Robots;

interface IRemoteURBackend
{
    void Upload(IProgram program);
    void Pause();
    void Play();
    void Send(string message);
}

public class RemoteUR : IRemote
{
    IRemoteURBackend? _backend;

    public string? IP
    {
        get;
        set
        {
            if (value == field)
                return;

            field = null;
            _backend = null;

            if (string.IsNullOrWhiteSpace(value))
                return;

            _backend = User.Parse(value) switch
            {
                { } user => new RemoteURFtp(user, AddLog),
                null when Uri.CheckHostName(value) != UriHostNameType.Unknown => new RemoteURSecondaryClient(value, AddLog),
                _ => throw new ArgumentException("Invalid UR controller address.", nameof(value))
            };

            field = value;
        }
    }

    public List<string> Log { get; } = [];

    public void Pause() => Execute(backend => backend.Pause());

    public void Play() => Execute(backend => backend.Play());

    public void Upload(IProgram program) => Execute(backend => backend.Upload(program));

    public void Send(string message) => Execute(backend => backend.Send(message));

    void Execute(Action<IRemoteURBackend> action)
    {
        var backend = _backend ?? throw new InvalidOperationException("IP is not set.");

        try
        {
            action(backend);
        }
        catch (Exception exception)
        {
            // Stop a combined upload/play request if the transfer or program load failed.
            AddLog($"Error: {exception.Message}");
            throw;
        }
    }

    void AddLog(string text)
    {
        Log.Insert(0, $"{DateTime.Now:T} - {text}");
    }
}

class RemoteURFtp(User user, Action<string> log) : IRemoteURBackend
{
    const int DashboardPort = 29999;

    public void Upload(IProgram program)
    {
        var urp = UrProgramFile.CreateUrp(program);
        string fileName = $"{program.Name}.urp";
        Ftp.Upload(Encoding.ASCII.GetBytes(urp), fileName, user);

        string path = $"{user.ProgramsDir}/{fileName}";
        var response = Request($"load {path}");
        CheckLoaded(response, path);
    }

    public void Pause() => Send("pause");
    public void Play() => Send("play");
    public void Send(string message) => _ = Request(message);

    string Request(string message)
    {
        using TcpClient client = new() { ReceiveTimeout = 30000, SendTimeout = 5000 };
        client.Connect(user.IP, DashboardPort);
        using var stream = client.GetStream();
        string response = Exchange(stream, message);
        log($"Received: {response}");
        return response;
    }

    internal static string Exchange(Stream stream, string message)
    {
        using StreamReader reader = new(stream, Encoding.UTF8, detectEncodingFromByteOrderMarks: false, leaveOpen: true);
        _ = reader.ReadLine() ?? throw new EndOfStreamException("Missing dashboard greeting.");
        var bytes = Encoding.ASCII.GetBytes(message + '\n');
        stream.Write(bytes, 0, bytes.Length);
        return reader.ReadLine() ?? throw new EndOfStreamException("Missing dashboard response.");
    }

    internal static void CheckLoaded(string response, string path)
    {
        const string prefix = "Loading program: ";

        if (response != prefix + path && response != prefix + Path.GetFileName(path))
            throw new InvalidOperationException($"The controller did not confirm loading '{path}'. Response: {response}");
    }
}

class RemoteURSecondaryClient(string ip, Action<string> log) : IRemoteURBackend
{
    const int SecondaryPort = 30002;

    public void Upload(IProgram program)
    {
        var code = ProgramFile.RequireCode(program, filesPerGroup: 1);
        Send(string.Join("\n", code[0][0]));
    }

    public void Pause() => Send("pause program");
    public void Play() => Send("resume program");

    public void Send(string message)
    {
        using TcpClient client = new() { SendTimeout = 5000 };
        client.Connect(ip, SecondaryPort);
        using var stream = client.GetStream();
        var bytes = Encoding.ASCII.GetBytes(message + '\n');
        stream.Write(bytes, 0, bytes.Length);
        log(message.Contains('\n') ? "Sending: Robot program" : $"Sending: {message}");
    }
}
