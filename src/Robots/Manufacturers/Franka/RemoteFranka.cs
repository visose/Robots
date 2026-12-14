using System.Text;
using Renci.SshNet;

namespace Robots;

public class RemoteFranka : IRemote, IRemoteNotifier, IDisposable
{
    readonly object _sync = new();
    User? _user;
    bool _uploading;
    bool _disposed;

    internal string? PlayCommand { get; private set; }
    public Action? Update { get; set; }
    public List<string> Log { get; } = [];

    CancellationTokenSource? _cancelToken;
    Task? _task;

    public string? IP
    {
        get => _user?.IP;
        set
        {
            var user = User.Parse(value);

            lock (_sync)
            {
                if (user is null)
                    LogAdd("Invalid address.");

                // Grasshopper sets the same address on each solution.
                if (_user == user)
                    return;

                _user = user;
                PlayCommand = null;
            }
        }
    }

    public void Upload(IProgram program) => Upload(program, Ftp.Upload);

    internal void Upload(IProgram program, Action<byte[], string, User> upload)
    {
        User user;

        lock (_sync)
        {
            ObjectDisposedException.ThrowIf(_disposed, this);

            if (_uploading)
                throw new InvalidOperationException("An upload is already in progress.");

            PlayCommand = null;

            if (_user is null)
            {
                LogAdd("Error: IP is not set.");
                return;
            }

            user = _user;
            _uploading = true;
        }

        try
        {
            var files = ProgramFile.RequireCode(program, filesPerGroup: 1);
            string code = string.Join("\n", files[0][0]);
            string fileName = $"{program.Name}.py";
            upload(Encoding.UTF8.GetBytes(code), fileName, user);

            lock (_sync)
            {
                if (!ReferenceEquals(user, _user))
                {
                    LogAdd("Controller changed during upload. Upload again before playing.");
                    return;
                }

                string path = $"{user.ProgramsDir}/{fileName}".Replace("'", "'\\''", StringComparison.Ordinal);
                PlayCommand = $"sudo -S python3 -u '{path}'";
                LogAdd("Program uploaded.");
            }
        }
        catch (Exception e)
        {
            LogAdd($"Error: FTP - {e.Message}");
        }
        finally
        {
            lock (_sync)
                _uploading = false;
        }
    }

    public void Pause()
    {
        lock (_sync)
        {
            if (_cancelToken is null)
            {
                LogAdd("Program not running.");
                return;
            }

            _cancelToken.Cancel();
        }
    }

    public void Play()
    {
        lock (_sync)
        {
            if (PlayCommand is null)
            {
                LogAdd(_user is null ? "Error: IP is not set." : "Error: File was not uploaded.");
                return;
            }

            Start(PlayCommand, sendPassword: true);
        }
    }

    public void Send(string message)
    {
        lock (_sync)
            Start(message, sendPassword: false);
    }

    void Start(string message, bool sendPassword)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);

        if (_task?.IsCompleted == false)
            return;

        if (_user is not { } user)
        {
            LogAdd("Error: IP is not set.");
            return;
        }

        CancellationTokenSource cancellation = new();
        _cancelToken = cancellation;
        _task = Task.Run(() => Run(message, user, sendPassword, cancellation));
    }

    async Task Run(string message, User user, bool sendPassword, CancellationTokenSource cancellation)
    {
        var token = cancellation.Token;

        try
        {
            ConnectionInfo connectionInfo = new(user.IP, user.Username,
                new PasswordAuthenticationMethod(user.Username, user.Password))
            {
                Timeout = TimeSpan.FromSeconds(5)
            };

            using SshClient client = new(connectionInfo);
            await client.ConnectAsync(token).ConfigureAwait(false);

            using var command = client.CreateCommand(message);
            var execution = command.ExecuteAsync(token);

            if (sendPassword)
            {
                using StreamWriter input = new(command.CreateInputStream()) { NewLine = "\n" };
                await input.WriteLineAsync(user.Password.AsMemory(), token).ConfigureAwait(false);
            }

            await ReadOutput(command.OutputStream, execution, LogUpdate, token).ConfigureAwait(false);

            if (command.ExitStatus != 0)
            {
                var error = string.IsNullOrEmpty(command.Error) ? $"Exit status {command.ExitStatus}." : command.Error;
                LogUpdate($"Error: {error}");
            }
            else
            {
                LogUpdate("Program ended.");
            }
        }
        catch (OperationCanceledException) when (token.IsCancellationRequested)
        {
            LogUpdate("Program canceled.");
        }
        catch (Exception e)
        {
            LogUpdate($"Error: {e.Message}");
        }
        finally
        {
            lock (_sync)
            {
                _cancelToken = null;
                cancellation.Dispose();
            }
        }
    }

    internal static async Task ReadOutput(Stream output, Task execution, Action<string> log, CancellationToken cancellation)
    {
        using StreamReader reader = new(output);

        try
        {
            while (await reader.ReadLineAsync(cancellation).ConfigureAwait(false) is { } text)
                log(text);
        }
        finally
        {
            await execution.ConfigureAwait(false);
        }
    }

    void LogAdd(string text)
    {
        lock (Log)
            Log.Insert(0, $"{DateTime.Now:T} - {text}");
    }

    void LogUpdate(string text)
    {
        LogAdd(text);
        Update?.Invoke();
    }

    public void Dispose()
    {
        lock (_sync)
        {
            if (_disposed)
                return;

            _disposed = true;
            Update = null;
            _cancelToken?.Cancel();
        }

        GC.SuppressFinalize(this);
    }
}
