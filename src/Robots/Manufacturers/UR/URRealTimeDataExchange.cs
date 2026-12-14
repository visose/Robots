using System.Net;
using System.Net.Sockets;
using Microsoft.VisualBasic.FileIO;

namespace Robots;

public record VariableType(string Name, string Type, string Comment, string Version = "1");

public record VariableOutput(string Name, RtdeType Type, double[] Values);

public enum RtdeType
{
    Bool,
    U8,
    U32,
    U64,
    I32,
    F64
}

public class URRealTimeDataExchange : IDisposable
{
    static readonly Dictionary<string, VariableType> Variables = ReadVariables().ToDictionary(v => v.Name, StringComparer.OrdinalIgnoreCase);

    readonly TcpClient _client;
    readonly RtdeSession _session;
    bool _isDisposed;

    public VariableOutput[] Outputs => _session.Outputs;
    public List<string> Log { get; } = [];

    public static IEnumerable<VariableType> GetAllVariables() => Variables.Values;

    static IEnumerable<VariableType> ReadVariables()
    {
        using var reader = EmbeddedResource.Open("URRTDE.csv");
        using TextFieldParser csv = new(reader);
        csv.SetDelimiters(",");
        _ = csv.ReadFields();

        while (csv.ReadFields() is { } fields)
        {
            if (fields is not [var name, var type, var comment, var version] || name.Length == 0 || type.Length == 0)
                throw new InvalidDataException($"Invalid RTDE variable at line {csv.LineNumber - 1}.");

            yield return new(name, type, comment, version);
        }

        foreach (var direction in new[] { "input", "output" })
        {
            const string externalVersion = "3.9.0 / 5.3.0";

            for (int i = 64; i < 128; i++)
                yield return new($"{direction}_bit_register_{i.Text()}", "BOOL", $"Boolean {direction} register", externalVersion);

            for (int i = 0; i < 48; i++)
            {
                string version = i < 24 ? "3.4.0" : externalVersion;
                yield return new($"{direction}_int_register_{i.Text()}", "INT32", $"Integer {direction} register", version);
                yield return new($"{direction}_double_register_{i.Text()}", "DOUBLE", $"Double {direction} register", version);
            }
        }
    }

    public URRealTimeDataExchange(string IP, IReadOnlyList<string> variables)
    {
        _session = new(variables.Map(name => Variables.TryGetValue(name, out var variable)
            ? variable
            : throw new ArgumentException($"Output '{name}' was not found.", nameof(variables))), AddLog);

        var address = IPAddress.Parse(IP);
        _client = new()
        {
            NoDelay = true,
            ReceiveTimeout = 1000,
            SendTimeout = 1000
        };

        try
        {
            using CancellationTokenSource timeout = new(1000);
            _client.ConnectAsync(address, 30004, timeout.Token).AsTask().GetAwaiter().GetResult();
            _session.Start(_client.GetStream());
        }
        catch
        {
            _client.Dispose();
            throw;
        }
    }

    public void ReadOutputs()
    {
        ObjectDisposedException.ThrowIf(_isDisposed, this);
        int available = _client.Available;

        if (available > 0)
            _session.ReadOutputs(_client.GetStream(), available);
        else if (_client.Client.Poll(0, SelectMode.SelectRead) && _client.Available == 0)
            throw new EndOfStreamException("Controller closed the RTDE connection.");
    }

    public void Dispose()
    {
        if (_isDisposed)
            return;

        _client.Dispose();
        _isDisposed = true;
        GC.SuppressFinalize(this);
    }

    void AddLog(string message)
    {
        Log.Add($"{DateTime.Now:T} - {message}");
    }
}
