using System.Buffers.Binary;
using System.Text;
using static Robots.Util;

namespace Robots;

// Protocol v1 has no recipe id in either the setup response or the output data.
class RtdeSession
{
    enum PackageType : byte
    {
        RTDE_REQUEST_PROTOCOL_VERSION = 86,
        RTDE_TEXT_MESSAGE = 77,
        RTDE_DATA_PACKAGE = 85,
        RTDE_CONTROL_PACKAGE_SETUP_OUTPUTS = 79,
        RTDE_CONTROL_PACKAGE_START = 83
    }

    enum MessageType : byte { EXCEPTION_MESSAGE, ERROR_MESSAGE, WARNING_MESSAGE, INFO_MESSAGE }

    const int HeaderLength = 3;
    readonly byte[] _buffer = new byte[2048];
    readonly Action<string> _log;
    readonly byte[] _names;
    readonly string[] _types;
    readonly int _dataLength;
    int _received;

    public VariableOutput[] Outputs { get; }

    public RtdeSession(VariableType[] variables, Action<string> log)
    {
        ArgumentOutOfRangeException.ThrowIfZero(variables.Length, nameof(variables));
        _log = log;
        _names = Encoding.ASCII.GetBytes(string.Join(",", variables.Select(v => v.Name)));
        _types = variables.Map(v => v.Type);
        Outputs = variables.Map(CreateOutput);
        _dataLength = Outputs.Sum(o => o.Values.Length * ByteLength(o.Type));

        if (Math.Max(_names.Length, _dataLength) > _buffer.Length - HeaderLength)
            throw new ArgumentException("The selected RTDE outputs exceed the packet size limit.", nameof(variables));
    }

    public void Start(Stream stream)
    {
        RequireAccepted(stream, PackageType.RTDE_REQUEST_PROTOCOL_VERSION, [0, 1]);
        var response = Request(stream, PackageType.RTDE_CONTROL_PACKAGE_SETUP_OUTPUTS, _names);
        var types = Encoding.ASCII.GetString(response).Split(',');

        if (types.Length != Outputs.Length)
            throw new InvalidDataException($"Controller returned {types.Length} types for {Outputs.Length} RTDE outputs.");

        for (int i = 0; i < types.Length; i++)
        {
            if (types[i] == "NOT_FOUND")
                throw new ArgumentException($"Output '{Outputs[i].Name}' was not found on the controller.");

            if (types[i] != _types[i])
                throw new InvalidDataException($"Output '{Outputs[i].Name}' has type '{types[i]}', expected '{_types[i]}'.");
        }

        _log($"RTDE output types are {string.Join(",", types)}");
        RequireAccepted(stream, PackageType.RTDE_CONTROL_PACKAGE_START, []);
    }

    public void ReadOutputs(Stream stream, int available)
    {
        // Drain only the bytes already queued. Keep a partial frame for the next poll.
        while (available > 0)
        {
            int length = ReadPacket(stream, ref available);

            if (length == 0)
                return;

            var type = (PackageType)_buffer[2];
            var payload = _buffer.AsSpan(HeaderLength, length - HeaderLength);

            switch (type)
            {
                case PackageType.RTDE_TEXT_MESSAGE:
                    ReadMessage(payload);
                    break;
                case PackageType.RTDE_DATA_PACKAGE:
                    ReadData(payload);
                    break;
                default:
                    _log($"Unexpected package: {type}.");
                    break;
            }
        }
    }

    void RequireAccepted(Stream stream, PackageType type, ReadOnlySpan<byte> payload)
    {
        if (Request(stream, type, payload) is not [1])
            throw new InvalidOperationException($"{type} was denied.");

        _log($"{type}: accepted");
    }

    ReadOnlySpan<byte> Request(Stream stream, PackageType type, ReadOnlySpan<byte> payload)
    {
        int length = HeaderLength + payload.Length;
        BinaryPrimitives.WriteUInt16BigEndian(_buffer, checked((ushort)length));
        _buffer[2] = (byte)type;
        payload.CopyTo(_buffer.AsSpan(HeaderLength));
        stream.Write(_buffer, 0, length);

        while (true)
        {
            int available = _buffer.Length;
            int size = ReadPacket(stream, ref available);
            var response = (PackageType)_buffer[2];
            var data = _buffer.AsSpan(HeaderLength, size - HeaderLength);

            if (response == type)
                return data;

            if (response != PackageType.RTDE_TEXT_MESSAGE)
                throw new InvalidDataException($"Expected {type}, received {response}.");

            ReadMessage(data);
        }
    }

    int ReadPacket(Stream stream, ref int available)
    {
        if (_received < HeaderLength && !ReadUntil(stream, HeaderLength, ref available))
            return 0;

        int length = BinaryPrimitives.ReadUInt16BigEndian(_buffer);

        if (length < HeaderLength || length > _buffer.Length)
            throw new InvalidDataException($"Invalid RTDE packet length {length}.");

        if (!ReadUntil(stream, length, ref available))
            return 0;

        _received = 0;
        return length;
    }

    bool ReadUntil(Stream stream, int length, ref int available)
    {
        int count = Math.Min(available, length - _received);
        stream.ReadExactly(_buffer, _received, count);
        _received += count;
        available -= count;
        return _received == length;
    }

    void ReadMessage(ReadOnlySpan<byte> payload)
    {
        if (payload.IsEmpty)
            throw new InvalidDataException("Missing RTDE message type.");

        _log($"{(MessageType)payload[0]}: {Encoding.UTF8.GetString(payload[1..])}");
    }

    void ReadData(ReadOnlySpan<byte> payload)
    {
        if (payload.Length != _dataLength)
            throw new InvalidDataException($"Expected {_dataLength} bytes of RTDE data, received {payload.Length}.");

        foreach (var output in Outputs)
        {
            int bytes = ByteLength(output.Type);

            for (int i = 0; i < output.Values.Length; i++)
            {
                output.Values[i] = output.Type switch
                {
                    RtdeType.Bool => payload[0] == 0 ? 0 : 1,
                    RtdeType.U8 => payload[0],
                    RtdeType.U32 => BinaryPrimitives.ReadUInt32BigEndian(payload),
                    RtdeType.U64 => BinaryPrimitives.ReadUInt64BigEndian(payload),
                    RtdeType.I32 => BinaryPrimitives.ReadInt32BigEndian(payload),
                    RtdeType.F64 => BinaryPrimitives.ReadDoubleBigEndian(payload),
                    _ => throw Unsupported(output.Type)
                };

                payload = payload[bytes..];
            }
        }
    }

    static int ByteLength(RtdeType type) => type switch
    {
        RtdeType.Bool or RtdeType.U8 => 1,
        RtdeType.U32 or RtdeType.I32 => 4,
        RtdeType.U64 or RtdeType.F64 => 8,
        _ => throw Unsupported(type)
    };

    static VariableOutput CreateOutput(VariableType variable)
    {
        var (length, type) = variable.Type switch
        {
            "BOOL" => (1, RtdeType.Bool),
            "UINT8" => (1, RtdeType.U8),
            "UINT32" => (1, RtdeType.U32),
            "UINT64" => (1, RtdeType.U64),
            "INT32" => (1, RtdeType.I32),
            "DOUBLE" => (1, RtdeType.F64),
            "VECTOR3D" => (3, RtdeType.F64),
            "VECTOR6D" => (6, RtdeType.F64),
            "VECTOR6INT32" => (6, RtdeType.I32),
            "VECTOR6UINT32" => (6, RtdeType.U32),
            _ => throw new ArgumentException($"Variable type '{variable.Type}' is not supported.", nameof(variable))
        };

        return new(variable.Name, type, new double[length]);
    }
}
