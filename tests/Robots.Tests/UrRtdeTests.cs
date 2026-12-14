using NUnit.Framework;

namespace Robots.Tests;

class UrRtdeTests
{
    [Test]
    public void CatalogueHasUsableUniqueNamesAndCompleteDescriptions()
    {
        var variables = URRealTimeDataExchange.GetAllVariables().ToDictionary(v => v.Name, StringComparer.OrdinalIgnoreCase);
        var pose = variables["actual_TCP_pose"];

        Assert.Multiple(() =>
        {
            Assert.That(variables, Does.Not.ContainKey(""));
            Assert.That(variables["input_bit_register_64"].Type, Is.EqualTo("BOOL"));
            Assert.That(variables["output_double_register_47"].Type, Is.EqualTo("DOUBLE"));
            Assert.That(variables, Does.Not.ContainKey("input_int_register_48"));
            Assert.That(pose.Comment, Does.Contain("(x,y,z,rx,ry,rz)"));
            Assert.That(pose.Version, Is.EqualTo("1"));
            Assert.That(variables.Values.Any(v => v.Comment.Contains('\uFFFD')), Is.False);
        });
    }

    [Test]
    public void UnknownOutputIsReportedBeforeOpeningAConnection()
    {
        Assert.That(() => new URRealTimeDataExchange("invalid", ["bad_name"]),
            Throws.ArgumentException.With.Message.Contains("bad_name"));
    }

    [Test]
    public void SetupNegotiatesVersionOneAndChecksTheCompleteType()
    {
        using ControllerStream stream = new([0, 4, 86, 1, 0, 9, 79, .. "DOUBLE"u8, 0, 4, 83, 1]);
        RtdeSession session = new([new("timestamp", "DOUBLE", "")], _ => { });

        session.Start(stream);

        byte[] expected = [0, 5, 86, 0, 1, 0, 12, 79, .. "timestamp"u8, 0, 3, 83];
        Assert.That(stream.Requests, Is.EqualTo(expected));
    }

    [TestCase("INT32")]
    [TestCase("DOUBLE,INT32")]
    public void WrongOutputTypesStopBeforeStart(string types)
    {
        using ControllerStream stream = new([0, 4, 86, 1, 0, (byte)(types.Length + 3), 79, .. System.Text.Encoding.ASCII.GetBytes(types)]);
        RtdeSession session = new([new("timestamp", "DOUBLE", "")], _ => { });

        Assert.That(() => session.Start(stream), Throws.TypeOf<InvalidDataException>());
        Assert.That(stream.Requests, Has.Count.EqualTo(17));
    }

    [Test]
    public void PollKeepsPartialFramesAndProcessesMessagesAroundTheLatestSample()
    {
        List<string> log = [];
        RtdeSession session = new([new("robot_mode", "INT32", "")], log.Add);
        byte[] input = [0, 7, 85, 0, 0, 0, 2, 0, 5, 77, 2, 65, 0, 7, 85, 255, 255, 255, 253, 0, 5, 77, 3, 66];
        using MemoryStream stream = new(input);
        session.ReadOutputs(stream, 1);
        Assert.That(session.Outputs[0].Values[0], Is.Zero);
        session.ReadOutputs(stream, 17);
        Assert.That(session.Outputs[0].Values[0], Is.EqualTo(2));
        session.ReadOutputs(stream, 6);

        Assert.Multiple(() =>
        {
            Assert.That(session.Outputs[0].Values[0], Is.EqualTo(-3));
            Assert.That(log, Is.EqualTo((string[])["WARNING_MESSAGE: A", "INFO_MESSAGE: B"]));
        });
    }

    [Test]
    public void DataUsesNetworkByteOrderAndRejectsShortPayloadWithoutChangingValues()
    {
        RtdeSession session = new([new("timestamp", "DOUBLE", ""), new("runtime_state", "UINT32", "")], _ => { });
        byte[] input = [0, 15, 85, 63, 248, 0, 0, 0, 0, 0, 0, 128, 0, 0, 1, 0, 11, 85, 0, 0, 0, 0, 0, 0, 0, 0];
        using MemoryStream stream = new(input);
        session.ReadOutputs(stream, 15);

        Assert.That(() => session.ReadOutputs(stream, 11), Throws.TypeOf<InvalidDataException>());
        Assert.Multiple(() =>
        {
            Assert.That(session.Outputs[0].Values[0], Is.EqualTo(1.5));
            Assert.That(session.Outputs[1].Values[0], Is.EqualTo(2147483649d));
        });
    }

    [TestCase(2)]
    [TestCase(2049)]
    public void InvalidFrameSizeIsRejectedBeforeReadingTheBody(int length)
    {
        RtdeSession session = new([new("timestamp", "DOUBLE", "")], _ => { });
        using MemoryStream stream = new([(byte)(length >> 8), (byte)length, 85]);
        Assert.That(() => session.ReadOutputs(stream, 3), Throws.TypeOf<InvalidDataException>());
    }
}

class ControllerStream(byte[] responses) : MemoryStream(responses)
{
    public List<byte> Requests { get; } = [];

    public override int Read(byte[] buffer, int offset, int count) => base.Read(buffer, offset, Math.Min(1, count));

    public override void Write(byte[] buffer, int offset, int count) => Requests.AddRange(buffer.AsSpan(offset, count));
}
