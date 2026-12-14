using System.Text;
using NUnit.Framework;

namespace Robots.Tests;

public class RemoteUrTests
{
    [TestCase("host.invalid")]
    [TestCase("192.0.2.1")]
    [TestCase("sftp://example.invalid/programs")]
    public void MalformedUriClearsPreviousBackend(string address)
    {
        RemoteUR remote = new() { IP = address };
        Assert.That(remote.IP, Is.EqualTo(address));
        Assert.That(() => remote.IP = "sftp://bad host/programs", Throws.ArgumentException);
        Assert.That(remote.IP, Is.Null);
    }

    [Test]
    public void DashboardReadsCompleteLinesAcrossFragmentedPackets()
    {
        using ControllerStream stream = new("Connected\r\nLoading program: /programs/Test.urp\n"u8.ToArray());
        const string path = "/programs/Test.urp";
        string response = RemoteURFtp.Exchange(stream, $"load {path}");

        Assert.That(stream.Requests, Is.EqualTo(Encoding.ASCII.GetBytes($"load {path}\n")));
        Assert.That(response, Is.EqualTo("Loading program: /programs/Test.urp"));
        Assert.DoesNotThrow(() => RemoteURFtp.CheckLoaded(response, path));
        Assert.DoesNotThrow(() => RemoteURFtp.CheckLoaded("Loading program: Test.urp", path));
    }

    [TestCase("File not found: Test.urp")]
    [TestCase("Error while loading program: Test.urp")]
    [TestCase("Loading program: Other.urp")]
    [TestCase("Loading program: /other/Test.urp")]
    public void RejectsFailedOrMismatchedLoadResponse(string response)
    {
        Assert.That(() => RemoteURFtp.CheckLoaded(response, "/programs/Test.urp"), Throws.InvalidOperationException);
    }

    [TestCase("", 0)]
    [TestCase("Connected\n", 5)]
    public void ClosedDashboardConnectionIsReported(string response, int sent)
    {
        using ControllerStream stream = new(Encoding.UTF8.GetBytes(response));
        Assert.That(() => RemoteURFtp.Exchange(stream, "test"), Throws.TypeOf<EndOfStreamException>());
        Assert.That(stream.Requests, Has.Count.EqualTo(sent));
    }

    [Test]
    public void UploadRejectsMissingCodeBeforeConnecting()
    {
        RemoteUR remote = new() { IP = "example.invalid" };
        Program invalid = new("Empty", TestRobots.UR10(), []);

        Assert.That(() => remote.Upload(invalid), Throws.InvalidOperationException);
        Assert.That(remote.Log, Has.One.Contains("Program code was not generated."));
    }
}
