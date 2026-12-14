using System.Text;
using NUnit.Framework;
using Renci.SshNet.Common;

namespace Robots.Tests;

public class RemoteFrankaTests
{
    [TestCase("not an absolute URI")]
    [TestCase("ssh://operator:private-marker@bad host/programs")]
    public void InvalidAddressClearsPreviousConnectionWithoutLoggingCredentials(string address)
    {
        using RemoteFranka remote = new() { IP = "ssh://example.invalid/programs" };
        Assert.That(remote.IP, Is.EqualTo("example.invalid"));

        remote.IP = address;

        Assert.That(remote.IP, Is.Null);
        Assert.That(remote.Log, Has.Some.Contains("Invalid address"));
        Assert.That(remote.Log, Has.None.Contains("private-marker"));
    }

    [Test]
    public void UploadBelongsToTheCurrentControllerAndDirectory()
    {
        string marker = Guid.NewGuid().ToString("N");
        string address = $"ssh://operator:{marker}@example.invalid/work%20area";
        using RemoteFranka remote = new() { IP = address };
        var program = TestRobots.FrankaPanda();
        CustomProgram code = new("Sample", program, [0], [[["first", "last"]]]);

        List<(string Text, string Name, string Directory, string Display)> uploads = [];
        remote.Upload(code, (bytes, name, user) =>
            uploads.Add((Encoding.UTF8.GetString(bytes), name, user.ProgramsDir, user.ToString())));

        var sent = uploads.Single();
        Assert.That(sent.Text, Is.EqualTo("first\nlast"));
        Assert.That(sent.Name, Is.EqualTo("Sample.py"));
        Assert.That(sent.Directory, Is.EqualTo("/work area"));
        Assert.That(sent.Display, Does.Not.Contain(marker));

        remote.IP = address;
        Assert.That(remote.PlayCommand, Is.EqualTo("sudo -S python3 -u '/work area/Sample.py'"));
        Assert.That(remote.Log, Has.None.Contains(marker));

        remote.IP = address + "/other";
        Assert.That(remote.PlayCommand, Is.Null);
        remote.Upload(code, (_, _, _) => remote.IP = "ssh://other.invalid/programs");
        Assert.That(remote.PlayCommand, Is.Null);
        Assert.That(remote.Log, Has.Some.Contains("Controller changed"));
    }

    [Test]
    public void RejectsMultiplePythonFilesBeforeUploading()
    {
        using RemoteFranka remote = new() { IP = "ssh://example.invalid/programs" };
        CustomProgram program = new("Sample", TestRobots.FrankaPanda(), [0], [[["first"], ["second"]]]);
        bool uploaded = false;

        remote.Upload(program, (_, _, _) => uploaded = true);

        Assert.That(uploaded, Is.False);
        Assert.That(remote.PlayCommand, Is.Null);
        Assert.That(remote.Log, Has.Some.Contains("file"));
    }

    [Test]
    public void FailedUploadClearsPreviousProgram()
    {
        using RemoteFranka remote = new() { IP = "ssh://example.invalid/programs" };
        CustomProgram program = new("Sample", TestRobots.FrankaPanda(), [0], [[["line"]]]);
        remote.Upload(program, (_, _, _) => { });
        Assert.That(remote.PlayCommand, Is.Not.Null);

        remote.Upload(program, (_, _, _) => throw new IOException("Upload failed."));

        Assert.That(remote.PlayCommand, Is.Null);
        Assert.That(remote.Log, Has.Some.Contains("Upload failed."));
    }

    [Test]
    public async Task QuietCommandCanBeCanceled()
    {
        using CancellationTokenSource cancellation = new();
        using PipeStream output = new();
        using var registration = cancellation.Token.Register(output.Dispose);
        var execution = Task.Delay(Timeout.Infinite, cancellation.Token);
        var reading = RemoteFranka.ReadOutput(output, execution, _ => Assert.Fail("Command produced no output."), cancellation.Token);

        await cancellation.CancelAsync();

        _ = Assert.ThrowsAsync<TaskCanceledException>(async () => await reading.WaitAsync(TimeSpan.FromSeconds(5)));
    }

    [Test]
    public async Task ReadsFinalLineWithoutNewline()
    {
        using MemoryStream output = new(Encoding.UTF8.GetBytes("first\nlast"));
        List<string> lines = [];
        string[] expected = ["first", "last"];

        await RemoteFranka.ReadOutput(output, Task.CompletedTask, lines.Add, CancellationToken.None);

        Assert.That(lines, Is.EqualTo(expected));
    }

    [Test]
    public void ReportsExecutionFailureAfterOutputEnds()
    {
        using MemoryStream output = new();
        InvalidOperationException failure = new("SSH connection failed.");

        var exception = Assert.ThrowsAsync<InvalidOperationException>(() =>
            RemoteFranka.ReadOutput(output, Task.FromException(failure), _ => { }, CancellationToken.None));

        Assert.That(exception, Is.SameAs(failure));
    }
}
