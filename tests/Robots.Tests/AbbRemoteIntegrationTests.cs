using NUnit.Framework;

namespace Robots.Tests;

public class AbbRemoteIntegrationTests
{
    [Test]
    [Explicit("Requires ROBOTS_ABB_CONTROLLER_IP, ABB runtime, and a RobotStudio virtual controller.")]
    public void UploadToRobotStudioVirtualController()
    {
        var program = TestRobots.AbbSampleProgram();
        var remote = CreateRemote(program.RobotSystem);
        remote.Upload(program);

        Assert.That(remote.Log.Any(log =>
            log.Contains("uploaded", StringComparison.OrdinalIgnoreCase)
            || log.Contains("loaded", StringComparison.OrdinalIgnoreCase)), Is.True);
    }

    [Test]
    [Explicit("Requires ROBOTS_ABB_CONTROLLER_IP, ABB runtime, and a RobotStudio virtual controller.")]
    public void PlayPauseRobotStudioVirtualController()
    {
        var remote = CreateRemote(TestRobots.AbbIrb120());
        remote.Play();
        remote.Pause();

        Assert.That(remote.Log, Is.Not.Empty);
    }

    static RemoteAbb CreateRemote(RobotSystem robot)
    {
        string ip = Environment.GetEnvironmentVariable("ROBOTS_ABB_CONTROLLER_IP")
            ?? throw new IgnoreException("ROBOTS_ABB_CONTROLLER_IP is not set.");

        var helperPath = Environment.GetEnvironmentVariable("ROBOTS_ABB_REMOTE_HELPER");

        if (!string.IsNullOrWhiteSpace(helperPath) && !File.Exists(helperPath))
            throw new IgnoreException($"ROBOTS_ABB_REMOTE_HELPER was not found: {helperPath}");

        var remote = (RemoteAbb)(robot.Remote
            ?? throw new InvalidOperationException("ABB remote was not created."));

        remote.IP = ip;
        return remote;
    }
}
