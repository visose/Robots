using NUnit.Framework;
using Rhino.Geometry;
using Robots.Commands;

namespace Robots.Tests;

public class ProgramTests
{
    [TestCaseSource(nameof(SamplePrograms))]
    public void ProgramHasExpectedMotion(SampleProgram sample)
    {
        var program = sample.CreateProgram();
        var plane = program.Targets[1].Planes[^1];

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Duration, Is.EqualTo(sample.Duration).Within(1e-14));
            Assert.That(program.Targets[1].Joints, Is.EqualTo(sample.Joints).Within(1e-14));
            Assert.That(plane.Origin.DistanceTo(sample.EndPlane.Origin), Is.LessThan(1e-9));
            Assert.That(Vector3d.VectorAngle(plane.XAxis, sample.EndPlane.XAxis), Is.LessThan(1e-12));
            Assert.That(Vector3d.VectorAngle(plane.YAxis, sample.EndPlane.YAxis), Is.LessThan(1e-12));
        });
    }

    [TestCase(61.95, "00:01:01")]
    [TestCase(90061.75, "25:01:01")]
    [TestCase(2147483648, "596523:14:08")]
    public void ProgramDescriptionShowsTotalHours(double seconds, string expected)
    {
        JointTarget end = new([0.5, 0, 0, 0, 0, 0], speed: new(time: seconds));
        Program program = new("Timed", TestRobots.AbbIrb120(), [TestRobots.Toolpath(Target.Default, end)]);

        Assert.That(program.Duration, Is.EqualTo(seconds));
        Assert.That(program.ToString(), Does.Contain(expected));
    }

    [Test]
    public void DuplicateFileIndicesAreNotReportedAsOutOfRange()
    {
        var robot = TestRobots.AbbIrb120();
        Program program = new("Files", robot, [TestRobots.Toolpath(Target.Default, Target.Default)], multiFileIndices: [1, 1]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.MultiFileIndices, Is.EqualTo((int[])[0, 1]));
            Assert.That(program.Warnings, Has.None.Contains("outside the target range"));
        });
    }

    [Test]
    public void TrailRejectsInvalidGroupOrLengthAtConstruction()
    {
        var program = TestRobots.AbbSampleProgram();
        Assert.Multiple(() =>
        {
            Assert.That(() => new SimpleTrail(program, 500, -1), Throws.TypeOf<ArgumentOutOfRangeException>());
            Assert.That(() => new SimpleTrail(program, 500, 1), Throws.TypeOf<ArgumentOutOfRangeException>());
            Assert.That(() => new SimpleTrail(program, -1), Throws.TypeOf<ArgumentOutOfRangeException>());
            Assert.That(() => new SimpleTrail(program, double.NaN), Throws.ArgumentException);
        });
    }

    [Test]
    public void TrailHandlesPausesShorteningAndRewind()
    {
        var program = TestRobots.AbbSampleProgram();
        SimpleTrail trail = new(program, 500);

        foreach (double time in new[] { 0, 0.5, 0.95, 0.975, 1 })
        {
            program.Animate(time);
            trail.Update();
        }

        trail.Update();
        Assert.That(trail.Polyline, Has.Count.EqualTo(5));
        var tail = trail.Polyline.TakeLast(3).ToArray();
        trail.Length = 25;
        trail.Update();
        Assert.That(trail.Polyline, Is.EqualTo(tail));
        program.Animate(0.5);
        trail.Update();
        Assert.That(trail.Polyline, Has.Count.EqualTo(1));
        trail.Length = 0;
        program.Animate(1);
        trail.Update();
        Assert.That(trail.Polyline, Is.EqualTo(new[] { program.CurrentSimulationPose.GetLastPlane(0).Origin }));
    }

    [Test]
    public void ProgramReportsEmptyToolpaths()
    {
        Program program = new("P", TestRobots.AbbIrb120(), [new SimpleToolpath()]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Code, Is.Null);
            Assert.That(program.Errors, Has.One.EqualTo("The program must contain at least one target."));
        });
    }

    [Test]
    public void ProgramReportsMismatchedToolpathCounts()
    {
        Program program = new("P", TestRobots.AbbTwoGroupWithCustomExternal(), [new JointTarget(new double[6])]);

        Assert.That(program.Errors, Has.One.EqualTo("You supplied 1 toolpath(s), this robot system requires 2 toolpath(s)."));
    }

    [Test]
    public void GroupRunBeforeFailsFast()
    {
        Group group = new([new Message("Test")]) { RunBefore = true };

        var exception = Assert.Throws<InvalidOperationException>(() =>
            _ = group.Flatten().ToArray());

        Assert.That(exception!.Message, Is.EqualTo("RunBefore must be set on commands inside the group."));
    }

    [Test]
    public void SingleGroupProgramNameDoesNotReserveMechanicalGroupSuffix()
    {
        const string name = "ABCDEFGHIJKLMNOPQRSTUVWXYZABCDEF";
        JointTarget target = new(new double[6]);

        Program program = new(name, TestRobots.UR10(), [target]);

        Assert.That(program.Errors, Is.Empty);
    }

    [TestCase(0, 1, "a nonexistent mechanical group")]
    [TestCase(0, 0, "a nonexistent mechanism")]
    [TestCase(0, -1, "no mechanical group")]
    [TestCase(-1, 0, "the robot to itself")]
    public void ProgramAndKinematicsRejectInvalidFrameCoupling(int mechanism, int group, string message)
    {
        var robot = TestRobots.AbbIrb120();
        Frame frame = new(Plane.WorldXY, mechanism, group);
        JointTarget target = new(new double[6], frame: frame);

        Program program = new("P", robot, [target]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Code, Is.Null);
            Assert.That(program.Errors, Has.One.Contains(message));
            Assert.That(() => robot.Kinematics([target]), Throws.ArgumentException.With.Message.Contains(message));
        });
    }

    [Test]
    public void ProgramReportsCircularCouplingBeforePlanning()
    {
        var robot = TestRobots.AbbThreeGroup();
        JointTarget[] targets = [CoupledTo(2), CoupledTo(0), CoupledTo(1)];

        Program program = new("P", robot, targets);

        Assert.Multiple(() =>
        {
            Assert.That(program.Code, Is.Null);
            Assert.That(program.Errors, Has.Some.Contains("Circular frame coupling"));
            Assert.That(() => robot.Kinematics(targets), Throws.ArgumentException.With.Message.Contains("Circular frame coupling"));
        });

        static JointTarget CoupledTo(int group)
        {
            return new(new double[6], frame: new(Plane.WorldXY, coupledMechanicalGroup: group));
        }
    }

    [Test]
    public void ProgramUsesSpeedTimeForDuration()
    {
        var robot = TestRobots.UR10();
        Plane planeA = Plane.WorldZX.WithOrigin(200, 100, 600);
        Plane planeB = Plane.WorldZX.WithOrigin(700, 250, 600);
        CartesianTarget start = new(planeA, RobotConfigurations.Wrist, Motions.Joint);
        CartesianTarget end = new(planeB, motion: Motions.Linear, speed: new(time: 2));

        Program program = new("P", robot, [TestRobots.Toolpath(start, end)]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Duration, Is.EqualTo(2).Within(1e-12));
            Assert.That(program.Targets[1].DeltaTime, Is.EqualTo(2).Within(1e-12));
        });
    }

    [Test]
    public void ProgramAggregatesRepeatedStationaryWarnings()
    {
        JointTarget first = new([0, 0, 0, 0, 0, 0]);
        JointTarget second = new([0, 0, 0, 0, 0, 0]);
        JointTarget third = new([0, 0, 0, 0, 0, 0]);

        Program program = new("P", TestRobots.AbbIrb120(), [TestRobots.Toolpath(first, second, third)]);
        AssertAggregatedWarning(program, "Position and orientation do not change", "2 targets");
    }

    [Test]
    public void ProgramNamesEqualUnnamedAttributesConsistently()
    {
        Speed firstSpeed = new(200);
        Speed secondSpeed = new(200);
        JointTarget first = new([0, 0, 0, 0, 0, 0], speed: firstSpeed);
        JointTarget second = new([0.1, 0, 0, 0, 0, 0], speed: secondSpeed);

        Program program = new("P", TestRobots.AbbIrb120(), [TestRobots.Toolpath(first, second)]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Targets[0].ProgramTargets[0].Target.Speed.Name, Is.EqualTo("Speed000"));
            Assert.That(program.Targets[1].ProgramTargets[0].Target.Speed.Name, Is.EqualTo("Speed000"));
            Assert.That(program.Attributes.OfType<Speed>().Count(speed => speed.Name == "Speed000"), Is.EqualTo(1));
        });
    }

    [TestCase("Feed", "Feed000")]
    [TestCase("ABCDEFGHIJKLMNOPQRSTUVWXYZABCDEF", "ABCDEFGHIJKLMNOPQRSTUVWXYZABC000")]
    [TestCase(null, "Speed000")]
    public void AttributeNamesAvoidCollisions(string? duplicate, string reserved)
    {
        Target[] targets =
        [
            new JointTarget([0, 0, 0, 0, 0, 0], speed: new(100, name: duplicate)),
            new JointTarget([0.1, 0, 0, 0, 0, 0], speed: new(200, name: duplicate)),
            new JointTarget([0.2, 0, 0, 0, 0, 0], speed: new(300, name: reserved))
        ];

        Program program = new("P", TestRobots.AbbIrb120(), [new SimpleToolpath(targets)]);
        var names = program.Attributes.OfType<Speed>().Select(speed => speed.Name).ToArray();

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(names, Has.Length.EqualTo(3).And.Unique);
            Assert.That(names, Has.One.EqualTo(reserved));
            Assert.That(names, Has.All.Length.LessThanOrEqualTo(32));
            Assert.That(program.Targets.Select(t => t.ProgramTargets[0].Target.Speed.Name), Is.EquivalentTo(names));
            Assert.That(targets[0].Speed.HasName, Is.EqualTo(duplicate is not null), "Input attributes must not be mutated.");
        });
    }

    [TestCase(Manufacturers.ABB, true)]
    [TestCase(Manufacturers.KUKA, true)]
    [TestCase(Manufacturers.UR, false)]
    public void AttributeNamesFollowControllerCaseRules(Manufacturers manufacturer, bool ignoreCase)
    {
        Speed[] speeds = [new(100, name: "Feed"), new(200, name: "feed"), new(300, name: "FEED000"),
            new(400, name: "speed000"), new(500)];
        var targets = speeds.Select(speed => new JointTarget(new double[6], speed: speed)).ToArray();
        Program program = new("Names", TestRobots.PostProcessorRobot(manufacturer, 6), [new SimpleToolpath(targets)]);
        var names = program.Attributes.OfType<Speed>().Select(speed => speed.Name).ToArray();
        var comparer = ignoreCase ? StringComparer.OrdinalIgnoreCase : StringComparer.Ordinal;

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(names.Distinct(comparer).Count(), Is.EqualTo(speeds.Length));
            Assert.That(names, Does.Contain("FEED000").And.Contain("speed000"));
            Assert.That(names, Does.Contain(ignoreCase ? "Feed001" : "Feed"));
            Assert.That(names, Does.Contain(ignoreCase ? "Feed002" : "feed"));
            Assert.That(names, Does.Contain(ignoreCase ? "Speed001" : "Speed000"));
            Assert.That(speeds[0].Name, Is.EqualTo("Feed"));
            Assert.That(speeds[^1].HasName, Is.False);
        });
    }

    [TestCase(Manufacturers.ABB, null)]
    [TestCase(Manufacturers.ABB, 3)]
    [TestCase(Manufacturers.KUKA, null)]
    [TestCase(Manufacturers.UR, null)]
    public void UnnamedControllerReferencesFailBeforeCodeGeneration(Manufacturers manufacturer, int? number)
    {
        Tool tool = new(Plane.WorldXY, null!, useController: true, number: number);
        Frame frame = new(Plane.WorldXY, useController: true, number: number);
        Program program = new("References", TestRobots.PostProcessorRobot(manufacturer, 6),
            [new JointTarget(new double[6], tool: tool, frame: frame)]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Code, Is.Null);
            Assert.That(program.Errors, Has.Some.Contains("Controller-owned tool requires an explicit name"));
            Assert.That(program.Errors, Has.Some.Contains("Controller-owned frame requires an explicit name"));
            Assert.That(tool.HasName, Is.False);
            Assert.That(frame.HasName, Is.False);
        });
    }

    [TestCase(Manufacturers.ABB)]
    [TestCase(Manufacturers.KUKA)]
    [TestCase(Manufacturers.UR)]
    public void ControllerIdentifiersArePreservedWhenAttributesShareNames(Manufacturers manufacturer)
    {
        Tool first = new(Plane.WorldXY, "cell_tool", useController: true);
        Tool second = new(Plane.WorldXY, "cell_tool", useController: true);
        Frame frame = new(Plane.WorldXY, name: "cell_frame", useController: true);
        Target[] targets =
        [
            new JointTarget(new double[6], tool: first, frame: frame, speed: new(100, name: "cell_tool")),
            new JointTarget(new double[6], tool: second, frame: frame, speed: new(200, name: "cell_frame"))
        ];
        Program program = new("References", TestRobots.PostProcessorRobot(manufacturer, 6), [new SimpleToolpath(targets)]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Targets.Select(t => t.ProgramTargets[0].Target.Tool.Name), Is.All.EqualTo("cell_tool"));
            Assert.That(program.Targets.Select(t => t.ProgramTargets[0].Target.Frame.Name), Is.All.EqualTo("cell_frame"));
            Assert.That(program.Attributes.OfType<Speed>().Select(s => s.Name), Has.None.EqualTo("cell_tool").And.None.EqualTo("cell_frame"));
            Assert.That(TestRobots.FlattenCode(program), Does.Contain("cell_tool"));
        });
    }

    [TestCase(Manufacturers.Fanuc)]
    [TestCase(Manufacturers.KUKA)]
    public void NumberedControllerReferencesDoNotRequireNames(Manufacturers manufacturer)
    {
        Tool tool = new(Plane.WorldXY, null!, number: 7);
        Frame frame = new(Plane.WorldXY, number: 3);
        Program program = new("References", TestRobots.PostProcessorRobot(manufacturer, 6),
            [new JointTarget(new double[6], tool: tool, frame: frame)]);
        string code = TestRobots.FlattenCode(program);

        Assert.That(program.Errors, Is.Empty);
        Assert.That(code, Does.Contain(manufacturer == Manufacturers.Fanuc ? "UTOOL_NUM=7" : "TOOL_DATA[7]"));
        Assert.That(code, Does.Contain(manufacturer == Manufacturers.Fanuc ? "UFRAME_NUM=3" : "BASE_DATA[3]"));
        Assert.That(tool.HasName, Is.False);
        Assert.That(frame.HasName, Is.False);
    }

    [TestCaseSource(nameof(FlyByCommands))]
    public void CommandWithFlyByZoneKeepsFlyByZone(Command command)
    {
        var program = CreateLinearCornerProgram(command);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Targets[1].ProgramTargets[0].Target.Zone.IsFlyBy, Is.True);
            Assert.That(program.Warnings, Has.Some.Contains("Commands on a fly-by target"));
        });
    }

    [Test]
    public void CommandTargetsWithFlyByZonesAddOneWarning()
    {
        var robot = TestRobots.UR10();
        Speed speed = new(300);
        Zone zone = new(100);
        Plane startPlane = Plane.WorldZX.WithOrigin(200, 100, 600);
        Plane firstPlane = Plane.WorldZX.WithOrigin(500, 100, 600);
        Plane secondPlane = Plane.WorldZX.WithOrigin(500, 200, 600);
        Plane endPlane = Plane.WorldZX.WithOrigin(200, 200, 600);
        CartesianTarget start = new(startPlane, RobotConfigurations.Wrist, Motions.Joint, speed: speed);
        CartesianTarget first = new(firstPlane, motion: Motions.Linear, speed: speed, zone: zone, command: new Message("First"));
        CartesianTarget second = new(secondPlane, motion: Motions.Linear, speed: speed, zone: zone, command: new Message("Second"));
        CartesianTarget end = new(endPlane, motion: Motions.Linear, speed: speed);

        Program program = new("P", robot, [TestRobots.Toolpath(start, first, second, end)], stepSize: 50);
        AssertAggregatedWarning(program, "commands on fly-by targets", "2 targets");
        Assert.That(program.Targets[1].ProgramTargets[0].Target.Zone.IsFlyBy, Is.True);
        Assert.That(program.Targets[2].ProgramTargets[0].Target.Zone.IsFlyBy, Is.True);
    }

    [Test]
    public void FlyBySimulationAvoidsCornerTarget()
    {
        var program = CreateLinearCornerProgram();
        Assert.That(program.Errors, Is.Empty);

        var corner = program.Targets[1].ProgramTargets[0].WorldPlane.Origin;
        var flybySamples = program.MotionSegments.Where(segment => segment.Corner?.Index == 1)
            .SelectMany(segment => segment.CheckedSamples!).ToArray();

        Assert.Multiple(() =>
        {
            Assert.That(flybySamples, Is.Not.Empty);
            Assert.That(flybySamples.Min(target => target.ProgramTargets[0].WorldPlane.Origin.DistanceTo(corner)), Is.GreaterThan(1.0));
        });

        program.Animate(program.Targets[1].TotalTime, isNormalized: false);
        var simulated = program.CurrentSimulationPose.GetLastPlane(0);

        Assert.That(simulated.Origin.DistanceTo(corner), Is.GreaterThan(1.0));
    }

    [Test]
    public void FlyBySamplingStaysBoundedForShortSegments()
    {
        var robot = TestRobots.UR10();
        Speed speed = new(300);
        Zone zone = new(100);
        List<Target> targets = [];

        for (int i = 0; i < 24; i++)
        {
            Plane plane = Plane.WorldZX.WithOrigin(250 + i * 8, 100 + i % 2 * 8, 600);

            targets.Add(i switch
            {
                0 => new CartesianTarget(plane, RobotConfigurations.Wrist, Motions.Joint, speed: speed),
                23 => new CartesianTarget(plane, motion: Motions.Linear, speed: speed),
                _ => new CartesianTarget(plane, motion: Motions.Linear, speed: speed, zone: zone)
            });
        }

        Program program = new("P", robot, [new SimpleToolpath(targets)], stepSize: 50);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            int sampleCount = 1 + program.MotionSegments.Sum(segment => segment.CheckedSamples?.Length - 1 ?? 1);
            Assert.That(sampleCount, Is.LessThanOrEqualTo(3 * program.Targets.Count + 2));
        });
    }

    [Test]
    public void OversizedFlyByZoneAddsWarning()
    {
        var program = CreateLinearCornerProgram(cornerZone: new(200));
        AssertAggregatedWarning(program, "fly-by zone segment", "2 fly-by zone segments");
    }

    [Test]
    public void CollisionCheckIsUnavailableInRhino3dmBuild()
    {
        var program = TestRobots.URSampleProgram();

        Assert.That(
            () => program.CheckCollisions(),
            Throws.TypeOf<NotSupportedException>().With.Message.EqualTo("Collisions are not available when Robots is built against rhino3dm."));
    }

    [Test]
    public void ProgramRejectsCustomExternalAxesWithoutExternalMechanism()
    {
        JointTarget target = new([0, 0, 0, 0, 0, 0], externalCustom: ExternalAxes.Custom("E1"));
        Program program = new("P", TestRobots.AbbIrb120(), [target]);

        Assert.That(program.Errors, Has.One.EqualTo("Target 0: Custom external axis values supplied, but the robot does not have external axes."));
    }

    [Test]
    public void ProgramRejectsTooManyCustomExternalAxes()
    {
        JointTarget target = new([0, 0, 0, 0, 0, 0], external: [0], externalCustom: ExternalAxes.Custom("E1", "E2"));
        Program program = new("P", TestRobots.AbbIrb120WithCustomExternal(), [target]);

        Assert.That(program.Errors, Has.One.EqualTo("Target 0: 2 custom external axis value(s) supplied, but at most 1 are supported."));
    }

    static void AssertAggregatedWarning(Program program, string message, string count)
    {
        Assert.That(program.Errors, Is.Empty);
        var warning = program.Warnings.Single(w => w.Contains(message));
        Assert.That(warning, Does.Contain(count).And.Contain("First affected is Target 1.").And.Not.StartWith("Target "));
    }

    static IEnumerable<TestCaseData> SamplePrograms()
    {
        yield return new TestCaseData(Abb()).SetName("ABB sample program");
        yield return new TestCaseData(UR()).SetName("UR sample program");
    }

    static SampleProgram Abb()
    {
        var endPlane = Plane.WorldYZ;
        endPlane.Origin = new(300, -200, 610);

        return new(
            TestRobots.AbbSampleProgram,
            1.6432545251573487,
            [
                -0.72007069377409672,
                1.5806369662963811,
                -0.075569321979534809,
                -1.4960590345094886,
                0.72252891341688164,
                3.042104596978858
            ],
            endPlane);
    }

    static SampleProgram UR()
    {
        var endPlane = Plane.WorldZX;
        endPlane.Origin = new(700, 250, 600);

        return new(
            TestRobots.URSampleProgram,
            1.7425663263380393,
            [
                3.132810991378919,
                -1.2818634714414483,
                1.6947375202478607,
                2.728718604783381,
                0.008781662210846086,
                -3.141592653589793
            ],
            endPlane);
    }

    static IEnumerable<TestCaseData> FlyByCommands()
    {
        yield return new TestCaseData(new Message("Reached")).SetName("Built-in motion-adjacent command");
        yield return new TestCaseData(new Wait(1.0)).SetName("Built-in wait command");
        yield return new TestCaseData(new Stop()).SetName("Built-in stop command");
        yield return new TestCaseData(new Commands.Custom(command: "noop();")).SetName("Custom command");
    }

    static Program CreateLinearCornerProgram(Command? command = null, Zone? cornerZone = null)
    {
        var robot = TestRobots.UR10();
        Speed speed = new(300);
        Zone zone = cornerZone ?? new(100);

        Plane startPlane = Plane.WorldZX.WithOrigin(200, 100, 600);
        Plane cornerPlane = Plane.WorldZX.WithOrigin(500, 100, 600);
        Plane endPlane = Plane.WorldZX.WithOrigin(500, 200, 600);

        CartesianTarget start = new(startPlane, RobotConfigurations.Wrist, Motions.Joint, speed: speed);
        CartesianTarget corner = new(cornerPlane, motion: Motions.Linear, speed: speed, zone: zone, command: command);
        CartesianTarget end = new(endPlane, motion: Motions.Linear, speed: speed);

        return new("P", robot, [TestRobots.Toolpath(start, corner, end)], stepSize: 50);
    }

    public sealed record SampleProgram(Func<Program> CreateProgram, double Duration, double[] Joints, Plane EndPlane);
}
