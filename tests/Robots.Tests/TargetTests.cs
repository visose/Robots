using NUnit.Framework;
using Rhino.Geometry;

namespace Robots.Tests;

public class TargetTests
{
    [TestCase(nameof(Speed))]
    [TestCase(nameof(Zone))]
    [TestCase(nameof(Frame))]
    public void AttributeHashesDistributeNonTranslationValues(string attribute)
    {
        const int count = 1000;
        HashSet<int> hashes = [];
        HashSet<TargetProperty> attributes = [];

        for (int i = 0; i < count; i++)
        {
            var first = Create(i);
            var equal = Create(i);
            Assert.That(first.GetHashCode(), Is.EqualTo(equal.GetHashCode()));
            _ = hashes.Add(first.GetHashCode());
            _ = attributes.Add(first);
            _ = attributes.Add(equal);
        }

        Assert.Multiple(() =>
        {
            Assert.That(attributes, Has.Count.EqualTo(count));
            Assert.That(hashes.Count, Is.GreaterThan(count * 0.95));
        });

        TargetProperty Create(int i)
        {
            return attribute switch
            {
                nameof(Speed) => new Speed(time: i),
                nameof(Zone) => new Zone(10, rotation: i),
                nameof(Frame) => new Frame(Plane.WorldXY, name: $"Frame{i}"),
                _ => throw new ArgumentOutOfRangeException(nameof(attribute))
            };
        }
    }

    [Test]
    public void CartesianTargetsRejectUndefinedInputConfiguration()
    {
        var exception = Assert.Throws<ArgumentOutOfRangeException>(() =>
            _ = new CartesianTarget(Plane.WorldXY, RobotConfigurations.Undefined));

        Assert.That(exception!.ParamName, Is.EqualTo("configuration"));
    }

    [TestCase(5)]
    [TestCase(8)]
    public void JointTargetsAllowMechanismSpecificJointCounts(int jointCount)
    {
        var joints = new double[jointCount];
        JointTarget target = new(joints);

        Assert.That(target.Joints, Is.SameAs(joints));
    }

    [Test]
    public void ToolRejectsInvalidCentroid()
    {
        _ = Assert.Throws<ArgumentException>(() => new Tool(Plane.WorldXY, centroid: Point3d.Unset));
    }

    [Test]
    public void JointTargetsRejectNonFiniteValues()
    {
        double[] joints = [0, 0, double.NaN, 0, 0, 0];

        var exception = Assert.Throws<ArgumentException>(() => new JointTarget(joints));

        Assert.That(exception!.Message, Does.Contain("Joint value 2 must be finite."));
    }
}
