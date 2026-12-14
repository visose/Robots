using System.Xml.Linq;
using NUnit.Framework;
using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;

namespace Robots.Tests;

public class FileIOTests
{
    [TestCase("maxspeed", "0", "finite, positive maximum speed")]
    [TestCase("maxspeed", "-1", "finite, positive maximum speed")]
    [TestCase("maxspeed", "NaN", "finite, positive maximum speed")]
    [TestCase("maxspeed", "Infinity", "finite, positive maximum speed")]
    [TestCase("a", "NaN", "finite geometry")]
    [TestCase("d", "Infinity", "finite geometry")]
    [TestCase("α", "NaN", "finite geometry")]
    [TestCase("θ", "Infinity", "finite geometry")]
    [TestCase("minrange", "170", "finite, increasing range")]
    [TestCase("minrange", "-INF", "finite, increasing range")]
    [TestCase("maxrange", "INF", "finite, increasing range")]
    [TestCase("maxrange", "NaN", "finite, increasing range")]
    [TestCase("sign", "0", "sign of -1 or 1")]
    [TestCase("sign", "2", "sign of -1 or 1")]
    [TestCase("number", "0", "numbered consecutively")]
    public void RobotLibraryRejectsInvalidJointData(string attribute, string value, string message)
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        xml.Descendants("Revolute").First().SetAttributeValue(attribute, value);

        var error = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY));

        Assert.That(error!.Message, Does.Contain(message));
    }

    [TestCase("NaN")]
    [TestCase("INF")]
    [TestCase("-1")]
    public void RobotLibraryRejectsInvalidPayload(string payload)
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        xml.Descendants("RobotArm").Single().SetAttributeValue("payload", payload);

        var error = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY));

        Assert.That(error!.Message, Does.Contain("payload"));
    }

    [TestCase(Manufacturers.ABB, 7, "Joint 7")]
    [TestCase(Manufacturers.UR, 5, "six joints")]
    public void RobotLibraryRejectsUnsupportedArm(Manufacturers manufacturer, int joints, string message)
    {
        Assert.That(() => TestRobots.PostProcessorRobot(manufacturer, joints), Throws.ArgumentException.With.Message.Contains(message));
    }

    [Test]
    public void NumericalArmWithExplicitAdditionalJointsCanRoundTrip()
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        var joints = xml.Descendants("Joints").Single();

        for (int i = 7; i <= 9; i++)
            joints.Add(XElement.Parse($"""<Revolute number="{i}" a="0" d="15" α="0" θ="0" sign="1" minrange="-180" maxrange="180" maxspeed="90"/>"""));

        var system = FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY);
        double[] values = [0.1, 1, 0.4, 0, 0.5, 0, 0.3, 0.4, 0.5];
        var forward = system.Kinematics([new JointTarget(values)]).Single();
        double[] previous = [.. values];
        previous[^1] += 0.01;
        var inverse = system.Kinematics([new CartesianTarget(forward.Planes[^1])], [previous]).Single();

        Assert.Multiple(() =>
        {
            Assert.That(forward.Errors, Is.Empty);
            Assert.That(inverse.Errors, Is.Empty);
            Assert.That(inverse.Joints, Has.Length.EqualTo(values.Length));
            Assert.That(inverse.Planes, Has.Length.EqualTo(11));
            KinematicsChecks.AssertPose(forward.Planes[^1].ToTransform(), inverse.Planes[^1].ToTransform(), "Nine-axis arm");
        });
    }

    [Test]
    public void RobotLibraryRejectsInvalidBasePlane()
    {
        _ = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(TestRobots.AbbIrb120Xml, Plane.Unset));
    }

    [TestCase("Track", "Prismatic", 4)]
    [TestCase("Track", "Revolute", 1)]
    [TestCase("Positioner", "Revolute", 3)]
    [TestCase("Positioner", "Prismatic", 1)]
    public void RobotLibraryRejectsUnsupportedExternalGeometry(string mechanism, string jointType, int count)
    {
        var xml = WithExternal(mechanism, jointType, count);

        Assert.That(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY), Throws.ArgumentException.With.Message.Contains(mechanism));
    }

    [TestCase("999")]
    [TestCase("All")]
    public void RobotLibraryRequiresConcreteExternalManufacturer(string manufacturer)
    {
        var xml = WithExternal("Track", "Prismatic", 1);
        xml.Descendants("Track").Single().SetAttributeValue("manufacturer", manufacturer);

        Assert.That(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY), Throws.ArgumentException.With.Message.Contains(manufacturer));
    }

    [Test]
    public void RobotLibraryRejectsCompetingRobotBases()
    {
        var xml = WithExternal("Track", "Prismatic", 1);
        var track = xml.Descendants("Track").Single();
        track.SetAttributeValue("movesRobot", true);
        XElement other = new(track);
        other.Element("Base")!.SetAttributeValue("x", 300);
        other.Descendants("Prismatic").Single().SetAttributeValue("number", 8);
        track.AddAfterSelf(other);

        Assert.That(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY), Throws.ArgumentException.With.Message.Contains("movesRobot"));
    }

    [Test]
    public void DefaultPoseKeepsPlanesAndMeshesInMechanismOrder()
    {
        using var doc = CreateRobotMeshDoc(addCollision: true);
        var xml = WithExternal("Track", "Prismatic", 1);
        xml.Descendants("Prismatic").Single().SetAttributeValue("a", 50);
        var system = (IndustrialSystem)FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY, doc);
        var group = system.MechanicalGroups[0];
        var pose = system.DefaultPose;

        Assert.Multiple(() =>
        {
            Assert.That(pose.Planes[0][1].OriginX, Is.EqualTo(50));
            Assert.That(pose.Planes[0][2], Is.EqualTo(Plane.WorldXY));
            Assert.That(pose.Meshes[0][2], Is.SameAs(group.Robot.BaseMesh));
            Assert.That(pose.CollisionMeshes[0][2], Is.SameAs(group.Robot.BaseCollisionMesh));
            Assert.That(pose.Planes[0][^1], Is.EqualTo(group.Robot.Joints[^1].Plane));
            Assert.That(pose.Meshes[0][^1], Is.SameAs(group.Robot.Joints[^1].Mesh));
        });
    }

    [Test]
    public void ExternalAxisNumberingUsesTheActualRobotJointCount()
    {
        var xml = WithExternal("Track", "Prismatic", 1, firstNumber: 6);
        xml.Descendants("Revolute").Last().Remove();
        var system = (SystemAbb)FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY);
        JointTarget target = new(new double[5], external: [28]);
        var solution = system.Kinematics([target]).Single();

        Assert.Multiple(() =>
        {
            Assert.That(solution.Joints, Is.EqualTo((double[])[0, 0, 0, 0, 0, 28]));
            Assert.That(solution.Planes[1].OriginX, Is.EqualTo(28));
            Assert.That(() => system.MechanicalGroups[0].Externals[0].Kinematics(Target.Default), Throws.ArgumentException.With.Message.Contains("external axis"));
        });
    }

    [TestCase(5, 1)]
    [TestCase(6, 7)]
    public void RapidReportsUnsupportedAxisCountsBeforeWritingTargets(int armAxes, int externalAxes)
    {
        var xml = WithExternal("Custom", "Prismatic", externalAxes, firstNumber: armAxes + 1);

        if (armAxes == 5)
            xml.Descendants("Revolute").Last().Remove();

        var system = FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY);
        JointTarget target = new(new double[armAxes], external: new double[externalAxes]);
        Program program = new("P", system, [target]);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Has.One.Contains("RAPID"));
            Assert.That(program.Code, Is.Null);
        });
    }

    static XElement WithExternal(string mechanism, string jointType, int count, int firstNumber = 7)
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        var external = XElement.Parse($"""
            <{mechanism} model="External" manufacturer="ABB" payload="0">
              <Base x="0" y="0" z="0" q1="1" q2="0" q3="0" q4="0"/>
              <Joints/>
            </{mechanism}>
            """);

        for (int i = 0; i < count; i++)
            external.Element("Joints")!.Add(XElement.Parse($"""<{jointType} number="{firstNumber + i}" a="0" d="0" minrange="-100" maxrange="100" maxspeed="90"/>"""));

        xml.Element("Mechanisms")!.Add(external);
        return xml;
    }

    [TestCase("-INF", "INF", 1080, 0)]
    [TestCase("-INF", "90", 91, 1)]
    [TestCase("-90", "INF", -91, 1)]
    public void PositionerAllowsUnboundedLimitsAndChecksFiniteBounds(string minRange, string maxRange, double angle, int errorCount)
    {
        var xml = WithExternal("Positioner", "Revolute", 1);
        var joint = xml.Descendants("Positioner").Single().Descendants("Revolute").Single();
        joint.SetAttributeValue("minrange", minRange);
        joint.SetAttributeValue("maxrange", maxRange);

        var system = (IndustrialSystem)FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY);
        var positioner = system.MechanicalGroups[0].Externals[0];
        double radians = angle.ToRadians();
        var solution = positioner.Kinematics(new JointTarget(new double[6], external: [radians]));

        Assert.Multiple(() =>
        {
            Assert.That(solution.Joints[0], Is.EqualTo(radians));
            Assert.That(solution.Errors, Has.Count.EqualTo(errorCount));
        });
    }

    [TestCase(5)]
    [TestCase(7)]
    public void RobotLibraryRejectsDuplicateOrMissingJointNumbers(int number)
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        xml.Descendants("Revolute").Last().SetAttributeValue("number", number);

        var error = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY));

        Assert.That(error!.Message, Does.Contain("numbered consecutively"));
    }

    [TestCase(6)]
    [TestCase(8)]
    public void RobotLibraryRejectsOverlappingOrMissingExternalJointNumbers(int number)
    {
        var xml = WithExternal("Custom", "Prismatic", 1, number);

        var error = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY));

        Assert.That(error!.Message, Does.Contain("Joint numbers must be unique and consecutive"));
    }

    [TestCase(false)]
    [TestCase(true)]
    public void RobotLibraryRejectsInvalidGroupNumbers(bool duplicate)
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        var group = xml.Element("Mechanisms")!;

        if (duplicate)
            xml.Add(new XElement(group));
        else
            group.SetAttributeValue("group", 1);

        var error = Assert.Throws<ArgumentException>(() => FileIO.ParseRobotSystem(xml.ToString(), Plane.WorldXY));

        Assert.That(error!.Message, Does.Contain("Mechanical groups must be numbered consecutively"));
    }

    [Test]
    public void ListRejectsUnknownElementType()
    {
        _ = Assert.Throws<ArgumentOutOfRangeException>(() => FileIO.List((ElementType)(-1)));
    }

    [Test]
    public void RobotSystemCollisionMeshesFallbackToDisplayMeshes()
    {
        using var doc = CreateRobotMeshDoc(addCollision: false);
        var robot = FileIO.ParseRobotSystem(TestRobots.AbbIrb120Xml, Plane.WorldXY, doc);
        var displayMeshes = robot.DefaultPose.Meshes[0];
        var collisionMeshes = robot.DefaultPose.CollisionMeshes[0];

        Assert.Multiple(() =>
        {
            Assert.That(collisionMeshes, Has.Length.EqualTo(displayMeshes.Length));
            Assert.That(collisionMeshes[0], Is.SameAs(displayMeshes[0]));
            Assert.That(collisionMeshes[6], Is.SameAs(displayMeshes[6]));
        });
    }

    [Test]
    public void CleanerKeepsEveryAncestorOfAnOccupiedLayer()
    {
        using File3dm doc = new();
        var parent = AddParentLayer(doc, "Assembly");
        _ = AddLayer(doc, "Robot", parent);
        var child = doc.AllLayers.Last().Id;
        AddMesh(doc, AddLayer(doc, "0", child), TriangleMesh(0));
        var empty = AddLayer(doc, "1", child);

        Assert.That(File3dmCleaner.FindEmptyLayers(doc), Is.EqualTo(new[] { ("1", empty) }));
    }

    [Test]
    public void RobotMeshesAndCollisionLayerFallbackSurviveDocumentDisposal()
    {
        RobotSystem robot;

        using (var doc = CreateRobotMeshDoc(addCollision: true))
        {
            robot = FileIO.ParseRobotSystem(TestRobots.AbbIrb120Xml, Plane.WorldXY, doc);
            Assert.That(robot.DefaultPose.Meshes[0][0].IsDocumentControlled, Is.False);
        }

        var display = robot.DefaultPose.Meshes[0];
        var collision = robot.DefaultPose.CollisionMeshes[0];

        Assert.Multiple(() =>
        {
            Assert.That(display[0].Vertices.Count, Is.EqualTo(3));
            Assert.That(collision[0].Vertices.Count, Is.EqualTo(6));
            Assert.That(collision[1], Is.SameAs(display[1]));
            Assert.That(collision[2].Vertices.Count, Is.EqualTo(3));
            Assert.That(collision[2], Is.Not.SameAs(display[2]));
            Assert.That(robot.DisplayMesh.Vertices.Count, Is.EqualTo(21));
        });
    }

    [Test]
    public void SelectedCollisionMeshesMatchFullPoseIncludingTheTool()
    {
        using var doc = CreateRobotMeshDoc(addCollision: true);
        var robot = FileIO.ParseRobotSystem(TestRobots.AbbIrb120Xml, Plane.WorldXY, doc);
        Tool tool = new(Plane.WorldXY.WithOrigin(0, 0, 50), mesh: TriangleMesh(0), collisionMesh: TriangleMesh(2));
        var full = RhinoMeshPoser.CreateCollision(robot, [true, true, true, true, true, true, true, true]);
        var selected = RhinoMeshPoser.CreateCollision(robot, [true, false, true, false, false, false, false, true]);

        foreach (double angle in new[] { 0.5, -0.3 })
        {
            var pose = robot.Kinematics([new JointTarget([angle, 1, 0.4, -0.5, 0.7, 0.6], tool)]);
            full.Pose(pose, [tool]);
            selected.Pose(pose, [tool]);

            foreach (int i in new[] { 0, 2, 7 })
                Assert.That(selected.Meshes[i].Vertices.ToFloatArray(), Is.EqualTo(full.Meshes[i].Vertices.ToFloatArray()));

            Assert.That(selected.Meshes[1], Is.Null);
            Assert.That(selected.Meshes[0].Vertices.Count, Is.EqualTo(6));
            Point3d vertex = selected.Meshes[^1].Vertices[0];
            Assert.That(vertex.DistanceTo(pose[0].Planes[^2].PointAt(2, 0, 0)), Is.LessThan(1e-4));
        }
    }

    [Test]
    public void IncompletePosesCannotLeaveStaleMeshGroups()
    {
        var robot = TestRobots.AbbThreeGroup();
        RhinoMeshPoser poser = new(robot);
        var pose = robot.Kinematics([Target.Default, Target.Default, Target.Default]);
        Tool[] tools = [Tool.Default, Tool.Default, Tool.Default];
        poser.Pose(pose, tools);

        Assert.That(() => poser.Pose([pose[0]], tools), Throws.TypeOf<ArgumentOutOfRangeException>());
        Assert.That(() => poser.Pose(pose, [Tool.Default]), Throws.TypeOf<ArgumentOutOfRangeException>());
    }

    [TestCase(false)]
    [TestCase(true)]
    public void ToolUsesCollisionMeshWhenPresent(bool addCollision)
    {
        using var doc = CreateToolMeshDoc(addCollision);
        var tool = FileIO.ParseTool(TestRobots.GripperToolXml, doc);

        Assert.Multiple(() =>
        {
            Assert.That(tool.Mesh.Vertices.Count, Is.EqualTo(3));
            Assert.That(tool.CollisionMesh.Vertices.Count, Is.EqualTo(addCollision ? 6 : 3));
            Assert.That(ReferenceEquals(tool.CollisionMesh, tool.Mesh), Is.EqualTo(!addCollision));
        });
    }

    static File3dm CreateRobotMeshDoc(bool addCollision)
    {
        File3dm doc = new();
        var parentId = AddParentLayer(doc, "RobotArm.ABB.IRB120");

        for (int i = 0; i < 7; i++)
        {
            var layer = AddLayer(doc, i.Text(), parentId);
            AddMesh(doc, layer, TriangleMesh(i));
        }

        if (!addCollision)
            return doc;

        var collisionParentId = AddParentLayer(doc, "RobotArm.ABB.IRB120.Collision");
        var baseCollisionLayer = AddLayer(doc, "0", collisionParentId);
        AddMesh(doc, baseCollisionLayer, TriangleMesh(10));
        AddMesh(doc, baseCollisionLayer, TriangleMesh(20));

        var jointCollisionLayer = AddLayer(doc, "2", collisionParentId);
        AddMesh(doc, jointCollisionLayer, TriangleMesh(30));

        return doc;
    }

    static File3dm CreateToolMeshDoc(bool addCollision)
    {
        File3dm doc = new();
        var displayLayer = AddLayer(doc, "Tool.Gripper");
        AddMesh(doc, displayLayer, TriangleMesh(0));

        if (!addCollision)
            return doc;

        var collisionLayer = AddLayer(doc, "Tool.Gripper.Collision");
        AddMesh(doc, collisionLayer, TriangleMesh(10));
        AddMesh(doc, collisionLayer, TriangleMesh(20));
        return doc;
    }

    static Guid AddParentLayer(File3dm doc, string name)
    {
        _ = AddLayer(doc, name);
        return doc.AllLayers.Last().Id;
    }

    static int AddLayer(File3dm doc, string name, Guid parentId = default)
    {
        Layer layer = new()
        {
            Name = name,
            ParentLayerId = parentId
        };

        doc.AllLayers.Add(layer);
        return doc.AllLayers.Count - 1;
    }

    static void AddMesh(File3dm doc, int layerIndex, Mesh mesh)
    {
        ObjectAttributes attributes = new()
        {
            LayerIndex = layerIndex
        };

        _ = doc.Objects.AddMesh(mesh, attributes);
    }

    static Mesh TriangleMesh(int x)
    {
        Mesh mesh = new();
        _ = mesh.Vertices.Add(x, 0, 0);
        _ = mesh.Vertices.Add(x + 1, 0, 0);
        _ = mesh.Vertices.Add(x, 1, 0);
        _ = mesh.Faces.AddFace(0, 1, 2);
        return mesh;
    }
}
