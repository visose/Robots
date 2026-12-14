using System.Reflection;
using System.Xml.Linq;
using Rhino.FileIO;
using Rhino.Geometry;

namespace Robots;

static class RobotSystemParser
{
    public static RobotSystem Parse(string xml, Plane basePlane, File3dm? meshDoc, IPostProcessor? postProcessor) =>
        Parse(XElement.Parse(xml), basePlane, meshDoc, postProcessor);

    public static RobotSystem Parse(XElement element, Plane basePlane, File3dm? meshDoc, IPostProcessor? postProcessor)
    {
        string typeName = element.Name.LocalName;

        if (typeName is not ("RobotCell" or nameof(ElementType.RobotSystem)))
            throw new ArgumentException($"Element '{typeName}' should be 'RobotSystem'.");

        _ = GeometryUtil.CheckPlane(basePlane, nameof(basePlane));
        string name = element.GetString("name");
        var manufacturer = ParseManufacturer(element);
        string? controller = element.GetStringOrDefault("controller");
        var definition = ManufacturerCatalog.Get(manufacturer);
        postProcessor ??= CreatePostProcessor(element.GetStringOrDefault("postProcessor"));
        MeshIO? meshes = meshDoc is null ? null : new(meshDoc);
        var mechanicalGroups = element.Elements(XName.Get("Mechanisms"))
            .Select(element => CreateMechanicalGroup(element, meshes))
            .ToList();

        if (mechanicalGroups.Count == 0)
            throw new ArgumentException("Robot systems must contain at least one mechanical group.");

        for (int i = 0; i < mechanicalGroups.Count; i++)
        {
            var group = mechanicalGroups[i];

            if (group.Index != i)
                throw new ArgumentException("Mechanical groups must be numbered consecutively from zero in document order.");

            if (group.Robot.Manufacturer != manufacturer)
            {
                throw new ArgumentException(
                    $"Robot system manufacturer {manufacturer} does not match robot arm manufacturer {group.Robot.Manufacturer}.");
            }
        }

        var io = CreateIO(element.GetElementOrDefault("IO"), manufacturer);
        SystemAttributes attributes = new(name, controller, io, basePlane, postProcessor);

        return definition.CreateSystem(attributes, mechanicalGroups);
    }

    static Manufacturers ParseManufacturer(XElement element)
    {
        string name = element.GetString("manufacturer");

        if (!Enum.TryParse<Manufacturers>(name, out var manufacturer) || !Enum.IsDefined(manufacturer)
            || manufacturer == Manufacturers.All || name.Contains(','))
        {
            throw new ArgumentException($"Manufacturer '{name}' is invalid.");
        }

        return manufacturer;
    }

    static IPostProcessor? CreatePostProcessor(string? name)
    {
        var type = ResolveConcreteType<IPostProcessor>(name, "Post processor");

        if (type is null)
            return null;

        var constructor = type.GetConstructor(
            BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic,
            binder: null,
            Type.EmptyTypes,
            modifiers: null)
            ?? throw new ArgumentException($"Post processor '{name}' must have a parameterless constructor.");

        return (IPostProcessor)constructor.Invoke(null);
    }

    static Type? ResolveConcreteType<T>(string? name, string description)
    {
        if (name is null)
            return null;

        ArgumentException.ThrowIfNullOrWhiteSpace(name);

        var baseType = typeof(T);
        var type = baseType.Assembly.GetType($"{baseType.Namespace}.{name}")
            ?? throw new ArgumentException($"{description} '{name}' was not found in the Robots assembly.");

        if (!type.IsClass || type.IsAbstract || type.ContainsGenericParameters || !baseType.IsAssignableFrom(type))
            throw new ArgumentException($"{description} '{name}' must be a concrete {baseType.Name} implementation.");

        return type;
    }

    static MechanicalGroup CreateMechanicalGroup(XElement element, MeshIO? meshes)
    {
        int index = element.GetIntOrNull("group") ?? 0;
        var mechanisms = element.Elements()
            .Select(element => CreateMechanism(element, meshes))
            .ToList();

        return new(index, mechanisms);
    }

    static Mechanism CreateMechanism(XElement element, MeshIO? meshIO)
    {
        string mechanism = element.Name.LocalName;
        bool isRobotArm = mechanism == nameof(RobotArm);
        string model = element.GetString("model");
        var manufacturer = ParseManufacturer(element);
        string? solverName = element.GetStringOrDefault("solver");

        if (solverName is not null && !isRobotArm)
            throw new ArgumentException("The solver attribute is valid only for robot arms.");

        var solverType = ResolveConcreteType<RobotKinematics>(solverName, "Kinematics solver");
        bool movesRobot = element.GetBoolOrDefault("movesRobot");
        double payload = element.GetDoubleAttribute("payload");

        if (!double.IsFinite(payload) || payload < 0)
            throw new ArgumentException($"Mechanism '{model}' must have a finite, non-negative payload.");

        var basePlane = element.GetElement("Base").ToPlane();
        var jointElements = element.GetElement("Joints").Elements().ToArray();

        if (jointElements.Length == 0)
            throw new ArgumentException($"Mechanism '{model}' must contain joints.");

        if (mechanism == nameof(Track) && (jointElements.Length > 3 || jointElements.Any(j => j.Name.LocalName != "Prismatic")))
            throw new ArgumentException($"Track '{model}' requires one to three prismatic joints.");

        if (mechanism == nameof(Positioner) && (jointElements.Length > 2 || jointElements.Any(j => j.Name.LocalName != "Revolute")))
            throw new ArgumentException($"Positioner '{model}' requires one or two revolute joints.");

        if (isRobotArm && jointElements.Any(j => j.Name.LocalName != "Revolute"))
            throw new ArgumentException($"Robot arm '{model}' requires revolute joints.");

        var joints = new Joint[jointElements.Length];
        var meshes = meshIO?.GetMechanismMeshes(mechanism, model, manufacturer, joints.Length)
            ?? MeshIO.EmptyMechanism(joints.Length);

        MechanismBase mechanismBase = new(basePlane, meshes.Display[0], meshes.Collision[0]);

        for (int i = 0; i < joints.Length; i++)
        {
            var jointElement = jointElements[i];
            double a = jointElement.GetDoubleAttribute("a");
            double d = jointElement.GetDoubleAttribute("d");
            double alpha = jointElement.GetDoubleOrNull("α") ?? double.NaN;
            double theta = jointElement.GetDoubleOrNull("θ") ?? double.NaN;
            int? sign = jointElement.GetIntOrNull("sign");
            Interval range = new(
                jointElement.GetDoubleAttribute("minrange"),
                jointElement.GetDoubleAttribute("maxrange"));

            double maxSpeed = jointElement.GetDoubleAttribute("maxspeed");
            int number = jointElement.GetIntAttribute("number") - 1;

            if (!double.IsFinite(maxSpeed) || maxSpeed <= 0)
                throw new ArgumentException($"Joint {number + 1} in '{model}' must have a finite, positive maximum speed.");

            if (!double.IsFinite(a) || !double.IsFinite(d)
                || (jointElement.Attribute("α") is not null && !double.IsFinite(alpha))
                || (jointElement.Attribute("θ") is not null && !double.IsFinite(theta)))
            {
                throw new ArgumentException($"Joint {number + 1} in '{model}' must have finite geometry values.");
            }

            bool allowUnboundedRange = !isRobotArm && jointElement.Name.LocalName == "Revolute";

            if (double.IsNaN(range.T0) || double.IsNaN(range.T1)
                || double.IsPositiveInfinity(range.T0) || double.IsNegativeInfinity(range.T1)
                || range.T0 > range.T1
                || (!allowUnboundedRange && (!double.IsFinite(range.T0) || !double.IsFinite(range.T1))))
            {
                string requirement = allowUnboundedRange ? "an increasing range with valid bounds" : "a finite, increasing range";
                throw new ArgumentException($"Joint {number + 1} in '{model}' must have {requirement}.");
            }

            if (sign is not (null or -1 or 1))
                throw new ArgumentException($"Joint {number + 1} in '{model}' must have a sign of -1 or 1, or omit it to use the default.");

            if (isRobotArm && number != i)
                throw new ArgumentException($"Robot joints in '{model}' must be numbered consecutively from one in document order.");

            Joint joint = jointElement.Name.LocalName switch
            {
                "Revolute" => new RevoluteJoint(),
                "Prismatic" => new PrismaticJoint(),
                _ => throw new ArgumentException($"Invalid joint type '{jointElement.Name}' in '{model}'.")
            };

            joint.Index = i;
            joint.Number = number;
            joint.A = a;
            joint.D = d;
            joint.Alpha = alpha;
            joint.Theta = theta;
            joint.Sign = sign ?? 0;
            joint.Range = range;
            joint.MaxSpeed = maxSpeed;
            joint.Mesh = meshes.Display[i + 1];
            joint.CollisionMesh = meshes.Collision[i + 1];
            joints[i] = joint;
        }

        Mechanism result = mechanism switch
        {
            nameof(RobotArm) => ManufacturerCatalog.Get(manufacturer).CreateRobot(model, payload, mechanismBase, joints),
            "Positioner" => new Positioner(model, manufacturer, payload, mechanismBase, joints, movesRobot),
            "Track" => new Track(model, manufacturer, payload, mechanismBase, joints, movesRobot),
            "Custom" => new Custom(model, manufacturer, payload, mechanismBase, joints, movesRobot),
            _ => throw new ArgumentException($"Unknown mechanism type '{element.Name}'.")
        };

        if (solverType is not null)
        {
            var robot = (RobotArm)result;
            robot.Solver = RobotKinematics.Create(solverType, robot);
        }

        return result;
    }

    static IO CreateIO(XElement? element, Manufacturers manufacturer)
    {
        var @do = GetNames(element, "DO");
        var di = GetNames(element, "DI");
        var ao = GetNames(element, "AO");
        var ai = GetNames(element, "AI");
        bool useControllerNumbering = element is not null && element.GetBoolOrDefault("useControllerNumbering");
        return new(manufacturer, useControllerNumbering, @do, di, ao, ai);

        static string[] GetNames(XElement? ioElement, string name)
        {
            var element = ioElement?.GetElementOrDefault(name);
            return element is null ? [] : element.GetString("names").Split(',');
        }
    }
}
