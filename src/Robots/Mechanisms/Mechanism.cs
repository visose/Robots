using Rhino.Geometry;

namespace Robots;

public abstract class Mechanism
{
    Plane _basePlane;

    public Manufacturers Manufacturer { get; }
    public double Payload { get; }
    public ref Plane BasePlane => ref _basePlane;
    public Mesh BaseMesh { get; }
    public Mesh BaseCollisionMesh { get; }
    public Joint[] Joints { get; }
    public bool MovesRobot { get; }
    public Mesh DisplayMesh { get; }
    public string Model { get; }

    internal MechanismKinematics Solver { get => field ??= CreateSolver(); set; }

    internal Mechanism(string model, Manufacturers manufacturer, double payload, MechanismBase mechanismBase, Joint[] joints, bool movesRobot)
    {
        Manufacturer = manufacturer;
        Model = $"{manufacturer}.{model}";
        Payload = payload;
        BasePlane = mechanismBase.Plane;
        BaseMesh = mechanismBase.Mesh;
        BaseCollisionMesh = mechanismBase.CollisionMesh;
        MovesRobot = movesRobot;
        Joints = joints;
        InitJoints();
        DisplayMesh = CreateDisplayMesh();

        SetStartPlanes();
    }

    void InitJoints()
    {
        var joints = Joints;

        var alphas = DefaultAlpha;
        var thetas = DefaultTheta;
        var signs = DefaultSign;

        for (int i = 0; i < joints.Length; i++)
        {
            var joint = joints[i];

            if (joint is RevoluteJoint)
                joint.MaxSpeed = joint.MaxSpeed.ToRadians();

            joint.Alpha = double.IsNaN(joint.Alpha)
                ? JointDefault(alphas, i, 0.0, "α")
                : joint.Alpha.ToRadians();

            joint.Theta = double.IsNaN(joint.Theta)
                ? JointDefault(thetas, i, 0.0, "θ")
                : joint.Theta.ToRadians();

            if (joint.Sign == 0)
                joint.Sign = JointDefault(signs, i, 1, "sign");

            var range = joint.Range;
            range.T0 = DegreeToRadian(range.T0, i);
            range.T1 = DegreeToRadian(range.T1, i);
            range.MakeIncreasing();
            joint.Range = range;
        }

        T JointDefault<T>(T[]? defaults, int index, T standard, string attribute)
        {
            if (defaults is null)
                return standard;

            if (index >= defaults.Length)
                throw new ArgumentException($"Joint {index + 1} in '{Model}' requires an explicit {attribute} value.");

            return defaults[index];
        }
    }

    Mesh CreateDisplayMesh()
    {
        Mesh mesh = new();
        mesh.Append(Joints.Select(joint => joint.Mesh).Prepend(BaseMesh));
        _ = mesh.Transform(BasePlane.ToTransform());
        return mesh;
    }

    public KinematicSolution Kinematics(Target target, double[]? prevJoints = null, Plane? basePlane = null)
    {
        int jointCount = Joints.Length;

        if (this is RobotArm robot)
        {
            if (target is JointTarget jointTarget && jointTarget.Joints.Length != jointCount)
            {
                throw new ArgumentException(
                    $"Joint target must contain {jointCount} value(s), but {jointTarget.Joints.Length} were supplied.",
                    nameof(target));
            }

            if (target.ExternalCustom is { Length: > 0 })
                throw new ArgumentException("Custom external axis values supplied, but a standalone robot arm does not have external axes.", nameof(target));

            int externalCount = target.External.Length;
            int? redundantJoint = robot.Solver.RedundantJointIndex;

            if (redundantJoint is null && externalCount > 0)
                throw new ArgumentException("External axis values supplied, but a standalone robot arm does not have external axes.", nameof(target));

            if (redundantJoint is not null && externalCount > 1)
                throw new ArgumentException($"{externalCount} external axis value(s) supplied, but at most one redundant joint value is accepted.", nameof(target));
        }

        if (prevJoints is not null)
        {
            if (prevJoints.Length != jointCount)
                throw new ArgumentException($"Previous joints must contain {jointCount} value(s), but {prevJoints.Length} were supplied.", nameof(prevJoints));

            _ = Util.CheckFinite(prevJoints, nameof(prevJoints), i => $"Previous joint value {i} must be finite.");
        }

        return Solver.Solve(target, new(prevJoints), basePlane);
    }

    internal KinematicSolution Kinematics(Target target, PreviousJoints prevJoints, Plane? basePlane) =>
        Solver.Solve(target, prevJoints, basePlane);

    private protected abstract MechanismKinematics CreateSolver();
    protected abstract void SetStartPlanes();
    protected virtual double[]? DefaultAlpha => null;
    protected virtual double[]? DefaultTheta => null;
    protected virtual int[]? DefaultSign => null;

    public abstract double DegreeToRadian(double degree, int i);
    public abstract double RadianToDegree(double radian, int i);

    public override string ToString() => $"{GetType().Name} ({Model})";
}
