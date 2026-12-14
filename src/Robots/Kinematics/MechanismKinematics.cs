using Rhino.Geometry;
using static System.Math;
using static Robots.GeometryMath;

namespace Robots;

abstract class MechanismKinematics
{
    protected readonly Mechanism _mechanism;

    protected readonly double[] _a;
    protected readonly double[] _d;

    readonly double[] _cα;
    readonly double[] _sα;

    protected MechanismKinematics(Mechanism mechanism)
    {
        _mechanism = mechanism;

        var joints = _mechanism.Joints;

        _a = joints.Map(joint => joint.A);
        _d = joints.Map(joint => joint.D);

        _cα = joints.Map(joint => Cos(joint.Alpha));
        _sα = joints.Map(joint => Sin(joint.Alpha));
    }

    public KinematicSolution Solve(Target target, PreviousJoints prevJoints, Plane? basePlane, bool includeTool = false)
    {
        int jointCount = _mechanism.Joints.Length;
        KinematicSolution solution = new() { Planes = new Plane[jointCount + (includeTool ? 2 : 1)] };

        // Base plane
        solution.Planes[0] = _mechanism.BasePlane;

        if (basePlane is not null)
        {
            var plane = (Plane)basePlane;
            solution.Planes[0].Orient(ref plane);
        }

        SetJoints(solution, target, prevJoints);
        JointsOutOfRange(solution);

        SetPlanes(solution, target);

        // Even an identity transform updates Rhino's stored plane equations.
        var transform = solution.Planes[0].ToTransform();

        for (int i = 1; i <= jointCount; i++)
            _ = solution.Planes[i].Transform(transform);

        if (includeTool)
        {
            var tcp = target.Tool.Tcp;
            tcp.Orient(ref solution.Planes[jointCount]);
            solution.Planes[^1] = tcp;
        }

        return solution;
    }

    public virtual bool RequiresContinuation => false;
    public virtual int? RedundantJointIndex => null;

    protected virtual void SetJoints(KinematicSolution solution, Target target, PreviousJoints prevJoints) =>
        SetExternalJoints(solution, target);

    protected abstract void SetPlanes(KinematicSolution solution, Target target);

    protected void SetExternalJoints(KinematicSolution solution, Target target)
    {
        solution.Joints = new double[_mechanism.Joints.Length];

        foreach (var joint in _mechanism.Joints)
        {
            if (joint.ExternalIndex >= target.External.Length)
                throw new ArgumentException($"Missing value for external axis {joint.ExternalIndex + 1}.", nameof(target));

            solution.Joints[joint.Index] = target.External[joint.ExternalIndex];
        }
    }

    protected void SetStartPlanes(KinematicSolution solution)
    {
        for (int i = 0; i < _mechanism.Joints.Length; i++)
            solution.Planes[i + 1] = _mechanism.Joints[i].Plane;
    }

    void JointsOutOfRange(KinematicSolution solution)
    {
        foreach (var joint in _mechanism.Joints)
        {
            var r = joint.Range;
            var i = joint.Index;
            var n = solution.Joints[i];

            if (!(r.T0 - 1e-10 < n && n < r.T1 + 1e-10))
            {
                solution.AddError($"Axis {i + 1} is outside the permitted range.");
            }
        }
    }

    protected void ModifiedDH(double[] joints, Span<Transform> transforms, int firstJoint = 0)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(transforms.Length, joints.Length, nameof(transforms));

        for (int i = firstJoint; i < joints.Length; i++)
        {
            var c = Cos(joints[i]);
            var s = Sin(joints[i]);
            Transform current = default;

            current.Set(
                c, -s, 0, _a[i],
                s * _cα[i], c * _cα[i], -_sα[i], -_d[i] * _sα[i],
                s * _sα[i], c * _sα[i], _cα[i], _d[i] * _cα[i]);

            transforms[i] = i == 0 ? current : transforms[i - 1] * current;
        }
    }

    protected static double GetChainLength(IReadOnlyList<Joint> joints)
    {
        double length = 0;

        for (int i = 0; i < joints.Count; i++)
            length += Hypot(joints[i].A, joints[i].D);

        return length;
    }

    protected void DH(double[] joints, Span<Transform> transforms, int firstJoint = 0)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(transforms.Length, joints.Length, nameof(transforms));

        for (int i = firstJoint; i < joints.Length; i++)
        {
            var c = Cos(joints[i]);
            var s = Sin(joints[i]);
            Transform current = default;

            current.Set(
                c, -s * _cα[i], s * _sα[i], _a[i] * c,
                s, c * _cα[i], -c * _sα[i], _a[i] * s,
                   0, _sα[i], _cα[i], _d[i]
                );

            transforms[i] = i == 0 ? current : transforms[i - 1] * current;
        }
    }
}
