using Rhino.Geometry;
using static System.Math;
using static Robots.GeometryMath;

namespace Robots;

readonly record struct NumericalKinematicsSettings(bool UseModifiedDH, int? Redundant);

class NumericalKinematics(RobotArm robot, bool useModifiedDH, int? redundant) : RobotKinematics(robot)
{
    readonly int _jointCount = robot.Joints.Length;
    readonly bool _useModifiedDH = useModifiedDH;
    readonly int? _redundant = redundant;
    readonly double[] _midJoints = robot.Joints.Map(j => j.Range.Mid);

    public NumericalKinematics(RobotArm robot)
        : this(robot, robot.NumericalSettings.UseModifiedDH, robot.NumericalSettings.Redundant) { }

    public override bool CanSolve(RobotArm robot)
    {
        for (int i = 0; i < robot.Joints.Length; i++)
        {
            if (robot.Joints[i] is not RevoluteJoint)
                return false;
        }

        return true;
    }

    public override bool RequiresContinuation => true;
    public override int? RedundantJointIndex => _redundant;

    protected override InverseSolutions GetInverseSolutions(
        Transform transform,
        double[] external,
        PreviousJoints prevJoints,
        RobotConfigurations? requested)
    {
        var joints = SolveInverse(transform, external, prevJoints, out var errors);
        return new(
            [new(joints, RobotConfigurations.None, errors)],
            []);
    }

    protected override bool TryGetConfiguration(
        double[] joints,
        out RobotConfigurations configuration)
    {
        configuration = RobotConfigurations.None;
        return true;
    }

    protected override void ForwardKinematics(double[] joints, Span<Transform> transforms) =>
        UpdateTransforms(joints, transforms, 0);

    void UpdateTransforms(double[] joints, Span<Transform> transforms, int firstJoint)
    {
        if (_useModifiedDH)
            ModifiedDH(joints, transforms, firstJoint);
        else
            DH(joints, transforms, firstJoint);
    }

    double[] SolveInverse(Transform t, double[] external, PreviousJoints prevJoints, out List<string> errors)
    {
        const double max = 0.3;

        errors = [];
        var previous = prevJoints.HasValue ? prevJoints.Values : _midJoints.AsSpan();
        var joints = previous.ToArray();
        Span<double> error = stackalloc double[6];
        Span<double> deltas = _jointCount <= MaxStackJoints ? stackalloc double[_jointCount] : new double[_jointCount];
        Span<Transform> transforms = _jointCount <= MaxStackJoints
            ? stackalloc Transform[_jointCount]
            : new Transform[_jointCount];

        // Each joint contributes one contiguous column of six derivatives. A fixed joint keeps its zero column.
        Span<double> jacobian = _jointCount <= MaxStackJoints
            ? stackalloc double[6 * _jointCount]
            : new double[6 * _jointCount];

        jacobian.Clear();

        if (_redundant is int redundant)
            joints[redundant] = external.Length > 0 ? external[0] : previous[redundant];

        for (int i = 0; i < 400; i++)
        {
            bool solved = false;

            for (int attempt = 0; attempt < 20; attempt++)
            {
                ForwardKinematics(joints, transforms);
                var forward = transforms[^1];
                Subtract(ref forward, ref t, error);

                if (Converged(error))
                    return joints;

                FillJacobian(joints, ref forward, transforms, jacobian);

                if (TryGetDeltas(jacobian, error, deltas))
                {
                    solved = true;
                    break;
                }

                for (int j = 0; j < joints.Length; j++)
                {
                    if (j != _redundant)
                        joints[j] += 1e-3;
                }
            }

            if (!solved)
            {
                errors.Add("Target near singularity.");
                return joints;
            }

            double maxValue = 0;

            foreach (double delta in deltas)
                maxValue = Max(maxValue, Abs(delta));

            if (maxValue > max)
            {
                var value = maxValue / max;

                for (int j = 0; j < deltas.Length; j++)
                    deltas[j] /= value;
            }

            for (int j = 0; j < deltas.Length; j++)
                joints[j] += j == _redundant ? 0 : deltas[j];
        }

        errors.Add("Target out of reach.");
        return joints;
    }

    void FillJacobian(double[] joints, ref Transform f, Span<Transform> transforms, Span<double> jacobian)
    {
        const double step = 0.001;
        const double step2 = step * 2;

        // Work backwards so the transforms before each perturbed joint still describe the original pose.
        for (int i = joints.Length - 1; i >= 0; i--)
        {
            if (i == _redundant)
                continue;

            double original = joints[i];
            joints[i] += step;
            UpdateTransforms(joints, transforms, i);
            var d = transforms[^1];
            joints[i] = original;

            var column = jacobian.Slice(6 * i, 6);
            column[0] = (d[0, 3] - f[0, 3]) / step;
            column[1] = (d[1, 3] - f[1, 3]) / step;
            column[2] = (d[2, 3] - f[2, 3]) / step;
            column[3] = (d[2, 0] * f[1, 0] + d[2, 1] * f[1, 1] + f[1, 2] * d[2, 2] - d[1, 0] * f[2, 0] - f[2, 1] * d[1, 1] - d[1, 2] * f[2, 2]) / step2;
            column[4] = (f[2, 0] * d[0, 0] + d[0, 1] * f[2, 1] + d[0, 2] * f[2, 2] - d[2, 0] * f[0, 0] - d[2, 1] * f[0, 1] - f[0, 2] * d[2, 2]) / step2;
            column[5] = (d[1, 0] * f[0, 0] + f[0, 1] * d[1, 1] + d[1, 2] * f[0, 2] - f[1, 0] * d[0, 0] - d[0, 1] * f[1, 1] - d[0, 2] * f[1, 2]) / step2;
        }
    }

    static bool Converged(ReadOnlySpan<double> error)
    {
        Vector3d position = new(error[0], error[1], error[2]);
        Vector3d rotation = new(error[3], error[4], error[5]);
        return position.SquareLength <= 1e-10 && rotation.SquareLength <= 1e-16;
    }

    static void Subtract(ref Transform f, ref Transform t, Span<double> error)
    {
        var relative = t * RigidInverse(f);
        var rotation = relative.RotationVector();
        error[0] = t.M03 - f.M03;
        error[1] = t.M13 - f.M13;
        error[2] = t.M23 - f.M23;
        error[3] = rotation.X;
        error[4] = rotation.Y;
        error[5] = rotation.Z;
    }

    static bool TryGetDeltas(ReadOnlySpan<double> jacobian, ReadOnlySpan<double> error, Span<double> deltas)
    {
        int rows = error.Length;
        int columns = deltas.Length;
        int n = Min(rows, columns);
        int stride = 2 * n;
        bool wide = rows < columns;

        // Form [JᵀJ | I] or [JJᵀ | I] directly. The square block is at most 6 × 6.
        Span<double> values = stackalloc double[n * stride];
        values.Clear();

        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j <= i; j++)
            {
                double dot = 0;

                if (wide)
                {
                    for (int k = 0; k < columns; k++)
                        dot += jacobian[k * rows + i] * jacobian[k * rows + j];
                }
                else
                {
                    for (int k = 0; k < rows; k++)
                        dot += jacobian[i * rows + k] * jacobian[j * rows + k];
                }

                values[i * stride + j] = values[j * stride + i] = dot;
            }

            values[i * stride + n + i] = 1;
        }

        if (!TryInvert(values, n))
            return false;

        // Apply the pseudoinverse without materializing it. Keep the order of the two products.
        for (int joint = 0; joint < columns; joint++)
        {
            double delta = 0;

            for (int row = 0; row < rows; row++)
            {
                double entry = 0;

                if (wide)
                {
                    for (int k = 0; k < n; k++)
                        entry += jacobian[joint * rows + k] * values[k * stride + n + row];
                }
                else
                {
                    for (int k = 0; k < n; k++)
                        entry += values[joint * stride + n + k] * jacobian[k * rows + row];
                }

                delta += error[row] * entry;
            }

            if (!double.IsFinite(delta))
                return false;

            deltas[joint] = delta;
        }

        return true;
    }

    static bool TryInvert(Span<double> values, int n)
    {
        const double tolerance = 1e-6;
        int stride = 2 * n;

        for (int i = 0; i < n; i++)
        {
            int row = i * stride;
            double pivot = values[row + i];

            if (!double.IsFinite(pivot) || pivot == 0 || (i == n - 1 && Abs(pivot) < tolerance))
                return false;

            for (int j = i + 1; j < n; j++)
            {
                int next = j * stride;
                double factor = values[next + i] / pivot;

                for (int k = i + 1; k < stride; k++)
                    values[next + k] -= factor * values[row + k];
            }
        }

        // Back-substitute the lower triangle of the symmetric inverse into the right half.
        for (int i = 0; i < n; i++)
        {
            for (int j = n - 1; j >= i; j--)
            {
                int row = j * stride;
                double value = values[row + n + i];

                for (int k = j + 1; k < n; k++)
                    value -= values[row + k] * values[k * stride + n + i];

                value /= values[row + j];
                values[row + n + i] = values[i * stride + n + j] = value;
            }
        }

        return true;
    }
}
