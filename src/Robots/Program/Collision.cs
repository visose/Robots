using Rhino.Geometry;
#if RHINOCOMMON
using static Robots.Util;
#endif

namespace Robots;

#if RHINO3DM
public class Collision
{
    public bool HasCollision => throw NotSupported();
    public Mesh[] Meshes => throw NotSupported();
    public SystemTarget CollisionTarget => throw NotSupported();

    internal Collision(Program program, IReadOnlyList<int> first, IReadOnlyList<int> second, Mesh? environment, int environmentPlane, double linearStep, double angularStep)
    {
        throw NotSupported();
    }

    static NotSupportedException NotSupported() => new("Collisions are not available when Robots is built against rhino3dm.");
}

#else
public class Collision
{
    readonly Program _program;
    readonly RobotSystem _system;
    readonly double _linearStep;
    readonly double _angularStep;
    readonly int[] _first;
    readonly int[] _second;
    readonly bool[] _selected;
    readonly Mesh? _environment;
    readonly int _environmentPlane;

    public Mesh[]? Meshes { get; private set; }
    public SystemTarget? CollisionTarget { get; private set; }
    public bool HasCollision => CollisionTarget is not null;

    internal Collision(Program program, IReadOnlyList<int> first, IReadOnlyList<int> second, Mesh? environment, int environmentPlane, double linearStep, double angularStep)
    {
        _program = program;
        _system = program.RobotSystem;
        _linearStep = CheckPositive(linearStep, nameof(linearStep));
        _angularStep = CheckPositive(angularStep, nameof(angularStep));
        _environment = environment;
        ArgumentOutOfRangeException.ThrowIfLessThan(environmentPlane, -1);
        _environmentPlane = environmentPlane;

        int meshCount = _system.DefaultPose.CollisionMeshes.Sum(group => group.Length + 1) + (environment is null ? 0 : 1);
        _selected = new bool[meshCount];
        _first = ValidateSet(first, nameof(first), meshCount);
        _second = ValidateSet(second, nameof(second), meshCount);
        ValidateEnvironmentPlane(environmentPlane);

        Collide();
    }

    int[] ValidateSet(IReadOnlyList<int> indices, string name, int meshCount)
    {
        var result = new int[indices.Count];

        for (int i = 0; i < indices.Count; i++)
        {
            int index = indices[i];
            int resolved = index < 0 ? meshCount + index : index;

            if (resolved < 0 || resolved >= meshCount)
                throw new ArgumentOutOfRangeException(name, index, $"Collision mesh index {index} is outside the available mesh range {-meshCount}..{meshCount - 1}.");

            _selected[resolved] = true;
            result[i] = resolved;
        }

        return result;
    }

    void ValidateEnvironmentPlane(int environmentPlane)
    {
        if (_environment is null || _environmentPlane == -1)
            return;

        if (_program.Targets.Count == 0)
            throw new InvalidOperationException("Collision checking requires at least one target.");

        int planeCount = _program.Targets[0].ProgramTargets.Sum(t => t.Kinematics.Planes.Length);

        if (_environmentPlane >= planeCount)
            throw new ArgumentOutOfRangeException(nameof(environmentPlane), environmentPlane, $"Environment plane index is outside the posed robot plane range 0..{planeCount - 1}.");
    }

    static double CheckPositive(double value, string name)
    {
        _ = CheckFinite(value, name);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(value, name);
        return value;
    }

    void Collide()
    {
        if (!_program.HasSimulation)
            throw new InvalidOperationException("Collision checking requires a valid simulation pose.");

        var segments = _program.MotionSegments;

        object gate = new();
        int collisionPosition = int.MaxValue;

        // Each interval also owns stationary targets before it. The last iteration
        // covers any remaining targets, including programs with no motion.
        _ = Parallel.For(0, segments.Count + 1, () => new Sampler(this), (position, state, sampler) =>
        {
            int previous = position == 0 ? -1 : segments[position - 1].TargetIndex;
            int next = position == segments.Count ? _program.Targets.Count : segments[position].TargetIndex;

            for (int i = previous + 1; i < next; i++)
            {
                var target = _program.Targets[i];

                if (sampler.CheckTarget(target) is { } meshes)
                {
                    Record(target, meshes);
                    return sampler;
                }
            }

            if (position < segments.Count && sampler.CheckSegment(segments[position], state) is { } hit)
                Record(_program.Targets[next], hit);

            return sampler;

            void Record(SystemTarget target, Mesh[] meshes)
            {
                lock (gate)
                {
                    if (position < collisionPosition)
                    {
                        Meshes = meshes;
                        CollisionTarget = target;
                        collisionPosition = position;
                    }
                }

                state.Break();
            }
        }, _ => { });
    }

    class Sampler(Collision check)
    {
        readonly RhinoMeshPoser _poser = RhinoMeshPoser.CreateCollision(check._system, check._selected);
        readonly Mesh[] _first = new Mesh[check._first.Length];
        readonly Mesh[] _second = new Mesh[check._second.Length];
        readonly Target[] _targets = new Target[check._system.RobotCount];
        readonly Tool[] _tools = new Tool[check._system.RobotCount];
        readonly double[][] _previous = new double[check._system.RobotCount][];

        public Mesh[]? CheckTarget(SystemTarget target)
        {
            for (int i = 0; i < _tools.Length; i++)
                _tools[i] = target.ProgramTargets[i].Target.Tool;

            return FindCollision(target.ProgramTargets.Map(t => t.Kinematics));
        }

        public Mesh[]? CheckSegment(MotionSegment segment, ParallelLoopState state)
        {
            int divisions = segment.GetDivisions(check._system, check._linearStep, check._angularStep);
            var target = check._program.Targets[segment.TargetIndex];
            int firstSample = 1;

            for (int i = 0; i < _tools.Length; i++)
            {
                _tools[i] = target.ProgramTargets[i].Target.Tool;

                if (_tools[i] != segment.Start.ProgramTargets[i].Target.Tool)
                    firstSample = 0;
            }

            for (int i = firstSample; i <= divisions && !state.ShouldExitCurrentIteration; i++)
            {
                double t = i / (double)divisions;
                double time = segment.Start.TotalTime + ((segment.End.TotalTime - segment.Start.TotalTime) * t);
                _ = segment.Lerp(check._system, time, _targets);
                _ = segment.PreviousSample(time).JointSets(_previous);
                var kinematics = check._system.Kinematics(_targets, _previous);

                if (FindCollision(kinematics) is { } meshes)
                    return meshes;
            }

            return null;
        }

        Mesh[]? FindCollision(IReadOnlyList<KinematicSolution> kinematics)
        {
            ThrowIfKinematicErrors(kinematics);
            _poser.Pose(kinematics, _tools);
            var meshes = _poser.Meshes;

            if (check._environment is not null && check._selected[^1])
            {
                meshes[^1] = check._environment;

                if (check._environmentPlane != -1)
                {
                    var plane = GetPlane(kinematics, check._environmentPlane);
                    meshes[^1] = RhinoMeshPoser.Transformed(check._environment, plane.ToTransform());
                }
            }

            for (int i = 0; i < _first.Length; i++)
                _first[i] = meshes[check._first[i]];

            for (int i = 0; i < _second.Length; i++)
                _second[i] = meshes[check._second[i]];

            var clashes = Rhino.Geometry.Intersect.MeshClash.Search(_first, _second, 1, 1);
            return clashes.Length == 0 ? null : [clashes[0].MeshA, clashes[0].MeshB];
        }
    }

    static void ThrowIfKinematicErrors(IReadOnlyList<KinematicSolution> kinematics)
    {
        List<string>? errors = null;

        foreach (var solution in kinematics)
        {
            foreach (var error in solution.Errors)
                (errors ??= []).Add(error);
        }

        if (errors is not null)
            throw new InvalidOperationException($"Collision interpolation produced kinematic errors: {string.Join(" ", errors)}");
    }

    static Plane GetPlane(IReadOnlyList<KinematicSolution> kinematics, int index)
    {
        foreach (var solution in kinematics)
        {
            if (index < solution.Planes.Length)
                return solution.Planes[index];

            index -= solution.Planes.Length;
        }

        throw new ArgumentOutOfRangeException(nameof(index), "Environment plane index is outside the posed robot planes.");
    }
}
#endif
