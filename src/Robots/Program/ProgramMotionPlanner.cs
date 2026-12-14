using Rhino.Geometry;
using static System.Math;
using static Robots.GeometryMath;
using static Robots.Util;

namespace Robots;

class ProgramMotionPlanner
{
    const double ContinuationStep = 50.0;
    const double AngularStep = PI / 18;

    readonly record struct ZoneCap(int Index, int Group, string Side, double Requested, double Used);
    enum EndpointMode { Interpolated, Direct, Continuation }

    readonly Program _program;
    readonly RobotSystem _robotSystem;
    readonly Target[] _targets;
    readonly double[][] _prevJoints;
    readonly EndpointMode[] _modes;
    readonly MotionTiming _timing;
    int _zoneCapCount;
    ZoneCap _firstZoneCap;
    ZoneCap _worstZoneCap;

    readonly List<MotionSegment> _segments;
    internal SystemTarget? FirstKeyframe { get; private set; }
    internal SystemTarget LastKeyframe { get => field.NotNull(); private set; }
    internal IReadOnlyList<MotionSegment> Segments => _segments;
    internal List<SystemTarget> FixedTargets { get; }

    internal ProgramMotionPlanner(Program program, List<SystemTarget> systemTargets, double stepSize)
    {
        _ = CheckFinite(stepSize, nameof(stepSize), "Step size must be finite.");
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(stepSize);

        _robotSystem = program.RobotSystem;
        _program = program;
        _timing = new(program);
        _segments = new(systemTargets.Count - 1);
        _targets = new Target[_robotSystem.RobotCount];
        _prevJoints = new double[_robotSystem.RobotCount][];
        _modes = new EndpointMode[_robotSystem.RobotCount];

        FixFirstTarget(systemTargets[0]);

        var indexError = _program.Errors.Count == 0
            ? FixTargetMotions(systemTargets, stepSize)
            : 0;

        _timing.AddWarnings();

        if (indexError == -1 && HasFlyby(systemTargets))
        {
            ApplyFlybySegments(systemTargets, stepSize);
            AddZoneCapWarnings();
        }

        FixedTargets = indexError != -1
            ? systemTargets.GetRange(0, indexError + 1)
            : systemTargets;
    }

    void FixFirstTarget(SystemTarget firstTarget)
    {
        if (firstTarget.ProgramTargets.All(target => target.IsJointTarget))
            return;

        var targets = firstTarget.ProgramTargets.Map(x => x.Target);
        var kinematics = _robotSystem.Kinematics(targets);

        foreach (var programTarget in firstTarget.ProgramTargets)
        {
            if (programTarget.IsJointTarget)
                continue;

            var kinematic = kinematics[programTarget.Group];

            if (kinematic.Errors.Count > 0)
            {
                foreach (var error in kinematic.Errors)
                    _program.AddError(error, programTarget.Index, programTarget.Group);
            }

            int robotJointCount = _robotSystem.GetRobotJointCount(programTarget.Group);
            var joints = kinematic.Joints.Length == robotJointCount
                ? kinematic.Joints
                : kinematic.Joints[..robotJointCount];

            programTarget.Target = new JointTarget(joints, programTarget.Target);

            if (_robotSystem.RequiresContinuation(programTarget.Group))
            {
                _program.AddError("First target should be a joint target because this robot needs a known starting joint state.", programTarget.Index, programTarget.Group);
            }
            else
            {
                _program.AddWarning("First target changed to a joint target.", programTarget.Index, programTarget.Group);
            }
        }
    }

    int FixTargetMotions(List<SystemTarget> systemTargets, double stepSize)
    {
        double time = 0;
        for (int i = 0; i < systemTargets.Count; i++)
        {
            if (i == 0)
                SetFirstKinematics(systemTargets, ref time);
            else
                CheckMotionSegment(systemTargets, i, stepSize, ref time);

            if (_program.Errors.Count > 0)
            {
                _program.Duration = time;
                return i;
            }
        }

        _program.Duration = time;
        return -1;
    }

    void SetFirstKinematics(List<SystemTarget> systemTargets, ref double time)
    {
        var systemTarget = systemTargets[0];

        for (int group = 0; group < _targets.Length; group++)
            _targets[group] = systemTarget.ProgramTargets[group].Target;

        var kinematics = _robotSystem.Kinematics(_targets);
        systemTarget.SetTargetKinematics(kinematics, _program);
        CheckUndefined(systemTarget, systemTargets);
        FirstKeyframe = systemTarget.ShallowClone();
        LastKeyframe = FirstKeyframe;
        AddWaitTime(systemTarget, systemTarget, true, ref time);
        AddWaitTime(systemTarget, systemTarget, false, ref time);
        systemTarget.TotalTime = time;

        _ = kinematics.JointSets(_prevJoints);
    }

    void CheckMotionSegment(List<SystemTarget> systemTargets, int index, double stepSize, ref double time)
    {
        var systemTarget = systemTargets[index];
        var previous = systemTargets[index - 1];

        for (int group = 0; group < _modes.Length; group++)
            _modes[group] = GetEndpointMode(systemTarget.ProgramTargets[group]);

        if (HasModeOtherThan(EndpointMode.Interpolated))
            SolveEndpoints(systemTarget, previous);

        if (_program.Errors.Count > 0)
            return;

        // Endpoint solving must not replace the starting reference for path checking.
        _ = previous.JointSets(_prevJoints);
        AddWaitTime(systemTarget, previous, true, ref time);
        var prevStep = InterpolateSegment(systemTarget, previous, stepSize, ref time, out var segmentTime);

        if (_program.Errors.Count > 0)
            return;

        AddWaitTime(systemTarget, prevStep, false, ref time);
        SetInterpolatedEndpoint(systemTarget, prevStep);
        CheckUndefined(systemTarget, systemTargets);
        FinalizeTarget(systemTarget, prevStep, time, segmentTime);
    }

    SystemTarget InterpolateSegment(SystemTarget systemTarget, SystemTarget previous, double stepSize, ref double time, out SegmentSpeed totalSpeed)
    {
        int divisions = GetDivisions(systemTarget, previous, stepSize);
        var prevStep = previous;

        bool reuseEndpoint = divisions == 1 && !HasModeOtherThan(EndpointMode.Direct) && CanReuseEndpoint(systemTarget);
        totalSpeed = default;

        for (int step = 1; step <= divisions; step++)
        {
            double t = step / (double)divisions;
            var interTarget = systemTarget.ShallowClone();

            if (reuseEndpoint)
            {
                _ = systemTarget.JointSets(_prevJoints);
            }
            else
            {
                _ = systemTarget.Lerp(previous, _robotSystem, t, 0.0, 1.0, _targets);
                SolveSample(interTarget, prevStep);
            }

            if (_program.Errors.Count == 0)
                CheckConfigurationChange(prevStep, interTarget);

            var speed = _timing.Measure(interTarget, prevStep, 1.0 / divisions);

            time = AdvanceTime(time, speed.DeltaTime);
            totalSpeed = new(totalSpeed.DeltaTime + speed.DeltaTime, AdvanceTime(totalSpeed.MinTime, speed.MinTime));
            interTarget.DeltaTime = speed.DeltaTime;
            interTarget.MinTime = speed.MinTime;
            interTarget.TotalTime = time;
            AddLineSegment(interTarget);
            prevStep = interTarget;

            if (_program.Errors.Count > 0)
                break;
        }

        return prevStep;
    }

    static bool CanReuseEndpoint(SystemTarget target)
    {
        if (target.ProgramTargets.All(t => !t.IsJointMotion))
            return true;

        // Only explicit arm joints can skip interpolation without resolving configurations or external axes again.
        foreach (var part in target.ProgramTargets)
        {
            if (part.Target is not JointTarget { External.Length: 0 } joint)
                return false;

            // At t = 1 the zero contributed by the start can change the sign of a negative zero in the output.
            foreach (double value in joint.Joints)
            {
                if (value == 0 && double.IsNegative(value))
                    return false;
            }
        }

        return true;
    }

    int GetDivisions(SystemTarget systemTarget, SystemTarget previous, double stepSize)
    {
        int divisions = 1;

        if (systemTarget.ProgramTargets.All(target => target.IsJointMotion))
            return divisions;

        foreach (var target in systemTarget.ProgramTargets)
        {
            var prevTarget = previous.ProgramTargets[target.Group];

            if (!target.IsJointMotion)
                divisions = Max(divisions, GetDivisions(target.GetPrevPlane(prevTarget), target.Plane, stepSize));

            // A stationary TCP can still have a moving base or a coupled robot/frame.
            var joints = _robotSystem.GetJoints(target.Group);
            int robotCount = _robotSystem.GetRobotJointCount(target.Group);
            int first = target.IsJointMotion ? 0 : robotCount;

            for (int i = first; i < joints.Count; i++)
            {
                double end = target.IsJointMotion
                    ? target.Kinematics.Joints[i]
                    : target.Target.External[i - robotCount];
                double step = joints[i] is PrismaticJoint ? stepSize : AngularStep;
                divisions = Max(divisions, MotionSegment.DivisionCount(Abs(end - prevTarget.Kinematics.Joints[i]) / step));
            }

            if (_robotSystem.RedundantJointIndex(target.Group) is int redundant && target.Target.External.Length == 1)
            {
                double delta = target.Target.External[0] - prevTarget.Kinematics.Joints[redundant];
                divisions = Max(divisions, MotionSegment.DivisionCount(Abs(delta) / AngularStep));
            }
        }

        return divisions;
    }

    static int GetDivisions(Plane from, Plane to, double stepSize) =>
        MotionSegment.DivisionCount(Max(from.Origin.DistanceTo(to.Origin) / stepSize, RotationAngle(from, to) / AngularStep));

    void CheckConfigurationChange(SystemTarget from, SystemTarget to)
    {
        for (int group = 0; group < to.ProgramTargets.Count; group++)
        {
            var target = to.ProgramTargets[group];

            if (target.IsJointMotion || target.Kinematics.Configuration == from.ProgramTargets[target.Group].Kinematics.Configuration)
                continue;

            var start = from;
            var end = to;

            // Refine only a branch-changing interval; do not reject a configuration label alone.
            for (int depth = 0; depth < 20; depth++)
            {
                var middle = end.ShallowClone();
                var kinematics = _robotSystem.Kinematics(end.Lerp(start, _robotSystem, 0.5, 0, 1), start.JointSets());

                if (kinematics.Any(solution => solution.Errors.Count > 0))
                {
                    middle.SetTargetKinematics(kinematics, _program, start);
                    return;
                }

                foreach (var part in middle.ProgramTargets)
                    part.Kinematics = kinematics[part.Group];

                if (kinematics[target.Group].Configuration == start.ProgramTargets[target.Group].Kinematics.Configuration)
                    start = middle;
                else
                    end = middle;
            }
        }
    }

    void ApplyFlybySegments(List<SystemTarget> systemTargets, double stepSize)
    {
        _segments.Clear();
        var first = FirstKeyframe.NotNull();
        LastKeyframe = first;
        AddHoldSegment(systemTargets[0].TotalTime);

        _ = first.JointSets(_prevJoints);
        var entryFractions = new double[first.ProgramTargets.Count];
        var exitFractions = new double[first.ProgramTargets.Count];

        for (int i = 1; i < systemTargets.Count; i++)
        {
            var previous = systemTargets[i - 1];
            var current = systemTargets[i];
            double motionStart = previous.TotalTime + LongestWaitTime(current, true);
            double arrival = current.TotalTime - LongestWaitTime(current, false);
            AddHoldSegment(motionStart);
            double entryFraction = SetEntryFractions(systemTargets, i, entryFractions);
            double entryTime = SegmentTime(motionStart, arrival, entryFraction);
            var entry = LastKeyframe;

            if (entry.Index != current.Index || entry.TotalTime < entryTime)
            {
                var end = CreateFractionKeyframe(previous, current, entryFractions, entryTime);
                AddCheckedSegment(new(entry, end), stepSize);
                entry = LastKeyframe;
            }

            if (_program.Errors.Count > 0)
                return;

            if (!HasFlyby(systemTargets, i))
            {
                AddHoldSegment(current.TotalTime);
                continue;
            }

            var next = systemTargets[i + 1];
            double exitFraction = SetExitFractions(systemTargets, i, exitFractions);
            double exitTime = SegmentTime(current.TotalTime, next.TotalTime - LongestWaitTime(next, false), exitFraction);
            var exit = CreateFractionKeyframe(current, next, exitFractions, exitTime);

            if (_program.Errors.Count > 0)
                return;

            AddCheckedSegment(new(entry, exit, current, next), stepSize);

            if (_program.Errors.Count > 0)
                return;
        }
    }

    void AddCheckedSegment(MotionSegment segment, double stepSize)
    {
        if (segment.End.TotalTime <= segment.Start.TotalTime)
        {
            LastKeyframe = segment.End;
            _ = segment.End.JointSets(_prevJoints);
            return;
        }

        int divisions = segment.Corner is null && segment.End.ProgramTargets.All(target => target.IsJointMotion)
            ? 1
            : segment.GetDivisions(_robotSystem, stepSize, AngularStep);

        var samples = new SystemTarget[divisions + 1];
        samples[0] = segment.Start;
        _ = segment.Start.JointSets(_prevJoints);

        for (int i = 1; i <= divisions; i++)
        {
            double time = SegmentTime(segment.Start.TotalTime, segment.End.TotalTime, i / (double)divisions);
            var sample = segment.End.ShallowClone(segment.TargetIndex);
            _ = segment.Lerp(_robotSystem, time, _targets);
            SolveSample(sample, samples[i - 1]);
            SetKeyframeTiming(sample, time, samples[i - 1]);
            samples[i] = sample;

            if (_program.Errors.Count > 0)
            {
                samples = samples[..(i + 1)];
                _program.Duration = time;
                break;
            }
        }

        // Keep the segment geometry; samples provide local IK references for any playback order.
        LastKeyframe = samples[^1];
        _segments.Add(segment with { CheckedSamples = samples });
    }

    void AddHoldSegment(double time)
    {
        var start = LastKeyframe;

        if (time <= start.TotalTime + TimeTol)
            return;

        var end = start.ShallowClone();
        SetKeyframeTiming(end, time, start);
        AddLineSegment(end);
    }

    void AddLineSegment(SystemTarget end)
    {
        // Fine sampling can produce real motion shorter than the warning tolerance.
        if (end.TotalTime > LastKeyframe.TotalTime)
            _segments.Add(new(LastKeyframe, end));

        LastKeyframe = end;
    }

    static bool HasFlyby(List<SystemTarget> systemTargets)
    {
        for (int i = 1; i < systemTargets.Count - 1; i++)
        {
            if (HasFlyby(systemTargets, i))
                return true;
        }

        return false;
    }

    static bool HasFlyby(List<SystemTarget> systemTargets, int index)
    {
        foreach (var target in systemTargets[index].ProgramTargets)
        {
            if (HasFlyby(systemTargets, index, target.Group))
                return true;
        }

        return false;
    }

    static bool HasFlyby(List<SystemTarget> systemTargets, int index, int group) =>
        index > 0
        && index < systemTargets.Count - 1
        && systemTargets[index].ProgramTargets[group].Target.Zone.IsFlyBy
        && LongestWaitTime(systemTargets[index], false) <= TimeTol
        && LongestWaitTime(systemTargets[index + 1], true) <= TimeTol;

    double SetEntryFractions(List<SystemTarget> systemTargets, int index, double[] fractions)
    {
        var previous = systemTargets[index - 1];
        var current = systemTargets[index];
        double min = 1.0;

        for (int group = 0; group < fractions.Length; group++)
        {
            var target = current.ProgramTargets[group];
            fractions[group] = HasFlyby(systemTargets, index, group)
                ? 1.0 - GetZoneFraction(previous.ProgramTargets[group], target, target, "incoming")
                : 1.0;

            min = Min(min, fractions[group]);
        }

        return min;
    }

    double SetExitFractions(List<SystemTarget> systemTargets, int index, double[] fractions)
    {
        var current = systemTargets[index];
        var next = systemTargets[index + 1];
        double max = 0.0;

        for (int group = 0; group < fractions.Length; group++)
        {
            var target = current.ProgramTargets[group];
            fractions[group] = HasFlyby(systemTargets, index, group)
                ? GetZoneFraction(target, next.ProgramTargets[group], target, "outgoing")
                : 0.0;

            max = Max(max, fractions[group]);
        }

        return max;
    }

    double GetZoneFraction(ProgramTarget from, ProgramTarget to, ProgramTarget corner, string side)
    {
        double distance = GetPathDistance(from, to, out bool isCartesianDistance);

        if (distance <= DistanceTol)
            return 0.0;

        var zone = corner.Target.Zone;
        double maxDistance = 0.5 * distance;

        if (isCartesianDistance && zone.Distance > maxDistance + DistanceTol)
            TrackZoneCap(corner, side, zone.Distance, maxDistance);

        return Min(0.5, zone.Distance / distance);
    }

    static double GetPathDistance(ProgramTarget from, ProgramTarget to, out bool isCartesianDistance)
    {
        double distance = from.WorldPlane.Origin.DistanceTo(to.WorldPlane.Origin);

        if (distance > DistanceTol)
        {
            isCartesianDistance = true;
            return distance;
        }

        isCartesianDistance = false;

        var fromJoints = from.Kinematics.Joints;
        var toJoints = to.Kinematics.Joints;
        double sum = 0;

        for (int i = 0; i < fromJoints.Length; i++)
        {
            double delta = toJoints[i] - fromJoints[i];
            sum += delta * delta;
        }

        return Sqrt(sum);
    }

    static double SegmentTime(double start, double end, double t) =>
        start + (end - start) * Clamp(t, 0.0, 1.0);

    SystemTarget CreateFractionKeyframe(SystemTarget previous, SystemTarget current, IReadOnlyList<double> fractions, double time)
    {
        var keyframe = current.ShallowClone();
        _ = current.LerpFractions(previous, _robotSystem, fractions, _targets);
        SolveSample(keyframe, LastKeyframe);
        SetKeyframeTiming(keyframe, time, LastKeyframe);
        return keyframe;
    }

    void SolveSample(SystemTarget sample, SystemTarget previous)
    {
        var kinematics = _robotSystem.Kinematics(_targets, _prevJoints);
        _ = kinematics.JointSets(_prevJoints);
        sample.SetTargetKinematics(kinematics, _program, previous);
    }

    static void SetKeyframeTiming(SystemTarget keyframe, double time, SystemTarget previous)
    {
        time = Max(time, previous.TotalTime);
        keyframe.TotalTime = time;
        keyframe.DeltaTime = time - previous.TotalTime;
        keyframe.MinTime = keyframe.DeltaTime;
    }

    void AddWaitTime(SystemTarget systemTarget, SystemTarget pose, bool runBefore, ref double time)
    {
        double wait = LongestWaitTime(systemTarget, runBefore);

        if (wait <= TimeTol)
            return;

        time = AdvanceTime(time, wait);
        var end = pose.ShallowClone();
        SetKeyframeTiming(end, time, LastKeyframe);
        AddLineSegment(end);
    }

    static double AdvanceTime(double start, double seconds)
    {
        double time = start + seconds;

        if (!double.IsFinite(time))
            throw new ArgumentException("Program duration must be finite. Check target speeds and wait times.");

        return time;
    }

    static double LongestWaitTime(SystemTarget systemTarget, bool runBefore)
    {
        double longest = 0;

        for (int group = 0; group < systemTarget.ProgramTargets.Count; group++)
        {
            var commands = systemTarget.ProgramTargets[group].Commands;
            double wait = 0;

            for (int i = 0; i < commands.Count; i++)
            {
                if (commands[i] is Commands.Wait waitCommand && waitCommand.RunBefore == runBefore)
                    wait += waitCommand.Seconds;
            }

            longest = Max(longest, wait);
        }

        return longest;
    }

    static void FinalizeTarget(SystemTarget systemTarget, SystemTarget prevStep, double time, SegmentSpeed segmentTime)
    {
        systemTarget.TotalTime = time;
        systemTarget.DeltaTime = segmentTime.DeltaTime;
        systemTarget.MinTime = segmentTime.MinTime;

        foreach (var programTarget in systemTarget.ProgramTargets)
            CopyEndpoint(programTarget, prevStep.ProgramTargets[programTarget.Group]);
    }

    void TrackZoneCap(ProgramTarget target, string side, double requested, double used)
    {
        ZoneCap cap = new(target.Index, target.Group, side, requested, used);

        if (_zoneCapCount == 0)
        {
            _firstZoneCap = cap;
            _worstZoneCap = cap;
        }
        else if (CapDelta(cap) > CapDelta(_worstZoneCap))
        {
            _worstZoneCap = cap;
        }

        _zoneCapCount++;
    }

    void AddZoneCapWarnings()
    {
        if (_zoneCapCount == 0)
            return;

        var first = _firstZoneCap;
        var worst = _worstZoneCap;

        _program.AddWarning(
            _zoneCapCount,
            first.Index,
            first.Group,
            () => $"Fly-by zone {first.Requested:0.###} mm exceeds half of the {first.Side} segment; simulation uses {first.Used:0.###} mm on that side.",
            count => $"{count} fly-by zone segments exceed half of an adjacent segment; simulation caps their effective blend distance. Largest cap uses {worst.Used:0.###} mm instead of {worst.Requested:0.###} mm at {_program.TargetReference(worst.Index, worst.Group)}.");
    }

    static double CapDelta(ZoneCap cap) =>
        cap.Requested - cap.Used;

    static void CopyEndpoint(ProgramTarget target, ProgramTarget source)
    {
        target.Kinematics = source.Kinematics;
        target.ChangesConfiguration = source.ChangesConfiguration;
        target.LeadingJoint = source.LeadingJoint;
        target.SpeedType = source.SpeedType;
    }

    EndpointMode GetEndpointMode(ProgramTarget target)
    {
        if (!_robotSystem.RequiresContinuation(target.Group))
            return EndpointMode.Direct;

        return target.Target switch
        {
            CartesianTarget { Motion: Motions.Joint } => EndpointMode.Continuation,
            _ when target.IsJointMotion => EndpointMode.Direct,
            _ => EndpointMode.Interpolated
        };
    }

    void SolveEndpoints(SystemTarget systemTarget, SystemTarget previous)
    {
        for (int group = 0; group < _targets.Length; group++)
        {
            _targets[group] = _modes[group] == EndpointMode.Direct
                ? systemTarget.ProgramTargets[group].Target
                : previous.ProgramTargets[group].Target;
        }

        var kinematics = _robotSystem.Kinematics(_targets, _prevJoints);

        for (int group = 0; group < _modes.Length; group++)
        {
            if (_modes[group] != EndpointMode.Direct)
                continue;

            systemTarget.ProgramTargets[group].SetTargetKinematics(kinematics[group], _program, previous.ProgramTargets[group]);
            _prevJoints[group] = kinematics[group].Joints;
        }

        if (_modes.Contains(EndpointMode.Continuation))
            SolveContinuationEndpoint(systemTarget, previous);
    }

    void SolveContinuationEndpoint(SystemTarget systemTarget, SystemTarget previous)
    {
        var continuations = systemTarget.ProgramTargets
            .Where(target => _modes[target.Group] == EndpointMode.Continuation)
            .ToArray();

        var divisions = continuations.Map(target =>
        {
            var prevTarget = previous.ProgramTargets[target.Group];
            return GetDivisions(target.GetPrevPlane(prevTarget), target.Plane, ContinuationStep);
        });

        int maxSteps = divisions.Max();

        for (int step = 1; step <= maxSteps; step++)
        {
            for (int i = 0; i < continuations.Length; i++)
            {
                var target = continuations[i];
                var prevTarget = previous.ProgramTargets[target.Group];
                double t = Min(1.0, step / (double)divisions[i]);

                var prevPlane = target.GetPrevPlane(prevTarget);
                var plane = _robotSystem.CartesianLerp(prevPlane, target.Plane, t, 0.0, 1.0);
                var external = LerpExternal(prevTarget, target, t);
                _targets[target.Group] = new CartesianTarget(plane, target.Target, configuration: null, Motions.Joint, external);
            }

            var kinematics = _robotSystem.Kinematics(_targets, _prevJoints);
            _ = kinematics.JointSets(_prevJoints);

            if (step < maxSteps && kinematics.All(k => k.Errors.Count == 0))
                continue;

            foreach (var target in continuations)
                target.SetTargetKinematics(kinematics[target.Group], _program, previous.ProgramTargets[target.Group]);

            break;
        }
    }

    double[] LerpExternal(ProgramTarget prevTarget, ProgramTarget target, double t)
    {
        var end = target.Target.External;

        if (end.Length == 0)
            return [];

        if (prevTarget.Target.External.Length == end.Length)
            return JointTarget.Lerp(prevTarget.Target.External, end, t, 0.0, 1.0);

        if (end.Length != 1 || _robotSystem.RedundantJointIndex(target.Group) is not int index)
            throw new InvalidOperationException("External axis counts changed during interpolation.");

        ReadOnlySpan<double> start = [prevTarget.Kinematics.Joints[index]];
        return JointTarget.Lerp(start, end, t, 0.0, 1.0);
    }

    void SetInterpolatedEndpoint(SystemTarget systemTarget, SystemTarget prevStep)
    {
        foreach (var programTarget in systemTarget.ProgramTargets)
        {
            if (_modes[programTarget.Group] != EndpointMode.Interpolated)
                continue;

            programTarget.SetTargetKinematics(prevStep.ProgramTargets[programTarget.Group].Kinematics, _program, prevStep.ProgramTargets[programTarget.Group]);
        }
    }

    void CheckUndefined(SystemTarget systemTarget, List<SystemTarget> systemTargets)
    {
        if (systemTarget.Index < systemTargets.Count - 1)
        {
            int i = systemTarget.Index;
            foreach (var target in systemTarget.ProgramTargets)
            {
                if (target.Kinematics.Configuration != RobotConfigurations.Undefined)
                    continue;

                if (!systemTargets[i + 1].ProgramTargets[target.Group].IsJointMotion)
                {
                    _program.AddError("Undefined configuration (probably due to a singularity) before a linear motion.", target.Index, target.Group);
                }
            }
        }
    }

    bool HasModeOtherThan(EndpointMode mode)
    {
        for (int i = 0; i < _modes.Length; i++)
        {
            if (_modes[i] != mode)
                return true;
        }

        return false;
    }
}
