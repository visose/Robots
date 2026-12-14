using static System.Math;
using static Robots.GeometryMath;
using static Robots.Util;

namespace Robots;

readonly record struct SegmentSpeed(double DeltaTime, double MinTime);

class MotionTiming(Program program)
{
    readonly record struct JointSpeed(double Time, int LeadingJoint);

    readonly Warning _stationary = new();
    readonly Warning _rotation = new();
    readonly Warning _axis = new();
    readonly Warning _external = new();

    public SegmentSpeed Measure(SystemTarget current, SystemTarget previous, double timeScale)
    {
        double slowestDelta = 0;
        double slowestMinTime = 0;

        foreach (var target in current.ProgramTargets)
        {
            var start = previous.ProgramTargets[target.Group];
            var joints = program.RobotSystem.GetJoints(target.Group);
            var (axis, external) = GetJointSpeeds(target, start, joints);
            var (time, type) = GetLimit(target, start, axis.Time, external.Time, timeScale);
            slowestDelta = Max(slowestDelta, time);
            slowestMinTime = Max(slowestMinTime, axis.Time);

            target.SpeedType = time < TimeTol ? SpeedType.Tcp : type;
            target.LeadingJoint = target.SpeedType == SpeedType.External ? external.LeadingJoint : axis.LeadingJoint;

            // The stationary warning applies to the whole move, regardless of sampling density.
            if (time < TimeTol * timeScale)
                _stationary.Track(target);

            switch (target.SpeedType)
            {
                case SpeedType.Rotation:
                    _rotation.Track(target);
                    break;
                case SpeedType.Axis:
                    _axis.Track(target);
                    break;
                case SpeedType.External:
                    _external.Track(target);
                    break;
            }
        }

        return new(slowestDelta, slowestMinTime);
    }

    static (double Time, SpeedType Type) GetLimit(ProgramTarget target, ProgramTarget previous, double axisTime, double externalTime, double timeScale)
    {
        var speed = target.Target.Speed;

        if (speed.Time > 0)
            return (speed.Time * timeScale, SpeedType.Tcp);

        var from = target.GetPrevPlane(previous);
        var to = target.Plane;
        double linearTime = from.Origin.DistanceTo(to.Origin) / speed.TranslationSpeed;
        double rotationTime = RotationAngle(from, to) / speed.RotationSpeed;

        // Strict comparisons preserve priority for ties in the order TCP, rotation, axis, external.
        var limit = (Time: linearTime, Type: SpeedType.Tcp);

        if (rotationTime > limit.Time)
            limit = (rotationTime, SpeedType.Rotation);

        if (axisTime > limit.Time)
            limit = (axisTime, SpeedType.Axis);

        if (externalTime > limit.Time)
            limit = (externalTime, SpeedType.External);

        return limit;
    }

    static (JointSpeed Axis, JointSpeed External) GetJointSpeeds(ProgramTarget target, ProgramTarget previous, IReadOnlyList<Joint> joints)
    {
        JointSpeed axis = new(0, -1);
        JointSpeed external = new(0, -1);
        var from = previous.Kinematics.Joints;
        var to = target.Kinematics.Joints;
        var speed = target.Target.Speed;

        for (int i = 0; i < to.Length; i++)
        {
            var joint = joints[i];
            double distance = Abs(to[i] - from[i]);
            double time = distance / joint.MaxSpeed;

            if (time > axis.Time)
                axis = new(time, i);

            if (joint.ExternalIndex < 0)
                continue;

            double limit = joint switch
            {
                PrismaticJoint => speed.TranslationExternal,
                RevoluteJoint => speed.RotationExternal,
                _ => throw Unsupported(joint)
            };

            double externalTime = distance / Min(joint.MaxSpeed, limit);

            if (externalTime > external.Time)
                external = new(externalTime, i);
        }

        return (axis, external);
    }

    public void AddWarnings()
    {
        _stationary.Report(program,
            _ => "Position and orientation do not change.",
            (count, _) => $"Position and orientation do not change for {count} targets.");

        _rotation.Report(program,
            _ => "Rotation speed limit reached.",
            (count, _) => $"Rotation speed limit reached in {count} targets.");

        _axis.Report(program,
            joint => $"Axis {joint + 1} speed limit reached.",
            (count, joint) => $"Axis speed limit reached in {count} targets; first affected axis is {joint + 1}.");

        _external.Report(program,
            joint => $"External axis {joint + 1} speed limit reached.",
            (count, joint) => $"External axis speed limit reached in {count} targets; first affected axis is {joint + 1}.");
    }

    class Warning
    {
        int _count;
        int _lastIndex = -1;
        (int Index, int Group, int Joint) _first;

        public void Track(ProgramTarget target)
        {
            if (target.Index == _lastIndex)
                return;

            if (_count == 0)
                _first = (target.Index, target.Group, target.LeadingJoint);

            _lastIndex = target.Index;
            _count++;
        }

        public void Report(Program program, Func<int, string> singular, Func<int, int, string> plural)
        {
            program.AddWarning(_count, _first.Index, _first.Group, () => singular(_first.Joint), count => plural(count, _first.Joint));
        }
    }
}
