using Rhino.Geometry;

namespace Robots;

public class SimulationPose(IReadOnlyList<KinematicSolution> kinematics, int index)
{
    public IReadOnlyList<KinematicSolution> Kinematics { get; internal set; } = kinematics;
    public int TargetIndex { get; internal set; } = index;
    public double CurrentTime { get; internal set; }
    public Plane GetLastPlane(int group)
    {
        var planes = Kinematics[group].Planes;
        return planes[^1];
    }
}

class Simulation
{
    readonly RobotSystem _robotSystem;
    readonly SystemTarget _lastTarget;
    readonly IReadOnlyList<MotionSegment> _segments;
    readonly double _duration;
    readonly double[][] _prevJoints;
    readonly Target[] _targets;

    internal SimulationPose CurrentSimulationPose { get; }

    public Simulation(Program program, SystemTarget firstTarget, SystemTarget lastTarget)
    {
        _robotSystem = program.RobotSystem;
        _lastTarget = lastTarget;
        _segments = program.MotionSegments;
        _duration = program.Duration;
        _prevJoints = new double[firstTarget.ProgramTargets.Count][];
        _targets = new Target[firstTarget.ProgramTargets.Count];

        var kinematics = firstTarget.ProgramTargets.Map(t => t.Kinematics);
        CurrentSimulationPose = new(kinematics, firstTarget.Index);
    }

    public void Step(double time, bool isNormalized)
    {
        if (isNormalized)
            time *= _duration;

        time = Math.Clamp(time, 0, _duration);

        // A final tool change can take effect without adding a timed segment.
        if (time == _duration || _segments.Count == 0)
        {
            SetCurrentPose(_lastTarget, time);
            return;
        }

        var segment = _segments[FindSegmentIndex(time)];

        if (time <= segment.Start.TotalTime + SnapTolerance(segment))
        {
            SetCurrentPose(segment.Start, time);
            return;
        }

        if (time >= segment.End.TotalTime - SnapTolerance(segment))
        {
            SetCurrentPose(segment.CheckedSamples?[^1] ?? segment.End, time);
            return;
        }

        _ = segment.PreviousSample(time).JointSets(_prevJoints);
        _ = segment.Lerp(_robotSystem, time, _targets);
        CurrentSimulationPose.Kinematics = _robotSystem.Kinematics(_targets, _prevJoints);
        CurrentSimulationPose.TargetIndex = segment.TargetIndex;
        CurrentSimulationPose.CurrentTime = time;
    }

    int FindSegmentIndex(double time)
    {
        int min = 0;
        int max = _segments.Count - 1;

        while (min < max)
        {
            int mid = min + ((max - min) / 2);

            if (_segments[mid].End.TotalTime >= time)
                max = mid;
            else
                min = mid + 1;
        }

        if (min > 0 && _segments[min - 1].End.TotalTime >= time - SnapTolerance(_segments[min]))
            return min - 1;

        return min;
    }

    // Preserve boundary snapping unless the two snap intervals cover the entire segment.
    static double SnapTolerance(MotionSegment segment) =>
        segment.End.TotalTime - segment.Start.TotalTime > 2 * Util.TimeTol ? Util.TimeTol : 0;

    void SetCurrentPose(SystemTarget systemTarget, double time)
    {
        CurrentSimulationPose.Kinematics = systemTarget.ProgramTargets.Map(t => t.Kinematics);
        CurrentSimulationPose.TargetIndex = systemTarget.Index;
        CurrentSimulationPose.CurrentTime = time;
    }
}
