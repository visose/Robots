using Rhino.Geometry;
using static Robots.Util;

namespace Robots;

public class SimpleTrail
{
    double _time;
    double _length;

    internal Program Program { get; }
    internal int MechanicalGroup { get; }
    public double Length
    {
        get;
        set
        {
            _ = CheckFinite(value, nameof(value), "Trail length must be finite.");
            ArgumentOutOfRangeException.ThrowIfNegative(value);
            field = value;
        }
    }

    public Polyline Polyline { get; } = [];

    public SimpleTrail(Program program, double maxLength, int mechanicalGroup = 0)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(mechanicalGroup);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(mechanicalGroup, program.RobotSystem.RobotCount);
        Program = program;
        MechanicalGroup = mechanicalGroup;
        Length = maxLength;
        _time = program.CurrentSimulationPose.CurrentTime;
    }

    public void Update()
    {
        var pose = Program.CurrentSimulationPose;
        var point = pose.GetLastPlane(MechanicalGroup).Origin;

        if (pose.CurrentTime < _time)
            Polyline.Clear();

        _time = pose.CurrentTime;

        if (Polyline.Count == 0)
        {
            Polyline.Add(point);
            _length = 0;
            return;
        }

        if (point != Polyline[^1])
        {
            _length += Polyline[^1].DistanceTo(point);
            Polyline.Add(point);
        }

        int trim = 0;

        while (_length > Length && trim < Polyline.Count - 1)
        {
            _length -= Polyline[trim].DistanceTo(Polyline[trim + 1]);
            trim++;
        }

        if (trim > 0)
            Polyline.RemoveRange(0, trim);

        if (Polyline.Count == 1)
            _length = 0;
    }
}
