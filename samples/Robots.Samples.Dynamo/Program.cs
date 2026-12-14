using Autodesk.DesignScript.Geometry;
using Autodesk.DesignScript.Runtime;
using Robots.Samples;

namespace Robots.Dynamo;

[method: IsVisibleInDynamoLibrary(false)]
public class Program(Robots.Program program) : IDisposable
{
    HelixMeshPoser? _poser;
    bool _disposed;

    [IsVisibleInDynamoLibrary(false)]
    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        _poser?.Dispose();
        GC.SuppressFinalize(this);
    }

    /// <summary>
    /// Run the robot simulation
    /// </summary>
    /// <param name="time">Normalized time (0 to 1)</param>
    /// <returns>Joint planes</returns>
    public List<Plane> Simulation(double time)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);
        program.Animate(time);
        var pose = program.CurrentSimulationPose;
        _poser ??= new(program.RobotSystem, RobotsViewExtension.Items, isDynamo: true);
        _poser.Pose(pose.Kinematics, program.Targets[pose.TargetIndex]);

        List<Plane> planes = new(pose.Kinematics.Sum(k => k.Planes.Length));

        foreach (var solution in pose.Kinematics)
        {
            for (int i = 0; i < solution.Planes.Length; i++)
                planes.Add(solution.Planes[i].ToDPlane());
        }

        return planes;
    }

    public override string ToString() => $"Program(Name = {program.Name})";
}
