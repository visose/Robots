using Rhino.Geometry;

namespace Robots;

public class RhinoMeshPoser : IMeshPoser
{
    public static Mesh[] Pose(RobotSystem robot, IReadOnlyList<KinematicSolution> solutions, IReadOnlyList<Target> targets)
    {
        var tools = targets.Map(t => t.Tool);
        RhinoMeshPoser poser = new(robot);
        poser.Pose(solutions, tools);
        return poser.Meshes;
    }

    // Instance

    public Mesh[] Meshes { get; }

    readonly DefaultPose _default;
    readonly Mesh[][] _defaultMeshes;
    readonly bool[]? _selected;

    public RhinoMeshPoser(RobotSystem robot)
        : this(robot.DefaultPose, null) { }

    internal static RhinoMeshPoser CreateCollision(RobotSystem robot, bool[] selected) => new(robot.DefaultPose, selected);

    RhinoMeshPoser(DefaultPose defaultPose, bool[]? selected)
    {
        _default = defaultPose;
        _selected = selected;
        _defaultMeshes = selected is null ? defaultPose.Meshes : defaultPose.CollisionMeshes;
        Meshes = new Mesh[selected?.Length ?? _defaultMeshes.Sum(m => m.Length + 1)];
    }

    public void Pose(IReadOnlyList<KinematicSolution> solutions, Tool[] tools)
    {
        ArgumentOutOfRangeException.ThrowIfNotEqual(solutions.Count, _defaultMeshes.Length, nameof(solutions));
        ArgumentOutOfRangeException.ThrowIfNotEqual(tools.Length, _defaultMeshes.Length, nameof(tools));
        int index = 0;

        for (int group = 0; group < solutions.Count; group++)
        {
            var planes = solutions[group].Planes;
            var defaultPlanes = _default.Planes[group];
            var meshes = _defaultMeshes[group];
            ArgumentOutOfRangeException.ThrowIfNotEqual(meshes.Length, defaultPlanes.Length);
            ArgumentOutOfRangeException.ThrowIfNotEqual(planes.Length, defaultPlanes.Length + 1);

            for (int i = 0; i < meshes.Length; i++, index++)
            {
                if (_selected is not null && !_selected[index])
                    continue;

                var transform = defaultPlanes[i].PlaneToPlane(ref planes[i]);
                Meshes[index] = Transformed(meshes[i], transform);
            }

            if (_selected is null || _selected[index])
            {
                var tool = _selected is null ? tools[group].Mesh : tools[group].CollisionMesh;
                Meshes[index] = Transformed(tool, planes[^2].ToTransform());
            }

            index++;
        }
    }

    internal static Mesh Transformed(Mesh source, Transform transform)
    {
        var mesh = source.DuplicateMesh();
        _ = mesh.Transform(transform);
        return mesh;
    }
}
