using HelixToolkit.SharpDX.Core;
using HelixToolkit.Wpf.SharpDX;
using SharpDX;
using Rhino.Geometry;
using Plane = Rhino.Geometry.Plane;
using Transform3D = System.Windows.Media.Media3D.Transform3D;

namespace Robots.Samples;

class HelixMeshPoser : IMeshPoser, IDisposable
{
    readonly DefaultPose _default;
    readonly ObservableElement3DCollection _items;
    readonly bool _isDynamo;
    readonly PBRMaterial _material;
    readonly MeshGeometryModel3D[][] _joints;
    readonly MeshGeometryModel3D?[] _tools;
    readonly Mesh?[] _toolMeshes;
    bool _disposed;

    public HelixMeshPoser(RobotSystem robot, ObservableElement3DCollection items, bool isDynamo = false)
    {
        _default = robot.DefaultPose;
        _items = items;
        _isDynamo = isDynamo;
        _material = new()
        {
            AlbedoColor = isDynamo ? new(1f, 0.5f, 0.05f, 1f) : new(0.8f, 0.4f, 0.05f, 1f),
            MetallicFactor = 0.2,
            ReflectanceFactor = 0.8,
            RenderEnvironmentMap = false,
            AmbientOcclusionFactor = 1
        };

        _joints = Array.ConvertAll(_default.Meshes, group => Array.ConvertAll(group, AddModel));
        _tools = new MeshGeometryModel3D?[_joints.Length];
        _toolMeshes = new Mesh?[_joints.Length];
    }

    public void Pose(IReadOnlyList<KinematicSolution> solutions, Tool[] tools)
    {
        ObjectDisposedException.ThrowIf(_disposed, this);

        for (int i = 0; i < _joints.Length; i++)
        {
            var planes = solutions[i].Planes;
            var defaultPlanes = _default.Planes[i];
            var joints = _joints[i];

            for (int j = 0; j < joints.Length; j++)
            {
                var t = Transform.PlaneToPlane(defaultPlanes[j], planes[j]);
                joints[j].SceneNode.ModelMatrix = ToMatrix(ref t);
            }

            var mesh = tools[i].Mesh;

            if (!ReferenceEquals(_toolMeshes[i], mesh))
            {
                if (_tools[i] is { } previous)
                    RemoveModel(previous);

                _tools[i] = mesh.Vertices.Count == 0 ? null : AddModel(mesh);
                _toolMeshes[i] = mesh;
            }

            if (_tools[i] is { } tool)
            {
                // Tool meshes use flange coordinates, independent of the TCP offset.
                var t = Transform.PlaneToPlane(Plane.WorldXY, planes[^2]);
                tool.SceneNode.ModelMatrix = ToMatrix(ref t);
            }
        }
    }

    MeshGeometryModel3D AddModel(Mesh mesh)
    {
        MeshGeometryModel3D model = new()
        {
            Geometry = new MeshGeometry3D
            {
                Positions = [.. mesh.Vertices.Select(p => ToVector(p.X, p.Y, p.Z))],
                Indices = [.. mesh.Faces.ToIntArray(true)],
                Normals = [.. mesh.Normals.Select(p => ToVector(p.X, p.Y, p.Z))]
            },
            Material = _material,
            Transform = Transform3D.Identity,
            IsThrowingShadow = !_isDynamo
        };

        _items.Add(model);
        return model;
    }

    void RemoveModel(MeshGeometryModel3D model)
    {
        _ = _items.Remove(model);
        model.SceneNode.Detach();
        model.Dispose();
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;

        foreach (var group in _joints)
        {
            foreach (var joint in group)
                RemoveModel(joint);
        }

        foreach (var tool in _tools)
        {
            if (tool is not null)
                RemoveModel(tool);
        }
    }

    // Dynamo uses Y up. Apply the same basis change to geometry and transforms.
    Vector3 ToVector(float x, float y, float z) => _isDynamo ? new(x, z, -y) : new(x, y, z);

    SharpDX.Matrix ToMatrix(ref Transform t) => _isDynamo
        ? new(
            (float)t.M00, (float)t.M20, (float)-t.M10, (float)t.M30,
            (float)t.M02, (float)t.M22, (float)-t.M12, (float)t.M32,
            (float)-t.M01, (float)-t.M21, (float)t.M11, (float)-t.M31,
            (float)t.M03, (float)t.M23, (float)-t.M13, (float)t.M33)
        : new(
            (float)t.M00, (float)t.M10, (float)t.M20, (float)t.M30,
            (float)t.M01, (float)t.M11, (float)t.M21, (float)t.M31,
            (float)t.M02, (float)t.M12, (float)t.M22, (float)t.M32,
            (float)t.M03, (float)t.M13, (float)t.M23, (float)t.M33);
}
