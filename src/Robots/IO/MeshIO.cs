using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;

namespace Robots;

class MeshIO(File3dm document)
{
    const string CollisionLayerSuffix = ".Collision";

    readonly ILookup<string, Layer> _layers = document.AllLayers.ToLookup(layer => layer.Name, StringComparer.OrdinalIgnoreCase);
    readonly ILookup<int, File3dmObject> _objects = document.Objects.ToLookup(item => item.Attributes.LayerIndex);

    public readonly record struct MechanismMeshes(Mesh[] Display, Mesh[] Collision);

    public static File3dm ReadDocument(string file)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(file);
        string path = Path.ChangeExtension(file, ".3dm");

        if (!File.Exists(path))
            throw new FileNotFoundException($@"File ""{Path.GetFileName(path)}"" was not found.");

        return File3dm.Read(path)
            ?? throw new InvalidDataException($@"File ""{Path.GetFileName(path)}"" could not be read.");
    }

    public static MechanismMeshes EmptyMechanism(int jointCount)
    {
        var meshes = new Mesh[jointCount + 1];
        Array.Fill(meshes, GeometryUtil.EmptyMesh);
        return new(meshes, meshes);
    }

    public MechanismMeshes GetMechanismMeshes(string mechanism, string model, Manufacturers manufacturer, int jointCount)
    {
        string parentName = $"{mechanism}.{manufacturer}.{model}";
        var display = _layers[parentName].FirstOrDefault();
        var collision = _layers[parentName + CollisionLayerSuffix].FirstOrDefault();
        var meshes = EmptyMechanism(jointCount);
        var collisionMeshes = collision is null ? meshes.Display : new Mesh[jointCount + 1];

        for (int i = 0; i <= jointCount; i++)
        {
            var children = _layers[i.Text()];

            if (display is not null)
            {
                var layer = children.FirstOrDefault(layer => layer.ParentLayerId == display.Id);

                if (layer is not null && LayerMeshes(layer.Index).FirstOrDefault() is Mesh mesh)
                {
                    mesh.EnsurePrivateCopy();
                    meshes.Display[i] = mesh;
                }
            }

            if (collision is not null)
            {
                var layer = children.FirstOrDefault(layer => layer.ParentLayerId == collision.Id);
                collisionMeshes[i] = CombinedMesh(layer) ?? meshes.Display[i];
            }
        }

        return new(meshes.Display, collisionMeshes);
    }

    public (Mesh Display, Mesh Collision) GetToolMeshes(string name)
    {
        string layerName = $"{ElementType.Tool}.{name}";
        var layer = _layers[layerName].FirstOrDefault()
            ?? throw new ArgumentException($"\"{name}\" is not in the 3dm file.");

        var display = CombinedMesh(layer) ?? GeometryUtil.EmptyMesh;
        var collision = CombinedMesh(_layers[layerName + CollisionLayerSuffix].FirstOrDefault()) ?? display;
        return (display, collision);
    }

    IEnumerable<Mesh> LayerMeshes(int index) => _objects[index].Select(item => item.Geometry).OfType<Mesh>();

    Mesh? CombinedMesh(Layer? layer)
    {
        if (layer is null)
            return null;

        Mesh? mesh = null;

        foreach (var part in LayerMeshes(layer.Index))
            (mesh ??= new()).Append(part);

        return mesh;
    }
}
