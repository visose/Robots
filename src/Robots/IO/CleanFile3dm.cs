using System.Globalization;
using System.Text;
using Rhino.DocObjects;
using Rhino.FileIO;
using Rhino.Geometry;

namespace Robots;

public static class File3dmCleaner
{
    /// <summary>
    /// Mesh repair step skipped if run outside of Rhino
    /// </summary>
    public static string CleanAllLocal()
    {
        StringBuilder log = new();
        var path = RobotLibrary.LocalPath;
        foreach (var file in Directory.EnumerateFiles(path, "*.3dm"))
        {
            var library = Path.GetFileNameWithoutExtension(file);

            using var doc = MeshIO.ReadDocument(file);
            List<Guid> delete = [];
            List<(Guid id, Mesh mesh, ObjectAttributes att)> modify = [];

            // objects

            foreach (var obj in doc.Objects)
            {
                var attributes = obj.Attributes;
                var layer = doc.AllLayers.FindIndex(attributes.LayerIndex);
                var parent = doc.AllLayers.FindId(layer.ParentLayerId);

                bool isTool = parent is null && layer.Name.StartsWith("Tool.", StringComparison.OrdinalIgnoreCase);
                bool isJoint = parent is not null && int.TryParse(layer.Name, CultureInfo.InvariantCulture, out _);
                var objName = parent is null ? layer.Name : $"{parent.Name}/{layer.Name}";

                if (obj.Geometry is not Mesh)
                {
                    delete.Add(obj.Id);
                    Log(library, objName, $"Deleted {obj.Geometry.GetType().Name}");
                    continue;
                }

                if (!isTool && !isJoint)
                {
                    delete.Add(obj.Id);
                    Log(library, objName, $"Deleted {obj.Geometry.GetType().Name} in wrong layer");
                    continue;
                }

#if RHINOCOMMON
                var mesh = (Mesh)obj.Geometry;
                var isValid = IsValidMesh(mesh);

                if (isValid)
                    continue;

                var results = Mesh.CreateFromIterativeCleanup(Enumerable.Repeat(mesh, 1), 0.0001);

                if (results is null || results.Length != 1 || results[0] is null)
                {
                    Log(library, objName, "Failed to fix Mesh");
                    continue;
                }

                modify.Add((obj.Id, results[0], attributes.Duplicate()));
                Log(library, objName, "Fixed Mesh");
#endif
            }

            foreach (var id in delete)
                doc.Objects.Delete(id);

            foreach (var (id, mesh, att) in modify)
            {
                doc.Objects.Delete(id);
                doc.Objects.AddMesh(mesh, att);
            }

            // blocks

            var blocks = doc.AllInstanceDefinitions.Select(b => (b.Name, b.Index)).ToList();

            foreach (var (name, i) in blocks)
            {
                doc.AllInstanceDefinitions.Delete(i);
                Log(library, name, "Deleted Block definition");
            }

            // materials

            var materials = doc.AllMaterials.Select(m => (m.Name, m.Index)).ToList();

            foreach (var (name, i) in materials)
            {
                doc.AllMaterials.Delete(i);
                Log(library, name, "Deleted Material");
            }

            // layers

            var emptyLayers = FindEmptyLayers(doc);

            foreach (var (name, i) in emptyLayers)
            {
                doc.AllLayers.Delete(i);
                Log(library, name, "Deleted empty layer");
            }

            // save

            if (delete.Count == 0 && modify.Count == 0 && blocks.Count == 0 && materials.Count == 0 && emptyLayers.Count == 0)
                continue;

            File3dmWriteOptions options = new();
            var success = doc.WriteWithLog(file, options, out var errors);
            var fileName = Path.GetFileName(file);
            Log(library, fileName, success ? "Saved" : errors);
        }

        void Log(string library, string name, string message)
        {
            log.AppendLine(CultureInfo.InvariantCulture, $"{library} | {message} ({name})");
        }

        return log.ToString();
    }

    internal static List<(string Name, int Index)> FindEmptyLayers(File3dm doc)
    {
        HashSet<int> occupied = [];

        foreach (var obj in doc.Objects)
        {
            var layer = doc.AllLayers.FindIndex(obj.Attributes.LayerIndex);

            while (layer is not null && occupied.Add(layer.Index) && layer.ParentLayerId != Guid.Empty)
                layer = doc.AllLayers.FindId(layer.ParentLayerId);
        }

        return [.. doc.AllLayers.Where(layer => !occupied.Contains(layer.Index)).Select(layer => (layer.Name, layer.Index))];
    }

#if RHINOCOMMON
    static bool IsValidMesh(Mesh? mesh)
    {
        if (mesh is null)
            return true;

        var p = MeshCheckParameters.Defaults();
        using TextLog textLog = new();
        var isValid = mesh.Check(textLog, ref p);

        bool isReallyValid =
             // p.DuplicateFaceCount == 0;
             // p.DegenerateFaceCount == 0
             p.ExtremelyShortEdgeCount == 0;

        return isReallyValid;
    }
#endif
}
