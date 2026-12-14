using System.Globalization;
using Grasshopper.Kernel.Data;
using Grasshopper.Kernel.Types;

namespace Robots.Grasshopper;

static class DataAccess
{
    extension(IGH_DataAccess DA)
    {
        internal T Get<T>(int index) { T value = default!; return Required(DA.GetData(index, ref value), value); }

        internal T Get<T>(string name) { T value = default!; return Required(DA.GetData(name, ref value), value); }

        internal T Get<T>(int index, T fallback) { T value = fallback; return DA.GetData(index, ref value) && value is not null ? value : fallback; }

        internal T Get<T>(string name, T fallback) { T value = fallback; return DA.GetData(name, ref value) && value is not null ? value : fallback; }

        internal T? Maybe<T>(int index) where T : class { T? value = null; return DA.GetData(index, ref value) ? value : null; }

        internal T? Maybe<T>(string name) where T : class { T? value = null; return DA.GetData(name, ref value) ? value : null; }

        internal T? MaybeValue<T>(int index) where T : struct { T value = default; return DA.GetData(index, ref value) ? value : null; }

        internal T? MaybeValue<T>(string name) where T : struct { T value = default; return DA.GetData(name, ref value) ? value : null; }

        internal T[] List<T>(int index) { List<T> values = []; return DA.GetDataList(index, values) ? values.CheckedArray(index.ToString(CultureInfo.InvariantCulture)) : throw new RuntimeWarningException($"Input '{index}' could not be read."); }

        internal T[] List<T>(string name) { List<T> values = []; return DA.GetDataList(name, values) ? values.CheckedArray(name) : throw new RuntimeWarningException($"Input '{name}' could not be read."); }

        internal T[] MaybeList<T>(int index) { List<T> values = []; return DA.GetDataList(index, values) ? values.CheckedArray(index.ToString(CultureInfo.InvariantCulture)) : []; }

        internal T[] MaybeList<T>(string name) { List<T> values = []; return DA.GetDataList(name, values) ? values.CheckedArray(name) : []; }

        internal GH_Structure<T> Tree<T>(int index)
            where T : IGH_Goo
        {
            return DA.GetDataTree(index, out GH_Structure<T> tree) ? tree : throw new RuntimeWarningException($"Input '{index}' could not be read.");
        }

        internal List<List<List<string>>> ProgramCode(int index, IReadOnlyList<List<List<string>>> original)
        {
            var tree = DA.Tree<GH_String>(index);

            if (original.Count == 1)
                return [[.. tree.Branches.Select(ReadFile)]];

            const string error = "For multiple robots, keep the group and file paths from the generated Code output.";

            if (tree.PathCount == 0 || tree.PathCount != original.Sum(group => group.Count) || tree.Paths[0].Length < 2)
                throw new ArgumentException(error);

            var prefix = tree.Paths[0].CullElement().CullElement();
            List<List<List<string>>> code = new(original.Count);
            int branch = 0;

            for (int i = 0; i < original.Count; i++)
            {
                var group = prefix.AppendElement(i);
                List<List<string>> files = new(original[i].Count);

                for (int j = 0; j < original[i].Count; j++)
                {
                    if (!tree.Paths[branch].IsCoincident(group.AppendElement(j)))
                        throw new ArgumentException(error);

                    files.Add(ReadFile(tree.Branches[branch++]));
                }

                code.Add(files);
            }

            return code;

            static List<string> ReadFile(List<GH_String> values)
            {
                return values.ConvertAll(item => item?.Value ?? throw new ArgumentException("A line of code is missing."));
            }
        }

        internal void SetTextTree(int index, IReadOnlyList<IReadOnlyList<IReadOnlyList<string>>> values, GH_Path path)
        {
            var tree = TextTree();

            for (int i = 0; i < values.Count; i++)
            {
                var tempPath = path.AppendElement(i);
                for (int j = 0; j < values[i].Count; j++)
                    tree.AppendText(values[i][j], tempPath.AppendElement(j));
            }

            _ = DA.SetDataTree(index, tree);
        }
    }

    internal static GH_Structure<GH_String> TextTree() => [];

    internal static GH_Structure<GH_Number> NumberTree() => [];

    internal static GH_Structure<GH_Plane> PlaneTree() => [];

    extension(GH_Structure<GH_String> tree)
    {
        internal void AppendText(IReadOnlyList<string> values, GH_Path path)
        {
            if (values.Count == 0)
                _ = tree.EnsurePath(path);

            for (int i = 0; i < values.Count; i++)
                tree.Append(new(values[i]), path);
        }

        internal void AppendText(string value, GH_Path path) => tree.Append(new(value), path);
    }

    extension(GH_Structure<GH_Number> tree)
    {
        internal void AppendNumbers(IReadOnlyList<double> values, GH_Path path)
        {
            for (int i = 0; i < values.Count; i++)
                tree.Append(new(values[i]), path);
        }

        internal void AppendNumber(double value, GH_Path path) => tree.Append(new(value), path);
    }

    extension(GH_Structure<GH_Plane> tree)
    {
        internal void AppendPlanes(IReadOnlyList<Rhino.Geometry.Plane> values, GH_Path path)
        {
            for (int i = 0; i < values.Count; i++)
                tree.Append(new(values[i]), path);
        }
    }

    static T Required<T>(bool success, T? value) => success && value is not null ? value : throw new RuntimeWarningException("Input item is null or could not be read.");

    extension<T>(List<T> values)
    {
        T[] CheckedArray(string input)
        {
            if (values.Any(value => value is null))
                throw new InvalidOperationException($"Input '{input}' contains null values.");

            return [.. values];
        }
    }
}
