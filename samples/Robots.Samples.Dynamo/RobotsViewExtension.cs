using System.Windows.Controls;
using Autodesk.DesignScript.Runtime;
using Dynamo.Controls;
using Dynamo.Wpf.Extensions;
using HelixToolkit.Wpf.SharpDX;

namespace Robots.Dynamo;

[IsVisibleInDynamoLibrary(false)]
public class RobotsViewExtension : IViewExtension
{
    static RobotsViewExtension? _instance;
    Panel? _content;

    internal static ObservableElement3DCollection Items =>
        _instance?._content is { } content ? GetViewport(content).Items
        : throw new InvalidOperationException("The Robots view extension is not loaded.");

    public string UniqueId => "073FBA9B-49C6-41D1-95FD-8335D6E8F305";
    public string Name => nameof(RobotsViewExtension);

    public void Startup(ViewStartupParams viewStartupParams) { }

    public void Shutdown() => Dispose();

    public void Loaded(ViewLoadedParams viewLoadedParams)
    {
        var window = viewLoadedParams.DynamoWindow;
        _content = (Panel)window.Content;
        _instance = this;
    }

    static Viewport3DX GetViewport(Panel content)
    {
        Queue<object> queue = new();

        queue.Enqueue(content);

        while (queue.TryDequeue(out var child))
        {
            if (child is Watch3DView watch3Dview)
#pragma warning disable CS0618
                return watch3Dview.View;
#pragma warning restore CS0618

            if (child is Panel next)
            {
                foreach (var item in next.Children)
                    queue.Enqueue(item);
            }
        }

        throw new InvalidOperationException("Could not find Viewport3DX");
    }

    public void Dispose()
    {
        if (ReferenceEquals(_instance, this))
            _instance = null;

        _content = null;
        GC.SuppressFinalize(this);
    }
}
