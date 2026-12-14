using System.ComponentModel;
using System.Runtime.CompilerServices;
using System.Windows.Media;
using HelixToolkit.Wpf.SharpDX;
using HelixToolkit.Wpf.SharpDX.Controls;

namespace Robots.Samples.Wpf;

class MainViewModel : INotifyPropertyChanged, IDisposable
{
    readonly CompositionTargetEx _timer = new();
    Program? _program;
    HelixMeshPoser? _poser;
    TimeSpan? _lastFrame;
    bool _backwards;
    bool _disposed;

    public bool CanPlay => _program?.Duration > 0;

    public ObservableElement3DCollection RobotModels { get; } = [];
    public event PropertyChangedEventHandler? PropertyChanged;

    public string Log
    {
        get;
        set
        {
            if (field == value)
                return;

            field = value;
            OnPropertyChanged();
        }
    } = "";

    public double Time
    {
        get;
        set
        {
            if (field == value)
                return;

            field = value;
            OnPropertyChanged();
            _program?.Animate(value / 100.0);
        }
    }

    public bool IsPlaying
    {
        get;
        set
        {
            if (field == value)
                return;

            field = value;
            _lastFrame = null;

            if (value)
                _timer.Rendering += Update;
            else
                _timer.Rendering -= Update;

            OnPropertyChanged();
        }
    }

    public async Task Init()
    {
        Log = "Loading Bartlett library...";

        try
        {
            var program = await Task.Run(TestProgram.Create);

            if (_disposed)
                return;

            if (program.Errors.Count > 0)
            {
                Log = string.Join(" ", program.Errors);
                return;
            }

            _poser = new(program.RobotSystem, RobotModels);
            program.MeshPoser = _poser;
            program.Animate(Time / 100);
            _program = program;
            Log = program.RobotSystem.Name;
            OnPropertyChanged(nameof(CanPlay));
            IsPlaying = CanPlay;
        }
        catch (Exception e)
        {
            if (!_disposed)
                Log = e.Message;
        }
    }

    void Update(object? sender, RenderingEventArgs args)
    {
        if (!IsPlaying || _program is not { Duration: > 0 })
            return;

        var previous = _lastFrame;
        _lastFrame = args.RenderingTime;

        if (previous is null)
            return;

        double elapsed = (args.RenderingTime - previous.Value).TotalSeconds;
        double phase = _backwards ? 2 - Time / 100 : Time / 100;
        phase = (phase + elapsed / _program.Duration) % 2;
        _backwards = phase >= 1;
        Time = (_backwards ? 2 - phase : phase) * 100;
    }

    void OnPropertyChanged([CallerMemberName] string property = "")
    {
        PropertyChanged?.Invoke(this, new PropertyChangedEventArgs(property));
    }

    public void Dispose()
    {
        if (_disposed)
            return;

        _disposed = true;
        IsPlaying = false;
        _timer.Dispose();
        _poser?.Dispose();
        _program = null;
        GC.SuppressFinalize(this);
    }
}
