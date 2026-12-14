using static Robots.Util;

namespace Robots;

public abstract class Target : IToolpath
{
    protected Target(Tool? tool, Speed? speed, Zone? zone, Command? command, Frame? frame, double[]? external, string[]? externalCustom)
    {
        Tool = tool ?? Tool.Default;
        Frame = frame ?? Frame.Default;
        Speed = speed ?? Speed.Default;
        Zone = zone ?? Zone.Default;
        Command = command ?? Command.Default;
        External = external ?? [];
        ExternalCustom = externalCustom;
    }

    public static Target Default { get; } = new JointTarget([0, HalfPI, 0, 0, 0, 0]);

    public Tool Tool { get; init; }
    public Frame Frame { get; init; }
    public Speed Speed { get; init; }
    public Zone Zone { get; init; }
    public Command Command { get; init; }
    public double[] External { get; init => field = CheckFinite(value, "external", i => $"External axis value {i} must be finite."); }
    public string[]? ExternalCustom { get; init; }

    public IReadOnlyList<Target> Targets => field ??= [this];

    internal Target WithAttributes(Tool tool, Frame frame, Speed speed, Zone zone) =>
        tool == Tool && frame == Frame && speed == Speed && zone == Zone
            ? this
            : WithProperties(tool, speed, zone, Command, frame, External, ExternalCustom);

    public Target WithExternal(double[] external, string[]? externalCustom = null) =>
        WithProperties(Tool, Speed, Zone, Command, Frame, external, externalCustom);

    public Target WithExternalCustom(string[] externalCustom) =>
        WithProperties(Tool, Speed, Zone, Command, Frame, External, externalCustom);

    protected abstract Target WithProperties(Tool tool, Speed speed, Zone zone, Command command, Frame frame, double[] external, string[]? externalCustom);
}
