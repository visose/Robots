using System.Globalization;

namespace Robots;

class ProgramPreflight(Program program)
{
    readonly Program _program = program;
    readonly RobotSystem _robotSystem = program.RobotSystem;

    public void Run(List<SystemTarget> systemTargets)
    {
        var targets = GetProgramTargets(systemTargets);
        ValidateTargetAxes(targets);
        _robotSystem.PostProcessor.Validate(_program, targets);
        WarnCommandFlybys(targets);
        WarnDefaults(targets);
        WarnPayloads(targets);

        var attributes = CollectAttributes(targets);
        NameAttributes(attributes, targets);

        if (_program.Errors.Count > 0)
            return;

        ValidateFrames(targets);

        _program.AddAttributes(attributes);
    }

    static ProgramTarget[] GetProgramTargets(List<SystemTarget> systemTargets) =>
        systemTargets.FlattenToArray(x => x.ProgramTargets);

    void ValidateTargetAxes(IReadOnlyList<ProgramTarget> targets)
    {
        foreach (var target in targets)
        {
            if (_robotSystem.ValidateTargetAxes(target.Group, target.Target) is string error)
            {
                _program.AddError(
                    $"{error}.",
                    target.Index,
                    target.Group);
            }
        }
    }

    void WarnCommandFlybys(IReadOnlyList<ProgramTarget> targets)
    {
        int count = 0;
        ProgramTarget? first = null;

        foreach (var target in targets)
        {
            if (!target.Target.Zone.IsFlyBy
                || !target.Commands.Any(command => command is not Commands.IMotionCommand))
            {
                continue;
            }

            first ??= target;
            count++;
        }

        if (first is null)
            return;

        _program.AddWarning(
            count,
            first.Index,
            first.Group,
            () => "Commands on a fly-by target may run before or after the exact target position.",
            total => $"{total} targets have commands on fly-by targets; commands may run before or after the exact target positions.");
    }

    void WarnDefaults(IReadOnlyList<ProgramTarget> targets)
    {
        WarnMatching(
            targets,
            t => t.Tool.Equals(Tool.Default),
            "Tool is set to default.",
            count => $"{count} targets have their tool set to default.");

        WarnMatching(
            targets,
            t => t.Speed.Equals(Speed.Default),
            "Speed is set to default.",
            count => $"{count} targets have their speed set to default.");

        WarnMatching(
            targets,
            t => t is CartesianTarget { Motion: not Motions.Joint, Configuration: not null },
            "Forced configuration is ignored for non-joint motions.",
            count => $"{count} targets are set to non-joint motion with a forced configuration; configuration is ignored for non-joint motions.");
    }

    void WarnMatching(IReadOnlyList<ProgramTarget> targets, Func<Target, bool> condition, string singular, Func<int, string> plural)
    {
        int count = 0;
        ProgramTarget? first = null;

        foreach (var target in targets)
        {
            if (!condition(target.Target))
                continue;

            first ??= target;
            count++;
        }

        if (first is not null)
        {
            _program.AddWarning(
                count,
                first.Index,
                first.Group,
                () => singular,
                plural);
        }
    }

    void WarnPayloads(IReadOnlyList<ProgramTarget> targets)
    {
        var tools = targets.Select(y => (y.Target.Tool, y.Group)).Distinct();

        foreach (var (tool, group) in tools)
        {
            double payload = _robotSystem.Payload(group);

            if (tool.Weight > payload)
            {
                _program.AddWarning(
                    $"Tool {tool.Name} exceeds rated payload: {payload} kg.",
                    robotGroup: group);
            }
        }
    }

    HashSet<TargetProperty> CollectAttributes(IReadOnlyList<ProgramTarget> targets)
    {
        HashSet<TargetProperty> attributes = [];

        foreach (var programTarget in targets)
        {
            var target = programTarget.Target;
            _ = attributes.Add(target.Tool);
            _ = attributes.Add(target.Frame);
            _ = attributes.Add(target.Speed);
            _ = attributes.Add(target.Zone);
        }

        foreach (var command in _program.InitCommands)
            _ = attributes.Add(command);

        foreach (var programTarget in targets)
        {
            foreach (var command in programTarget.Commands)
                _ = attributes.Add(command);
        }

        return attributes;
    }

    void NameAttributes(HashSet<TargetProperty> attributes, IReadOnlyList<ProgramTarget> targets)
    {
        foreach (var attribute in attributes.Where(IsControllerReference))
        {
            if (!attribute.HasName && !UsesControllerNumber(attribute))
                _program.AddError($"Controller-owned {attribute.GetType().Name.ToLowerInvariant()} requires an explicit name.");
        }

        if (_program.Errors.Count > 0)
            return;

        var comparer = _robotSystem.Manufacturer is Manufacturers.ABB or Manufacturers.KUKA
            ? StringComparer.OrdinalIgnoreCase
            : StringComparer.Ordinal;
        HashSet<string> names = new(attributes.Where(a => a.HasName).Select(a => a.Name), comparer);
        Dictionary<TargetProperty, string> renames = [];

        foreach (var named in attributes.GroupBy(a => a.HasName))
        {
            foreach (var group in named.GroupBy(a => named.Key ? a.Name : a.GetType().Name, comparer))
            {
                bool hasName = named.Key;
                string stem = group.Key;

                if (hasName && !group.Skip(1).Any())
                    continue;

                if (hasName)
                    _program.AddWarning($"Multiple target attributes named \"{stem}\" were found.");

                int i = 0;

                foreach (var attribute in group)
                {
                    // External identifiers must continue to refer to the existing controller data.
                    if (hasName && IsControllerReference(attribute))
                        continue;

                    string name;

                    do
                    {
                        string suffix = i++.ToString("000", CultureInfo.InvariantCulture);
                        name = stem[..Math.Min(stem.Length, 32 - suffix.Length)] + suffix;
                    }
                    while (!names.Add(name));

                    renames.Add(attribute, name);
                }
            }
        }

        ApplyNames(attributes, targets, renames);
    }

    static bool IsControllerReference(TargetProperty attribute) => attribute is Tool { UseController: true } or Frame { UseController: true };

    bool UsesControllerNumber(TargetProperty attribute) => attribute switch
    {
        Tool { Number: not null } => _robotSystem.PostProcessor.SupportsToolNumbers,
        Frame { Number: not null } => _robotSystem.PostProcessor.SupportsFrameNumbers,
        _ => false
    };

    void ValidateFrames(ProgramTarget[] targets)
    {
        foreach (var target in targets)
        {
            var frame = target.Target.Frame;

            if (frame.ValidateCoupling(_robotSystem, target.Group, out int planeIndex) is string error)
                _program.AddError($"Frame {frame.Name} {error}", target.Index, target.Group);

            target.CoupledPlaneIndex = planeIndex;
        }

        if (_program.Errors.Count > 0 || _robotSystem.RobotCount == 1)
            return;

        foreach (var target in targets)
        {
            if (HasCircularCoupling(target))
            {
                _program.AddError("Circular frame coupling is not supported.", target.Index, target.Group);
                return;
            }
        }
    }

    static bool HasCircularCoupling(ProgramTarget target)
    {
        var groups = target.SystemTarget.ProgramTargets;

        for (int i = 0; i < groups.Count; i++)
        {
            int next = target.Target.Frame.CoupledMechanicalGroup;

            if (next == -1 || next == target.Group)
                return false;

            target = groups[next];
        }

        // A chain longer than the number of groups must revisit a group.
        return true;
    }

    void ApplyNames(HashSet<TargetProperty> attributes, IReadOnlyList<ProgramTarget> targets, Dictionary<TargetProperty, string> renames)
    {
        if (renames.Count == 0)
            return;

        Dictionary<TargetProperty, TargetProperty> replacements = [];

        foreach (var (attribute, name) in renames)
        {
            var namedAttribute = attribute.CloneWithName<TargetProperty>(name);

            _ = attributes.Remove(attribute);
            _ = attributes.Add(namedAttribute);
            replacements.Add(attribute, namedAttribute);
        }

        _program.ReplaceInitCommands(replacements);
        ReplaceProperties(targets, replacements);
    }

    static void ReplaceProperties(IReadOnlyList<ProgramTarget> targets, Dictionary<TargetProperty, TargetProperty> replacements)
    {
        foreach (var programTarget in targets)
        {
            var target = programTarget.Target;

            programTarget.Target = target.WithAttributes(
                Replace(target.Tool),
                Replace(target.Frame),
                Replace(target.Speed),
                Replace(target.Zone));

            programTarget.ReplaceCommands(replacements);
        }

        T Replace<T>(T attribute) where T : TargetProperty
        {
            return replacements.TryGetValue(attribute, out var value) ? (T)value : attribute;
        }
    }
}
