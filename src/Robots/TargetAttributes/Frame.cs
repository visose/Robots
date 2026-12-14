using Rhino.Geometry;

namespace Robots;

public class Frame : TargetProperty, IEquatable<Frame>
{
    public static Frame Default { get; } = new(Plane.WorldXY, -1, -1, "DefaultFrame");

    /// <summary>
    /// Reference frame of plane for a target
    /// </summary>

    public Plane Plane { get; }
    public int CoupledMechanism { get; }
    public int CoupledMechanicalGroup { get; }

    /// <summary>
    /// Specifies that it will use a frame that exists in the controller and does not need to be defined in the generated program.
    /// </summary>
    public bool UseController { get; }

    /// <summary>
    /// Controller-defined frame number, when supported by the postprocessor.
    /// </summary>
    public int? Number { get; }
    public bool IsCoupled => CoupledMechanicalGroup != -1;

    public Frame(Plane plane, int coupledMechanism = -1, int coupledMechanicalGroup = -1, string? name = null, bool useController = false, int? number = null)
        : base(name)
    {
        if (!plane.IsValid)
            throw new ArgumentException("Frame plane is invalid.", nameof(plane));

        ArgumentOutOfRangeException.ThrowIfLessThan(coupledMechanism, -1);
        ArgumentOutOfRangeException.ThrowIfLessThan(coupledMechanicalGroup, -1);

        Plane = plane;
        CoupledMechanism = coupledMechanism;
        CoupledMechanicalGroup = coupledMechanicalGroup;
        UseController = number is not null || useController;
        Number = number;

        if (number is not null)
            ArgumentOutOfRangeException.ThrowIfLessThan(number.Value, 1, nameof(number));
    }

    internal string? ValidateCoupling(RobotSystem system, int group, out int planeIndex)
    {
        planeIndex = -1;

        if (!IsCoupled)
            return CoupledMechanism == -1 ? null : "has a coupled mechanism set but no mechanical group.";

        if (system is not IndustrialSystem industrial)
            return "is coupled, but this robot system does not support frame coupling.";

        if (CoupledMechanicalGroup >= industrial.MechanicalGroups.Count)
            return "is set to couple a nonexistent mechanical group.";

        if (CoupledMechanism == -1 && CoupledMechanicalGroup == group)
            return "is set to couple the robot to itself.";

        var coupled = industrial.MechanicalGroups[CoupledMechanicalGroup];

        if (CoupledMechanism >= coupled.Externals.Length)
            return "is set to couple a nonexistent mechanism.";

        planeIndex = coupled.FlangePlaneIndex(CoupledMechanism);
        return null;
    }

    public override int GetHashCode() => HashCode.Combine(Plane, CoupledMechanism, CoupledMechanicalGroup, UseController, Number, _name);
    public override bool Equals(object? obj) => obj is Frame other && Equals(other);

    public bool Equals(Frame? other)
    {
        if (other is null)
            return false;

        return Plane == other.Plane
            && CoupledMechanism == other.CoupledMechanism
            && CoupledMechanicalGroup == other.CoupledMechanicalGroup
            && UseController == other.UseController
            && Number == other.Number
            && _name == other._name;
    }

    public override string ToString()
    {
        if (HasName)
            return $"Frame ({Name})";

        string origin = $"{Plane.OriginX:0.##},{Plane.OriginY:0.##},{Plane.OriginZ:0.##}";
        return $"Frame ({origin}" + (IsCoupled ? " Coupled" : "") + ")";
    }
}
