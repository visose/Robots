using Rhino.Geometry;

namespace Robots;

public abstract class Joint
{
    public int Index { get; set; }
    public int Number { get; set; }
    internal int ExternalIndex { get; set; } = -1;
    internal double A { get; set; }
    internal double D { get; set; }
    internal double Alpha { get; set; }
    internal double Theta { get; set; }
    internal int Sign { get; set; }
    public Interval Range { get; internal set; }
    public double MaxSpeed { get; internal set; }
    public Plane Plane { get; set; }
    public Mesh Mesh { get; set; } = default!;
    public Mesh CollisionMesh { get; set; } = default!;
}

public class BaseJoint
{
}

public class RevoluteJoint : Joint
{
}

public class PrismaticJoint : Joint
{
}
