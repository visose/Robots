using Rhino.Geometry;

namespace Robots;

public abstract class IndustrialSystem : RobotSystem
{
    public IReadOnlyList<MechanicalGroup> MechanicalGroups { get; }

    internal IndustrialSystem(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups)
        : base(attributes, GetDefaultPose(mechanicalGroups))
    {
        MechanicalGroups = mechanicalGroups.AsReadOnly();

        foreach (var group in mechanicalGroups)
        {
            var robotDisplay = group.Robot.DisplayMesh;

            if (group.MovingBase is { } movingBase)
            {
                robotDisplay = robotDisplay.DuplicateMesh();
                var plane = movingBase.Joints[^1].Plane;
                plane.Orient(ref movingBase.BasePlane);
                _ = robotDisplay.Transform(plane.ToTransform());
            }

            DisplayMesh.Append(robotDisplay);

            foreach (var external in group.Externals)
                DisplayMesh.Append(external.DisplayMesh);
        }

        _ = DisplayMesh.Transform(BasePlane.ToTransform());
    }

    static DefaultPose GetDefaultPose(List<MechanicalGroup> groups)
    {
        var planes = new Plane[groups.Count][];
        var meshes = new Mesh[groups.Count][];
        var collision = new Mesh[groups.Count][];

        for (int i = 0; i < groups.Count; i++)
        {
            var group = groups[i];
            int count = group.PlaneCount - 1; // The tool is supplied by the target.
            planes[i] = new Plane[count];
            meshes[i] = new Mesh[count];
            collision[i] = new Mesh[count];
            int index = 0;

            foreach (var mechanism in group.Externals.Append(group.Robot))
            {
                Add(Plane.WorldXY, mechanism.BaseMesh, mechanism.BaseCollisionMesh);

                foreach (var joint in mechanism.Joints)
                    Add(joint.Plane, joint.Mesh, joint.CollisionMesh);
            }

            void Add(Plane plane, Mesh displayMesh, Mesh collisionMesh)
            {
                planes[i][index] = plane;
                meshes[i][index] = displayMesh;
                collision[i][index] = collisionMesh;
                index++;
            }
        }

        return new(planes, meshes) { CollisionMeshes = collision };
    }

    internal override double Payload(int group)
    {
        return MechanicalGroups[group].Robot.Payload;
    }

    internal override IReadOnlyList<Joint> GetJoints(int group)
    {
        return MechanicalGroups[group].Joints;
    }

    internal override RobotArm GetRobot(int group)
    {
        return MechanicalGroups[group].Robot;
    }

    internal override int RobotCount => MechanicalGroups.Count;

    private protected override List<KinematicSolution> SolveKinematics(IReadOnlyList<Target> targets, IReadOnlyList<double[]?>? prevJoints) =>
        IndustrialSystemKinematics.Solve(this, targets, prevJoints);

    public override double DegreeToRadian(double degree, int i, int group = 0) => MechanicalGroups[group].DegreeToRadian(CheckFinite(degree, nameof(degree)), i);
}
