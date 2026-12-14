using Rhino.Geometry;

namespace Robots;

class MechanicalGroupKinematics(MechanicalGroup group)
{
    public KinematicSolution Solve(Target target, PreviousJoints prevJoints, Plane? coupledPlane, Plane? basePlane)
    {
        var coupledMechanism = GetCoupledMechanism(target, group);

        if (group.Externals.Length == 0)
        {
            var result = SolveRobot(target, prevJoints, coupledPlane, basePlane);

            // A joint target lends its array to the arm solver. Group results own their joint values.
            if (target is JointTarget)
                result.Joints = [.. result.Joints];

            return result;
        }

        KinematicSolution solution = new() { Joints = new double[group.Joints.Length], Planes = new Plane[group.PlaneCount] };
        int planeIndex = 0;
        Span<double> prevScratch = group.ExternalJointCount <= 32
            ? stackalloc double[group.ExternalJointCount]
            : new double[group.ExternalJointCount];

        Plane? robotBase = basePlane;

        foreach (var external in group.Externals)
        {
            var externalPrevJoints = prevJoints.HasValue ? ProjectPreviousJoints(prevJoints, external, prevScratch) : default;
            var externalKinematics = external.Kinematics(target, externalPrevJoints, basePlane);

            CopyJoints(solution.Joints, external, externalKinematics);
            AddPlanes(externalKinematics, solution.Planes, ref planeIndex);

            solution.AddErrors(externalKinematics.Errors);

            if (external == coupledMechanism)
                coupledPlane = externalKinematics.Planes[^1];

            if (external == group.MovingBase)
                robotBase = externalKinematics.Planes[^1];
        }

        PreviousJoints robotPrevJoints = prevJoints.HasValue ? new(prevJoints.Values[..group.RobotJointCount]) : default;
        var robot = SolveRobot(target, robotPrevJoints, coupledPlane, robotBase);

        CopyJoints(solution.Joints, group.Robot, robot);
        AddPlanes(robot, solution.Planes, ref planeIndex);
        solution.Configuration = robot.Configuration;
        solution.AddErrors(robot.Errors);

        if (planeIndex != solution.Planes.Length)
            throw new InvalidOperationException("Mechanical group kinematics produced an unexpected number of planes.");

        return solution;
    }

    KinematicSolution SolveRobot(Target target, PreviousJoints prevJoints, Plane? coupledPlane, Plane? basePlane)
    {
        if (coupledPlane is Plane plane)
            target = WithCoupledFrame(target, plane);

        return group.Robot.Solver.Solve(target, prevJoints, basePlane, includeTool: true);
    }

    static Mechanism? GetCoupledMechanism(Target target, MechanicalGroup group) =>
        target.Frame.CoupledMechanism == -1 || target.Frame.CoupledMechanicalGroup != group.Index
            ? null
            : group.Externals[target.Frame.CoupledMechanism];

    static PreviousJoints ProjectPreviousJoints(PreviousJoints prevJoints, Mechanism mechanism, Span<double> scratch)
    {
        var result = scratch[..mechanism.Joints.Length];

        for (int i = 0; i < result.Length; i++)
            result[i] = prevJoints[mechanism.Joints[i].Number];

        return new(result);
    }

    static void CopyJoints(double[] joints, Mechanism mechanism, KinematicSolution kinematics)
    {
        for (int i = 0; i < mechanism.Joints.Length; i++)
            joints[mechanism.Joints[i].Number] = kinematics.Joints[i];
    }

    static void AddPlanes(KinematicSolution kinematics, Plane[] planes, ref int index)
    {
        Array.Copy(kinematics.Planes, 0, planes, index, kinematics.Planes.Length);
        index += kinematics.Planes.Length;
    }

    static Target WithCoupledFrame(Target target, Plane coupledPlane)
    {
        var frame = target.Frame;
        var plane = frame.Plane;
        plane.Orient(ref coupledPlane);
        Frame coupledFrame = new(plane, frame.CoupledMechanism, frame.CoupledMechanicalGroup, frame.HasName ? frame.Name : null, frame.UseController, frame.Number);
        return target.WithAttributes(target.Tool, coupledFrame, target.Speed, target.Zone);
    }
}
