using Rhino.Geometry;

namespace Robots;

static class IndustrialSystemKinematics
{
    public static List<KinematicSolution> Solve(IndustrialSystem system, IReadOnlyList<Target> targets, IReadOnlyList<double[]?>? prevJoints)
    {
        int groupCount = system.MechanicalGroups.Count;

        if (groupCount == 1 && targets[0].Frame is { IsCoupled: false, CoupledMechanism: -1 })
            return [system.MechanicalGroups[0].Kinematics(targets[0], prevJoints?[0], basePlane: system.BasePlane)];

        var solutions = new KinematicSolution[groupCount];
        var solving = new bool[groupCount];

        for (int i = 0; i < groupCount; i++)
            _ = Solve(i);

        return [.. solutions];

        KinematicSolution Solve(int groupIndex)
        {
            if (solutions[groupIndex] is { } solved)
                return solved;

            if (solving[groupIndex])
                throw new ArgumentException("Circular frame coupling is not supported.");

            solving[groupIndex] = true;

            var group = system.MechanicalGroups[groupIndex];
            var target = targets[groupIndex];

            if (target.Frame.ValidateCoupling(system, groupIndex, out int planeIndex) is string error)
                throw new ArgumentException($"Target {groupIndex}: frame {error}", nameof(targets));

            int coupledGroup = target.Frame.CoupledMechanicalGroup;
            Plane? coupledPlane = coupledGroup == -1 || coupledGroup == groupIndex
                ? null
                : Solve(coupledGroup).Planes[planeIndex];

            var kinematics = group.Kinematics(target, prevJoints?[groupIndex], coupledPlane, system.BasePlane);
            solutions[groupIndex] = kinematics;

            solving[groupIndex] = false;
            return kinematics;
        }
    }
}
