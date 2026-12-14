using NUnit.Framework;
using Rhino.Geometry;

namespace Robots.Tests;

static class KinematicsChecks
{
    public const double PositionTolerance = 1e-5;
    public const double OrientationTolerance = 1e-8;

    public static (double Position, double Orientation) GetPoseError(Transform expected, Transform actual)
    {
        double dx = actual.M03 - expected.M03;
        double dy = actual.M13 - expected.M13;
        double dz = actual.M23 - expected.M23;
        double orientation = 0;

        for (int row = 0; row < 3; row++)
        {
            for (int column = 0; column < 3; column++)
                orientation = Math.Max(orientation, Math.Abs(actual[row, column] - expected[row, column]));
        }

        return (Math.Sqrt(dx * dx + dy * dy + dz * dz), orientation);
    }

    public static void AssertPose(Transform expected, Transform actual, string message)
    {
        var (position, orientation) = GetPoseError(expected, actual);
        Assert.That(position, Is.LessThan(PositionTolerance), $"{message} position");
        Assert.That(orientation, Is.LessThan(OrientationTolerance), $"{message} orientation");
    }

    public static bool SameAngles(double[] first, double[] second, double tolerance)
    {
        for (int i = 0; i < first.Length; i++)
        {
            double delta = Math.IEEERemainder(first[i] - second[i], 2 * Math.PI);

            if (!double.IsFinite(delta) || Math.Abs(delta) > tolerance)
                return false;
        }

        return true;
    }

    public static double SquaredDifference(double[] first, double[] second)
    {
        double sum = 0;

        for (int i = 0; i < first.Length; i++)
        {
            double difference = first[i] - second[i];
            sum += difference * difference;
        }

        return sum;
    }
}
