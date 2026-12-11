// Compile with Assets/Scripts/IkSolverMath.cs and MathNet.Numerics.dll.
using System;
using MathNet.Numerics;
using MathNet.Numerics.LinearAlgebra;

public static class IkSolverMathHarness
{
    public static void Main()
    {
        var random = new Random(441);
        int cases = 0;
        foreach (int joints in new[] { 4, 8, 16 })
        {
            var solver = new IkSolverMath(3, joints);
            for (int sample = 0; sample < 20; sample++)
            {
                for (int row = 0; row < 3; row++)
                {
                    solver.Error[row] = row == 2 ? 0 : (float)random.NextDouble();
                    for (int col = 0; col < joints; col++)
                        solver.Jacobian[row, col] = row == 2 ? 0 : (float)random.NextDouble() - .5f;
                }
                if (sample == 0) // Rank-one straight arm with radial error.
                {
                    solver.Jacobian.Clear();
                    for (int col = 0; col < joints; col++) solver.Jacobian[1, col] = col + 1;
                    solver.Error[0] = -1;
                    solver.Error[1] = 0;
                }
                Matrix<float> j = solver.Jacobian;
                Vector<float> e = solver.Error;
                Vector<float> projected = j * j.Transpose() * e;
                float denominator = projected.DotProduct(projected);
                float alpha = denominator.AlmostEqual(0) ? 0 : e.DotProduct(projected) / denominator;
                Vector<float> expected = alpha * j.Transpose() * e;
                solver.Transpose();
                Compare(expected, solver.DeltaAngles, "transpose");

                expected = .25f * (j.PseudoInverse() * e);
                solver.Pseudoinverse(.25f);
                Compare(expected, solver.DeltaAngles, "pseudoinverse");
                foreach (float damping in new[] { .1f, .75f, 2f })
                {
                    expected = j.Transpose() * (j * j.Transpose()
                        + damping * damping * Matrix<float>.Build.DenseIdentity(3)).Solve(e);
                    solver.DampedLeastSquares(damping);
                    Compare(expected, solver.DeltaAngles, "DLS (reused buffers)");
                }
                cases++;
            }
        }

        var allocation_test = new IkSolverMath(3, 4);
        for (int i = 0; i < 100; i++) allocation_test.Transpose();
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 1000; i++) allocation_test.Transpose();
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        if (allocated != 0) throw new Exception("Transpose allocated " + allocated + " bytes after warm-up.");
        try
        {
            allocation_test.Inverse();
            throw new Exception("Direct inverse should be rejected.");
        }
        catch (NotSupportedException) { }
        Console.WriteLine($"PASS: {cases} Jacobians, reference equivalence for all three matrix methods, singular inputs, reused buffers, zero transpose allocations and inverse validation.");
    }

    private static void Compare(Vector<float> expected, Vector<float> actual, string method)
    {
        for (int i = 0; i < expected.Count; i++)
            if (float.IsNaN(actual[i]) || Math.Abs(expected[i] - actual[i]) > .001f * Math.Max(1f, Math.Abs(expected[i])))
                throw new Exception($"{method}: component {i}: expected {expected[i]}, got {actual[i]}");
    }
}
