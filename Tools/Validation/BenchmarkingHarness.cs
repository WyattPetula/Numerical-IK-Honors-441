// Standalone control-flow test: compile this file with Assets/Scripts/Benchmarking.cs.
// The Unity and solver doubles below test scheduling/CSV behavior, not IK mathematics.
using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using UnityEngine;

public static class BenchmarkingHarness
{
    public static void Main(string[] args)
    {
        Application.persistentDataPath = Path.GetFullPath(args[0]);
        Directory.CreateDirectory(Application.persistentDataPath);
        System.Globalization.CultureInfo.CurrentCulture = new System.Globalization.CultureInfo("fr-FR");
        Run("automatic", true);
        Run("fixed", false);
        RunEmptySelection();
        Console.WriteLine("PASS: automated schedules, resets, configuration, outcomes, CSV and empty selection.");
    }

    private static void Run(string name, bool automatic)
    {
        var benchmark = MakeBenchmark();
        benchmark.auto_pos_target = automatic;
        if (automatic) benchmark.automated_methods.inverse = true;
        else
        {
            benchmark.automated_methods.transpose = false;
            benchmark.automated_methods.pseudoinverse = false;
            benchmark.automated_methods.dampened_least_squares = false;
        }
        var solver = benchmark.GetComponent<NumericalMethods>();
        solver.benchmark = benchmark;
        benchmark.arm_assembler_script.solver = solver;
        Invoke(benchmark, "Awake");
        Assert(!benchmark.BeforeSolverUpdate(), "No update before suite initialization");
        Drive((IEnumerator)Invoke(benchmark, "Start"));
        int expected = automatic ? 135 : 27;
        Assert(benchmark.arm_assembler_script.counts.Count == expected, "Every trial rebuilds once");
        Assert(solver.steps == (automatic ? 135 : 27), "Expected attempted update count");
        for (int i = 0; i < expected; i++)
        {
            int methods = automatic ? 5 : 1;
            Assert(benchmark.arm_assembler_script.counts[i] == (4 << (i / (methods * 3))), "Joint count schedule");
        }
        Assert(solver.warmups == expected, "Exactly one untimed warm-up per trial");
        Assert(!benchmark.BeforeSolverUpdate(), "No update after suite completion");
        Assert(!benchmark.target_obj.GetComponent<Draggable>().enabled, "Original drag state restored");
        Assert(File.Exists(benchmark.ResultsFilePath), "CSV created even with manual output disabled");
        File.Copy(benchmark.ResultsFilePath, Path.Combine(Application.persistentDataPath, name + ".csv"), true);
    }

    private static Benchmarking MakeBenchmark()
    {
        var benchmark = new Benchmarking
        {
            automated_mode = true,
            write_results_to_csv = false,
            maximum_updates = 2,
            automated_updates_per_frame = 10,
            auto_pos_target = true,
            target_pos_mult = .25f,
            target_direction_degrees = 90,
            arm_assembler_script = new ArmAssembler(),
            target_obj = new GameObject()
        };
        benchmark.target_obj.transform.position = new Vector3(8, 9, 2);
        benchmark.target_obj.components[typeof(Draggable)] = new Draggable { enabled = false };
        var solver = new NumericalMethods();
        solver.Targets.Add(benchmark.target_obj);
        solver.EndEffectors.Add(new GameObject());
        benchmark.gameObject.components[typeof(NumericalMethods)] = solver;
        return benchmark;
    }

    private static void RunEmptySelection()
    {
        var benchmark = MakeBenchmark();
        benchmark.automated_methods.cyclic_coordinate_descent = false;
        benchmark.automated_methods.transpose = false;
        benchmark.automated_methods.pseudoinverse = false;
        benchmark.automated_methods.dampened_least_squares = false;
        Invoke(benchmark, "Awake");
        Drive((IEnumerator)Invoke(benchmark, "Start"));
        Assert(!File.Exists(benchmark.ResultsFilePath), "Empty selection produces no fake trials");
        Assert(!benchmark.BeforeSolverUpdate(), "Empty automation remains paused");
    }

    private static void Drive(IEnumerator routine)
    {
        int frames = 0;
        while (routine.MoveNext()) Assert(++frames < 1000, "Automation terminates");
        (routine as IDisposable)?.Dispose();
    }

    private static object Invoke(object instance, string name) => instance.GetType()
        .GetMethod(name, BindingFlags.Instance | BindingFlags.NonPublic).Invoke(instance, null);

    public static void Assert(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }
}

public class Draggable : MonoBehaviour { }

public class ArmAssembler : MonoBehaviour
{
    public int joint_count = 4;
    public float limb_length = 3;
    public NumericalMethods solver;
    public readonly List<int> counts = new List<int>();
    public void Rebuild(int count)
    {
        counts.Add(count);
        joint_count = count;
        solver.EndEffectors[0].transform.position = new Vector3(-100, -100, 0);
    }
}

public class NumericalMethods : MonoBehaviour
{
    public enum NumericalMethod { CyclicCoordinateDescent, Inverse, Transpose, Pseudoinverse, DampenedLeastSquares }
    public NumericalMethod SelectedMethod { get; private set; }
    public float AlphaPseudoinverse { get; private set; } = .25f;
    public float DampingLambda { get; private set; } = .75f;
    public List<GameObject> Targets = new List<GameObject>();
    public List<GameObject> EndEffectors = new List<GameObject>();
    public Benchmarking benchmark;
    public int steps;
    public int warmups;
    public void WarmUpForBenchmark(int iterations)
    {
        warmups++;
        BenchmarkingHarness.Assert(iterations == 5, "Warm-up configuration retained");
        BenchmarkingHarness.Assert(benchmark.Updates == 0 && benchmark.SolverTimeMilliseconds == 0,
            "Warm-up excluded from measurements");
        if (SelectedMethod == NumericalMethod.Inverse)
            throw new NotSupportedException("test, \"failure\"");
        BenchmarkingHarness.Assert(EndEffectors[0].transform.position.x == -100, "Warm-up starts at reset pose");
    }
    public void ConfigureTrial(NumericalMethod method, float alpha, float damping)
    {
        BenchmarkingHarness.Assert(alpha == .25f && damping == .75f, "Editor alpha/lambda retained");
        SelectedMethod = method;
    }
    public void RunSolverUpdate()
    {
        if (!benchmark.BeforeSolverUpdate()) return;
        steps++;
        if (benchmark.Updates == 0)
            BenchmarkingHarness.Assert(EndEffectors[0].transform.position.x == -100, "Fresh pose each trial");
        if (benchmark.auto_pos_target)
            BenchmarkingHarness.Assert(Math.Abs(Targets[0].transform.position.y - benchmark.arm_assembler_script.joint_count * .75f) < .001f,
                "Auto target uses this trial's arm length and direction");
        else BenchmarkingHarness.Assert(Targets[0].transform.position.Equals(new Vector3(8, 9, 2)), "Fixed target retained");
        if (SelectedMethod == NumericalMethod.Inverse)
            benchmark.SolverFailed("test, \"failure\"");
        else
        {
            if (SelectedMethod != NumericalMethod.Transpose)
                EndEffectors[0].transform.position = Targets[0].transform.position;
            benchmark.AfterSolverUpdate();
        }
    }
}

namespace UnityEngine
{
    public class MonoBehaviour
    {
        public GameObject gameObject = new GameObject();
        public Transform transform => gameObject.transform;
        public bool enabled = true;
        public T GetComponent<T>() where T : class => gameObject.GetComponent<T>();
    }
    public class GameObject
    {
        public Transform transform = new Transform();
        public Dictionary<Type, object> components = new Dictionary<Type, object>();
        public T GetComponent<T>() where T : class => components.TryGetValue(typeof(T), out var value) ? value as T : null;
    }
    public class Transform { public Vector3 position; }
    public struct Vector3
    {
        public float x, y, z;
        public Vector3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
        public static Vector3 operator +(Vector3 a, Vector3 b) => new Vector3(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vector3 operator *(Vector3 a, float b) => new Vector3(a.x * b, a.y * b, a.z * b);
        public static float Distance(Vector3 a, Vector3 b) => (float)Math.Sqrt(Math.Pow(a.x-b.x,2)+Math.Pow(a.y-b.y,2)+Math.Pow(a.z-b.z,2));
    }
    public static class Mathf
    {
        public const float Deg2Rad = (float)(Math.PI / 180);
        public static int Max(int a,int b) => Math.Max(a,b);
        public static float Max(float a,float b) => Math.Max(a,b);
        public static float Clamp(float a,float b,float c) => Math.Min(c,Math.Max(a,b));
        public static float Cos(float x) => (float)Math.Cos(x);
        public static float Sin(float x) => (float)Math.Sin(x);
    }
    public static class Application { public static string persistentDataPath; public static bool isEditor = false; public static string unityVersion = "test"; }
    public static class Debug
    {
        public static void Log(object message, object context) { }
        public static void LogWarning(object message, object context) { }
        public static void LogError(object message, object context) { }
    }
    public class RequireComponent : Attribute { public RequireComponent(Type type) { } }
    public class Min : Attribute { public Min(float value) { } }
    public class RangeAttribute : Attribute { public RangeAttribute(float min, float max) { } }
    public class Header : Attribute { public Header(string text) { } }
    public class Tooltip : Attribute { public Tooltip(string text) { } }
    public class SerializeField : Attribute { }
    public class ContextMenu : Attribute { public ContextMenu(string text) { } }
}
