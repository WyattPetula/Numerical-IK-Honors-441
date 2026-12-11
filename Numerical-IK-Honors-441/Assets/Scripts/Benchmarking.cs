using System;
using System.Collections;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;
using Debug = UnityEngine.Debug;
using NumericalMethod = NumericalMethods.NumericalMethod;

/// <summary>
/// Measures how much solver execution time and how many attempts the arm needs to
/// reach its target. A "trial" is one attempt to reach a target from a starting pose.
/// Automated mode repeats trials for different arm sizes and selected methods,
/// saving the results as rows in a CSV file that Excel can read.
/// </summary>
[RequireComponent(typeof(NumericalMethods))]
public class Benchmarking : MonoBehaviour
{
    // Waiting = ready to start; Running = still trying; Converged = close enough.
    // UpdateLimitReached means the allowed attempts ran out, rather than success.
    // Failed means preparation or a solver operation raised an error.
    public enum BenchmarkStatus { Waiting, Running, Converged, UpdateLimitReached, Failed }

    [Header("Benchmarking Settings")]
    [Tooltip("How close the end effector must get to the target for a trial to count as successful, measured in world units.")]
    [Min(0.000001f)] public float convergence_tolerance = 0.01f;
    [Tooltip("Maximum number of solver iterations allowed per trial.")]
    [Min(1)] public int maximum_updates = 100000;
    [Tooltip("Untimed solver updates before each trial; starting joint angles are restored afterward.")]
    [Min(1)] public int warmup_updates = 5;
    
    // Optional target placement: multiplier 0.5 means half the arm's fully extended
    // length from its base. Direction is measured in the world XY plane:
    // 0 degrees = right, 90 = up, -90 = down, and +/-180 = left.
    public GameObject target_obj;
    public bool use_target_pos_tool;
    public float target_pos_mult;
    [Range(-180f, 180f)] public float target_direction_degrees;

    [Header("Dependencies")]
    public ArmAssembler arm_assembler_script;

    // Each checkbox controls whether that method is included in an automated suite.
    // The single mapping below turns checked boxes into the list the suite will run.
    [Serializable]
    public class MethodsToBenchmark
    {
        public bool cyclic_coordinate_descent = true;
        public bool inverse = false;
        public bool transpose = true;
        public bool pseudoinverse = true;
        public bool dampened_least_squares = true;

        public List<NumericalMethod> Selected() => new (bool enabled, NumericalMethod method)[]
        {
            (cyclic_coordinate_descent, NumericalMethod.CyclicCoordinateDescent),
            (inverse, NumericalMethod.Inverse),
            (transpose, NumericalMethod.Transpose),
            (pseudoinverse, NumericalMethod.Pseudoinverse),
            (dampened_least_squares, NumericalMethod.DampenedLeastSquares)
        }.Where(option => option.enabled).Select(option => option.method).ToList();
    }

    [Header("Automation (starts on Play)")]
    public bool use_automated_benchmarking;
    
    // A frame is one screen refresh. Running several solver attempts per frame
    // speeds up a suite, but a large batch can make the screen less responsive.
    // Time spent waiting for the next frame is excluded from the recorded result.
    [Min(1)] public int automated_updates_per_frame = 100;
    [SerializeField] private int completed_trials;
    [SerializeField] private int total_trials;
    [SerializeField] private int trial_number;
    [SerializeField] private MethodsToBenchmark automated_methods = new MethodsToBenchmark();
    
    // These flags separate "keep solving this trial" from "safe to start another."
    // A save failure ends the suite so missing results cannot go unnoticed.
    private bool trial_active;
    private bool csv_write_failed;
    private string automated_csv_path;
    private string suite_id = "";
    private NumericalMethod method;
    public bool UsingAutomatedBenchmarking => use_automated_benchmarking;

    [Header("CSV Output")]
    public bool write_results_to_csv = true;

    // Each automated suite gets its own file. Manual trials share the fallback file.
    // persistentDataPath is Unity's writable save folder; the Console prints the
    // full path so the user can locate the CSV outside the project Assets folder.
    public string ResultsFilePath => automated_csv_path ?? Path.Combine(Application.persistentDataPath, "Benchmarks", "benchmark-results-v2.csv");

    [Header("Benchmark Metrics")]
    
    // Add together only the short intervals in which the solver is executing.
    // This is elapsed execution time, not a count of CPU instructions: garbage
    // collection or an operating-system pause inside an interval can still affect it.
    [Tooltip("Sum of solver execution durations in milliseconds; excludes waits between physics ticks.")]
    [SerializeField] private double solver_time_ms;
    private double median_solver_time_ms;
    [SerializeField] private int updates;
    private double median_updates;
    private BenchmarkStatus status;
    private NumericalMethods numerical_methods_script;
    private long started_at;
    private bool measuring;

    public BenchmarkStatus Status => status;
    public double SolverTimeMilliseconds => solver_time_ms;
    public int Updates => updates;

    void Awake()
    {
        // Find the solver on this same object and place the target before the
        // arm's first trial. No benchmark timer has started at this point.
        numerical_methods_script = GetComponent<NumericalMethods>();
        PlaceTarget();
    }

    /// <summary>
    /// Places the target at a chosen fraction of the arm's reach, relative to its
    /// base. When the tool is off, leave the target wherever it was positioned.
    /// </summary>
    private void PlaceTarget()
    {
        if (!use_target_pos_tool)
            return;

        // Each joint has one outgoing limb, including the final limb to the tip.
        // Match the assembler's minimum values so distance uses the actual length.
        float arm_length = Mathf.Max(1, arm_assembler_script.joint_count) * Mathf.Max(0.01f, arm_assembler_script.limb_length);
        
        // Sine and cosine expect radians, so convert the Inspector's degrees first.
        float dir_radians = Mathf.Clamp(target_direction_degrees, -180f, 180f) * Mathf.Deg2Rad;
        Vector3 direction_vec = new Vector3(Mathf.Cos(dir_radians), Mathf.Sin(dir_radians), 0);
        target_obj.transform.position = arm_assembler_script.transform.position + direction_vec * arm_length * target_pos_mult;
    }

    /// <summary>
    /// Runs the automated experiment. The pauses (yield return null) give Unity
    /// a chance to display a frame and perform its end-of-frame cleanup.
    /// Manual mode instead lets the solver request measurements as it updates.
    /// </summary>
    private IEnumerator Start()
    {
        if (!use_automated_benchmarking)
            yield break;

        // Wait until the other objects have finished their startup work, including
        // the initial arm build and the solver's discovery of its joints.
        yield return null;

        // All scene Start callbacks (including the first arm build) finish first.
        List<NumericalMethod> selected_methods = automated_methods.Selected();
        total_trials = selected_methods.Count * 9 * 3; // 9 joint configs, 3 trials per config.
        completed_trials = 0;

        // A unique 32-character hexadecimal identifier prevents two suites from
        // sharing a filename, even if they begin during the same second.
        suite_id = Guid.NewGuid().ToString("N");
        automated_csv_path = Path.Combine(Application.persistentDataPath, "Benchmarks", "automated-" + DateTime.UtcNow.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture) + "-" + suite_id + ".csv");

        if (selected_methods.Count == 0)
        {
            Debug.LogWarning("No automated benchmark methods selected.");
            yield break;
        }

        Debug.Log($"Automated benchmark: {total_trials} trials. CSV: {ResultsFilePath}", this);
        
        // Remember the starting target position for every trial. Automatic placement
        // may override it using that trial's arm length. Turn off mouse dragging so
        // user input cannot accidentally change the experiment while it runs.
        Vector3 original_target_position = target_obj.transform.position;
        Draggable draggable = target_obj.GetComponent<Draggable>();
        bool was_draggable = draggable != null && draggable.enabled;
        if (draggable != null) draggable.enabled = false;
        csv_write_failed = false;

        try
        {
            // Finish every arm size for one method before starting the next method.
            foreach (NumericalMethod current_method in selected_methods)
            {
                // Doubling gives nine arm sizes: 4, 8, 16, 32, 64, 128, 256, 512, 1024.
                for (int count = 4; count <= 1024; count *= 2)
                {
                    // Set this before PlaceTarget(), which reads the assembler's count.
                    arm_assembler_script.joint_count = count;

                    // Run three trials for this method and arm size.
                    for (trial_number = 1; trial_number <= 3; trial_number++)
                    {
                        // Clear the previous measurements and restore the target.
                        // Building fresh prefab joints below restores their starting pose.
                        RestartBenchmark();
                        target_obj.transform.position = original_target_position;
                        PlaceTarget();

                        method = current_method;
                        numerical_methods_script.SetSolverMethod(current_method);
                        trial_active = true;

                        try
                        {
                            // Arm creation and solver setup happen before timing begins.
                            // Even a preparation error gets a Failed result for this trial.
                            arm_assembler_script.BuildArm(count);
                        }
                        catch
                        {
                            FinishBenchmark(BenchmarkStatus.Failed);
                        }

                        // FinishBenchmark clears trial_active on success, error, or
                        // the update limit. Stop a batch as soon as that happens.
                        while (trial_active)
                        {
                            for (int step = 0; step < Mathf.Max(1, automated_updates_per_frame) && trial_active; step++)
                                numerical_methods_script.RunSolverUpdate();

                            yield return null;
                        }

                        // Do not run more trials after losing a result to a file error.
                        if (csv_write_failed)
                        {
                            Debug.LogError("Automated benchmark stopped: the latest result could not be saved.", this);
                            yield break;
                        }

                        // Let the old chain's deferred destruction finish before rebuilding.
                        yield return null;
                    }
                }
            }
            trial_number = 3;
            Debug.Log($"Automated benchmark complete: {completed_trials}/{total_trials} saved trials. CSV: {ResultsFilePath}", this);
        }
        finally
        {
            // Restore the previous dragging setting when leaving this routine,
            // including when it exits early because a result could not be saved.
            trial_active = false;
            if (draggable != null) draggable.enabled = was_draggable;
        }
    }

    void OnEnable()
    {
        // Enabling the component prepares a measurement; it does not start a timer.
        RestartBenchmark();
    }

    /// <summary>
    /// Clears this trial's counters and returns it to Waiting. This does not move
    /// the arm or target; automated trials restore those separately before solving.
    /// </summary>
    public void RestartBenchmark()
    {
        status = BenchmarkStatus.Waiting;
        solver_time_ms = 0;
        updates = 0;
        measuring = false;
    }

    /// <summary>
    /// Called immediately before the solver tries one update. Returning false tells
    /// it to skip the update. This direct call avoids relying on which Unity script
    /// happens to update first and keeps preparation outside the measured interval.
    /// </summary>
    public bool BeforeSolverUpdate()
    {
        measuring = false;

        if (use_automated_benchmarking && !trial_active)
            return false;

        if (status == BenchmarkStatus.Waiting)
        {
            RestartBenchmark();
            method = numerical_methods_script.SelectedMethod;
            try
            {
                // Exercise the method without timing it to reduce first-use costs.
                // The solver restores its starting joint angles before returning;
                // these practice attempts do not count toward maximum_updates.
                numerical_methods_script.WarmUpForBenchmark(warmup_updates);
                
                // Prime the timing callbacks without recording an update.
                AfterSolverUpdate();
                SolverFailed();
            }
            catch
            {
                // Warm-up errors are recorded without pretending a timed update ran.
                FinishBenchmark(BenchmarkStatus.Failed);
                return false;
            }
            status = BenchmarkStatus.Running;
        }

        if (status != BenchmarkStatus.Running)
            return false;

        // An arm already close enough needs zero measured updates.
        if (HasConverged())
        {
            FinishBenchmark(BenchmarkStatus.Converged);
            return false;
        }

        // The solver runs immediately after this timestamp. End timing before
        // checking convergence, printing messages, or writing the result file.
        measuring = true;
        started_at = Stopwatch.GetTimestamp();
        return true;
    }

    /// <summary>
    /// Stops timing one completed update, adds its duration to the running total,
    /// then checks whether the trial succeeded or used all its allowed attempts.
    /// </summary>
    public void AfterSolverUpdate()
    {
        // Capture the end immediately so bookkeeping below is not charged to solving.
        long finished_at = Stopwatch.GetTimestamp();

        if (!measuring)
            return;

        measuring = false;

        // Accumulate solver execution duration, excluding convergence checks and tick waits.
        solver_time_ms += (finished_at - started_at) * 1000.0 / Stopwatch.Frequency;
        updates++;

        if (HasConverged())
            FinishBenchmark(BenchmarkStatus.Converged);
        else if (updates >= Mathf.Max(1, maximum_updates))
            FinishBenchmark(BenchmarkStatus.UpdateLimitReached);
    }

    /// <summary>
    /// Records an update that threw an error. Its partial execution time and one
    /// attempted update are included, and the CSV stores the reason for failure.
    /// </summary>
    public void SolverFailed()
    {
        if (!measuring)
            return;

        measuring = false;
        solver_time_ms += (Stopwatch.GetTimestamp() - started_at) * 1000.0 / Stopwatch.Frequency;
        updates++;
        FinishBenchmark(BenchmarkStatus.Failed);
    }

    // "Converged" means the arm's tip is within tolerance of the target, measured
    // in world units. Invalid numerical positions must never count as a success.
    private bool HasConverged()
    {
        float error = Vector3.Distance(numerical_methods_script.EndEffector.transform.position, numerical_methods_script.Target.transform.position);
        if (float.IsNaN(error) || float.IsInfinity(error))
        {
            return false;
        }

        return error <= convergence_tolerance;
    }

    // Close one trial. Saving is always requested for automated experiments;
    // the CSV checkbox controls whether manual results are also saved.
    private void FinishBenchmark(BenchmarkStatus result)
    {
        status = result;
        Debug.Log($"Benchmark {method}: {status}; {updates} solver updates; {solver_time_ms:F6} ms solver execution time.", this);
        bool saved = !(use_automated_benchmarking || write_results_to_csv) || WriteCsvResult();

        if (use_automated_benchmarking)
        {
            trial_active = false;
            csv_write_failed = !saved;
            
            // The progress counter means successfully saved results, not attempts.
            if (saved) 
                completed_trials++;
        }
    }

    [ContextMenu("Log CSV File Path")]
    private void LogCsvFilePath()
    {
        // Available from the component's menu without having to finish a trial.
        Debug.Log($"Benchmark CSV: {ResultsFilePath}", this);
    }

    /// <summary>
    /// Appends one result row. Returns true only after writing and closing the file
    /// succeeds, so automation can stop honestly if the disk or permissions fail.
    /// </summary>
    private bool WriteCsvResult()
    {
        // File I/O happens after measurement, so exporting does not affect solver time.
        try
        {
            string path = ResultsFilePath;
            Directory.CreateDirectory(Path.GetDirectoryName(path));
            
            // Repeated trials share one suite file; write column names only once.
            bool needs_header = !File.Exists(path) || new FileInfo(path).Length == 0;
            
            // UTF-8 with a leading encoding marker helps Excel identify the text.
            using (var writer = new StreamWriter(path, true, new UTF8Encoding(true)))
            {
                if (needs_header)
                    writer.WriteLine("method,status,solver_time_ms,updates");

                // Always use decimal points, regardless of the computer's language.
                // Otherwise a decimal comma could be mistaken for a column separator.
                CultureInfo culture = CultureInfo.InvariantCulture;
                Vector3 _target_pos = numerical_methods_script.Target.transform.position;
                string str_target_pos = string.Format(culture, "{0:R} {1:R} {2:R}", _target_pos.x, _target_pos.y, _target_pos.z);

                // The values must stay in the same order as the header above.
                // Quote text that may contain commas; double any quotes in errors
                // so Excel reads the full message as one cell.
                writer.WriteLine(string.Join(",", new[]
                {
                    method.ToString(),
                    status.ToString(),
                    solver_time_ms.ToString("R", culture),
                    updates.ToString(culture)
                }));
            }

            Debug.Log($"Benchmark result saved to {path}", this);
            return true;
        }
        catch (Exception exception) when (exception is IOException || exception is UnauthorizedAccessException || exception is System.Security.SecurityException)
        {
            // Report the problem instead of silently counting this row as saved.
            Debug.LogWarning($"Could not save benchmark CSV: {exception.Message}");
            return false;
        }
    }
}
