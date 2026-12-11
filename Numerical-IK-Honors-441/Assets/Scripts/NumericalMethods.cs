using UnityEngine;
using MathNet.Numerics.LinearAlgebra;
using System.Collections.Generic;
using MathNet.Numerics;
using System;
using System.Linq;
using UnityEngine.Events;

public class NumericalMethods : MonoBehaviour
{
    public enum NumericalMethod
    {
        CyclicCoordinateDescent,
        Inverse,
        Transpose,
        Pseudoinverse,
        DampenedLeastSquares
    }

    [SerializeField] private NumericalMethod numerical_method;
    [SerializeField] private GameObject ee_obj;
    [SerializeField] private GameObject target_obj;
    [SerializeField] private List<GameObject> joint_objs;
    [SerializeField] private List<RevoluteJoint> joint_rjs;
    
    private MatrixBuilder<float> M = Matrix<float>.Build; // Matrix builder shortcut.
    private VectorBuilder<float> V = Vector<float>.Build; // Matrix builder shortcut.
    private Matrix<float> JT; // Jacobian Transpose
    private Matrix<float> J; // Jacobian matrix
    private Matrix<float> JPS; // Jacobian Pseudoinverse
    private Matrix<float> I; // Identity
    private Vector<float> e; // Error between targets and end effectors
    private Vector<float> da; // Delta joint angles

    public ArmAssembler arm_assembler_script;
    private bool begin_updates;
    private Benchmarking benchmarking_script;

    public NumericalMethod SelectedMethod => numerical_method;
    public float AlphaPseudoinverse => alpha_ps;
    public float DampingLambda => lambda;

    public void SetSolverMethod(NumericalMethod selected_method)
    {
        numerical_method = selected_method;
    }
    public GameObject EndEffector => ee_obj;
    public GameObject Target => target_obj;

    // Scalars
    private float alpha_tr;
    private float alpha_in;
    [SerializeField] private float alpha_ps; // Set by user
    [SerializeField] private float lambda; // Set by user

    public bool debug_mode = true;
    public bool debug_inverse = false;

    void Awake()
    {
        begin_updates = false;
        benchmarking_script = GetComponent<Benchmarking>();
        arm_assembler_script.joints_ready.AddListener(Setup);
    }
    void OnDestroy()
    {
        arm_assembler_script.joints_ready.RemoveListener(Setup);
    }

    void Setup()
    {
        joint_objs = GameObject.FindGameObjectsWithTag("Joint").ToList();
        ee_obj = GameObject.FindGameObjectWithTag("End-Effector");

        // Sort the joints from deepest (closest to end effector) to shallowest (closest to base).
        joint_objs = Ext.SortByDepth(joint_objs);

        // Create a list of the joints' angle-controlling scripts for easy reference.
        joint_rjs = new List<RevoluteJoint>();
        foreach(GameObject joint_obj in joint_objs)
        {
            if (joint_obj.TryGetComponent(out RevoluteJoint rj))
            {
                joint_rjs.Add(rj);
            }
        }

        J = M.Dense(3, joint_objs.Count);
        JT = M.Dense(joint_objs.Count, 3);
        I = M.DenseIdentity(J.RowCount);
        e = V.Dense(3);
        da = V.Dense(joint_objs.Count);

        Debug.Log($"J is size ({J.RowCount} x {J.ColumnCount})");
        begin_updates = true;
    }

    void FixedUpdate()
    {
        if (benchmarking_script != null && benchmarking_script.UsingAutomatedBenchmarking) 
            return;

        RunSolverUpdate();
    }

    public void RunSolverUpdate()
    {
        if (begin_updates)
        {
            bool measure = benchmarking_script != null && benchmarking_script.isActiveAndEnabled;
            
            if (measure && !benchmarking_script.BeforeSolverUpdate()) 
                return;

            try
            {
                SolveUpdate();
            }
            catch
            {
                if (measure) benchmarking_script.SolverFailed();
                if (!measure || !benchmarking_script.UsingAutomatedBenchmarking) throw;
                return;
            }
            if (measure) benchmarking_script.AfterSolverUpdate();
        }
    }

    public void WarmUpForBenchmark(int iterations)
    {
        float[] angles = joint_rjs.Select(joint => joint.currentAngle).ToArray();
        try
        {
            for (int i = 0; i < Mathf.Max(1, iterations); i++) SolveUpdate();
        }
        finally
        {
            for (int i = 0; i < angles.Length; i++) joint_rjs[i].SetAngle(angles[i]);
        }
    }

    private void SolveUpdate()
    {
        if(numerical_method == NumericalMethod.CyclicCoordinateDescent)
        {
            PerformCCD();
        }
        else if(numerical_method == NumericalMethod.Inverse)
        {
            UpdateErrorVector();
            UpdateJacobian();   
            JT = J.Transpose();
            CalculateAlpha();
            UpdateDeltaAnglesIN();
            ApplyDeltaAngles();
        }
        else if(numerical_method == NumericalMethod.Transpose)
        {
            UpdateErrorVector();
            UpdateJacobian();
            JT = J.Transpose();   
            CalculateAlpha();
            UpdateDeltaAnglesTR();
            ApplyDeltaAngles();
        }
        else if(numerical_method == NumericalMethod.Pseudoinverse)
        {
            UpdateErrorVector();
            UpdateJacobian();   
            CalculateConugateTranspose();
            UpdateDeltaAnglesPS();
            ApplyDeltaAngles();
        }
        else
        {
            UpdateErrorVector();
            UpdateJacobian();
            JT = J.Transpose();  
            UpdateDeltaAnglesDLS();
            ApplyDeltaAngles();
        }
    }

    private void PerformCCD()
    {
        foreach(RevoluteJoint joint_rj in joint_rjs)
        {
            Vector3 joint_effector_v = ee_obj.transform.position - joint_rj.transform.position;
            Vector3 joint_target_v = target_obj.transform.position - joint_rj.transform.position;

            float z_angle = Vector3.SignedAngle(joint_effector_v, joint_target_v, joint_rj.localZAxis);
            joint_rj.AddAngle(z_angle);
        }
    }

    /// <summary>
    /// Updates the vectors for error = target position - end effector position.
    /// </summary>
    private void UpdateErrorVector()
    {
        e[0] = target_obj.transform.position.x - ee_obj.transform.position.x;
        e[1] = target_obj.transform.position.y- ee_obj.transform.position.y;
        e[2] = target_obj.transform.position.z - ee_obj.transform.position.z;

        Vector3 debug_e = new Vector3(
            e[0], 
            e[1], 
            e[2]
        );

        Debug.DrawRay(ee_obj.transform.position, debug_e, Color.red);
    }

    /// <summary>
    /// Computes each partial derivative of end effector position with respect to joint angle.
    /// </summary>
    /// <param name="ee_position"></param>
    /// <param name="unit_joint_axis"></param>
    /// <param name="joint_position"></param>
    /// <returns></returns>
    private void UpdateJacobian()
    {
        Vector3 ee_pos = ee_obj.transform.position;
        for(int c = 0; c < J.ColumnCount; c++) // Number of joints
        {
            Vector3 joint_pos = joint_objs[c].transform.position;
            Vector3 unit_joint_axis = joint_rjs[c].transform.forward;

            Vector3 result = Vector3.Cross(unit_joint_axis, ee_pos - joint_pos);

            J[0, c] = result.x;
            J[1, c] = result.y;
            J[2, c] = result.z;
            
            if(debug_mode)
            {
                if(c - 1 >= 0)
                    Debug.DrawRay(joint_objs[c - 1].transform.position, result);
                else
                    Debug.DrawRay(ee_obj.transform.position, result);
            }
        }

        if(debug_mode && debug_inverse)
            DebugInverse();
    }

    private void DebugInverse()
    {
        Matrix<float> Jsub = J.SubMatrix(0, 2, 0, 2);
        Matrix<float> Jinv = Jsub.Inverse();
        for(int c = 0; c < Jinv.RowCount; c++) // Number of joints
        {
            Vector2 result = new Vector2(Jinv.Row(c).At(0), Jinv.Row(c).At(1));

            if(debug_mode)
            {
                if(c - 1 >= 0)
                    Debug.DrawRay(joint_objs[c - 1].transform.position, result, Color.blueViolet);
                else
                    Debug.DrawRay(ee_obj.transform.position, result, Color.blueViolet);
            }
        }
    }

    /// <summary>
    /// Calculates the scalar approximation a.
    /// </summary>
    private void CalculateAlpha()
    {
        Vector<float> JJTe = J * (JT * e);
        float numerator = e.DotProduct(JJTe);
        float denominator = JJTe.DotProduct(JJTe);

        if(denominator.AlmostEqual(0))
        {
            alpha_tr = alpha_in = 0;
        }
        else
        {
            alpha_tr = alpha_in = numerator / denominator;
        }
    }

    private void ApplyDeltaAngles()
    {
        for(int i = 0; i < joint_rjs.Count; i++)
        {
            joint_rjs[i].AddAngle(da[i] * Mathf.Rad2Deg);
        }
    }

    // =============================================================================
    // INVERSE
    // =============================================================================
    private void UpdateDeltaAnglesIN()
    {
        if(!J.Determinant().AlmostEqual(0))
        {
            da = alpha_in * (J.Inverse() * e);
        }
        else
        {
            throw new Exception($"Jacobian is not invertible! Rank is {J.Rank()}, J = {J.ToString()}.");
        }
    }

    // =============================================================================
    // TRANSPOSE
    // =============================================================================
    private void UpdateDeltaAnglesTR()
    {
        da = alpha_tr * (JT * e);
    }

    // =============================================================================
    // PSEUDOINVERSE
    // =============================================================================
    private void CalculateConugateTranspose()
    {
        JPS = J.PseudoInverse();
    }
    private void UpdateDeltaAnglesPS()
    {
        da = alpha_ps * (JPS * e);
    }

    // =============================================================================
    // DAMPENED LEAST SQUARES
    // =============================================================================

    private void UpdateDeltaAnglesDLS()
    {
        Matrix<float> A = J * JT + Mathf.Pow(lambda, 2) * I;
        Vector<float> x = A.Solve(e);
        da = JT * x;
    }
}
