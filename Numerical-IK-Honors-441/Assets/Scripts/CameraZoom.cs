using System.Collections.Generic;
using UnityEngine;
using UnityEngine.InputSystem;

/// <summary>
/// Fits the camera around a newly built arm and its target, then lets the user
/// zoom with the configured input action (normally the mouse wheel).
/// Framing runs when the arm is built, rather than following every joint movement.
/// </summary>
public class CameraZoom : MonoBehaviour
{
    public GameObject target_obj;
    public ArmAssembler arm_assembler_script;
    // Leave a little space around the fitted objects. 1.1 means 10% more room;
    // 1 means use the calculated fit without an extra margin.
    [Min(1f)] public float framing_padding = 1.1f;
    [Header("Input Action")]
    [SerializeField] private InputActionReference zoom_action;

    [Header("Zoom Settings")]
    // Speed controls how much each scroll changes the requested zoom. Smooth time
    // controls how gently the view moves toward it. The limits constrain manual zoom.
    [SerializeField] private float zoom_speed = 0.05f;
    [SerializeField] private float smooth_time = 0.1f;
    [SerializeField] private float min_zoom = 15f;
    [SerializeField] private float max_zoom = 60f;

    // An orthographic camera shows a flat view: size is half its visible height in
    // world units. A perspective camera instead uses a viewing angle in degrees.
    // Remember the fitted size and target marker size to keep that marker readable
    // when the user later zooms an orthographic view.
    private float initial_ortho_size;
    private Vector3 initial_scale;

    private Camera _camera;
    // The requested zoom and the smoothing speed are separate from the current
    // displayed zoom, allowing the camera to move gradually rather than jump.
    private float target_zoom;
    private float current_velocity;

    private void Awake()
    {
        // Record the initial settings before any automatic framing or user input.
        _camera = GetComponent<Camera>();
        target_zoom = _camera.orthographic ? _camera.orthographicSize : _camera.fieldOfView;
        initial_ortho_size = _camera.orthographicSize;
        initial_scale = target_obj.transform.localScale;
        // The assembler announces when all joints exist. Wait for that event so
        // the camera measures the actual arm, including after an automated rebuild.
        if (arm_assembler_script != null)
            arm_assembler_script.joints_ready.AddListener(FrameArm);
    }

    private void OnDestroy()
    {
        // Stop listening when this camera component is removed.
        if (arm_assembler_script != null)
            arm_assembler_script.joints_ready.RemoveListener(FrameArm);
    }

    /// <summary>
    /// Finds a view that contains the current arm and target with a small margin.
    /// Compare four orientations and keep whichever needs the least zooming out.
    /// Objects extending beyond the base or target are included too, so those two
    /// endpoints are not forced to the screen edges at the expense of clipping limbs.
    /// </summary>
    private void FrameArm()
    {
        Transform root = arm_assembler_script.ArmRoot;
        if (root == null) return;

        Vector3 base_position = root.position;
        Vector3 target_position = target_obj.transform.position;
        // Include both endpoints and the outer edges of every visible object.
        // Object centers alone could fit while a large sphere or limb is cut off.
        // A renderer's bounds are a box surrounding its visible geometry.
        var points = new List<Vector3> { base_position, target_position };
        foreach (Renderer renderer in root.GetComponentsInChildren<Renderer>())
            AddBoundsCorners(renderer.bounds, points);
        foreach (Renderer renderer in target_obj.GetComponentsInChildren<Renderer>())
            AddBoundsCorners(renderer.bounds, points);

        // Work out the direction from base to target in the arm's XY plane.
        // If they occupy the same point, use a safe default of zero degrees.
        Vector3 direction = target_position - base_position;
        float target_angle = direction.sqrMagnitude > 0.000001f
            ? Mathf.Atan2(direction.y, direction.x) * Mathf.Rad2Deg : 0f;
        float half_height = float.PositiveInfinity;
        Vector3 center = Vector3.zero;
        Vector3 extents = Vector3.zero;
        Quaternion rotation = Quaternion.identity;

        // Try horizontal/vertical world alignment and horizontal/vertical alignment
        // with the base-to-target line. Rotating a long arm across the short side of
        // the screen can waste space, so compare their required sizes explicitly.
        foreach (float angle in new[] { 0f, 90f, target_angle, target_angle - 90f })
        {
            Quaternion candidate = Quaternion.Euler(0, 0, angle);
            // Express every point relative to this proposed camera orientation.
            // Grow a box until it contains them all, then find its center and size.
            Quaternion to_view = Quaternion.Inverse(candidate);
            Bounds bounds = new Bounds(to_view * points[0], Vector3.zero);
            foreach (Vector3 point in points)
                bounds.Encapsulate(to_view * point);
            // Extents are half-width/half-height/half-depth. Aspect is screen width
            // divided by height: wide objects need less vertical room on a wide screen.
            // Choose a size that accommodates BOTH height and width.
            float size = Mathf.Max(0.01f, bounds.extents.y,
                bounds.extents.x / Mathf.Max(0.01f, _camera.aspect));
            // Keep the best candidate seen so far, including its matching center.
            if (size >= half_height) continue;
            half_height = size;
            rotation = candidate;
            center = candidate * bounds.center;
            extents = bounds.extents;
        }
        // Apply the selected view and add the requested breathing room.
        transform.rotation = rotation;
        half_height *= Mathf.Max(1f, framing_padding);
        // Keep the camera in front of all the objects, clear of its near clipping
        // plane (the closest distance it can display). In orthographic mode this
        // distance does not make objects appear smaller; orthographicSize does.
        float distance = Mathf.Max(15f, extents.z + _camera.nearClipPlane + 1f);
        if (_camera.orthographic)
        {
            _camera.orthographicSize = half_height;
            // Keep manual zoom limits compatible with arbitrarily large generated arms.
            min_zoom = Mathf.Min(min_zoom, half_height);
            max_zoom = Mathf.Max(max_zoom, half_height);
        }
        else
            // Perspective objects look smaller from farther away. Work out the
            // distance needed to fit the chosen height inside the viewing angle.
            distance = Mathf.Max(distance, extents.z + half_height / Mathf.Tan(_camera.fieldOfView * 0.5f * Mathf.Deg2Rad));

        transform.position = center - transform.forward * distance;
        // The far clipping plane is the farthest distance the camera can display.
        // Extend it when necessary so large arms are not lost beyond that distance.
        _camera.farClipPlane = Mathf.Max(_camera.farClipPlane, distance + extents.z + 1f);
        // Make this fitted view the new zoom destination and marker-size reference.
        // Otherwise the next frame could ease back toward the old, incorrect zoom.
        target_zoom = _camera.orthographic ? _camera.orthographicSize : _camera.fieldOfView;
        initial_ortho_size = _camera.orthographicSize;
        current_velocity = 0f;
    }

    // A box has eight corners. Choosing the negative or positive edge on each of
    // three axes generates all eight, covering the box even after camera rotation.
    // This bounding box can contain a little extra space around the actual mesh.
    private static void AddBoundsCorners(Bounds bounds, List<Vector3> points)
    {
        for (int corner = 0; corner < 8; corner++)
        {
            points.Add(bounds.center + Vector3.Scale(bounds.extents, new Vector3(
                (corner & 1) == 0 ? -1 : 1, (corner & 2) == 0 ? -1 : 1, (corner & 4) == 0 ? -1 : 1)));
        }
    }

    private void OnEnable()
    {
        // Start receiving the configured zoom input while this component is enabled.
        if (zoom_action != null) zoom_action.action.Enable();
    }

    private void OnDisable()
    {
        // Stop receiving that input while this component is disabled.
        if (zoom_action != null) zoom_action.action.Disable();
    }

    private void Update()
    {
        // In a flat view, enlarging the world-space target marker as we zoom out
        // keeps its apparent screen size approximately constant. This changes only
        // the marker's size, not its position or the benchmark's distance tolerance.
        if (_camera.orthographic)
        {
            float scaleFactor = _camera.orthographicSize / initial_ortho_size;
            target_obj.transform.localScale = initial_scale * scaleFactor  * 0.5f;
        }

        // Read vertical scrolling. With no assigned input action, treat it as zero
        // so the automatically fitted camera can still be used without manual zoom.
        float scrollValue = zoom_action != null ? zoom_action.action.ReadValue<Vector2>().y : 0f;

        if (scrollValue != 0f)
        {
            // Change the requested zoom, while respecting the manual limits.
            target_zoom -= scrollValue * zoom_speed;
            target_zoom = Mathf.Clamp(target_zoom, min_zoom, max_zoom);
        }

        // Move gradually toward the requested view. Orthographic mode changes the
        // visible world height; perspective mode changes the lens's viewing angle.
        if (_camera.orthographic)
        {
            _camera.orthographicSize = Mathf.SmoothDamp(_camera.orthographicSize, target_zoom, ref current_velocity, smooth_time);
        }
        else
        {
            _camera.fieldOfView = Mathf.SmoothDamp(_camera.fieldOfView, target_zoom, ref current_velocity, smooth_time);
        }
    }
}
