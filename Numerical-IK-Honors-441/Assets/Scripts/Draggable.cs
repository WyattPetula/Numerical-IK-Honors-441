
using UnityEngine;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Collider))]
public class Draggable : MonoBehaviour
{
    private Camera mainCamera;
    private Plane drag_plane;
    private Vector3 offset;
    private bool isDragging = false;

    void Awake()
    {
        if (mainCamera == null)
            mainCamera = Camera.main;
    }

    void Update()
    {
        Mouse mouse = Mouse.current;

        if (mouse == null || mainCamera == null)
            return;

        // Read mouse position using the new Input System.
        Vector2 mousePosition = mouse.position.ReadValue();

        Ray ray = mainCamera.ScreenPointToRay(mousePosition);

        // Begin dragging.
        if (mouse.leftButton.wasPressedThisFrame)
        {
            if (Physics.Raycast(ray, out RaycastHit hit) &&
                (hit.transform == transform ||
                 hit.transform.IsChildOf(transform)))
            {
                StartDrag(ray);
            }
        }

        // Continue dragging.
        if (isDragging && mouse.leftButton.isPressed)
        {
            Drag(ray);
        }

        // Stop dragging.
        if (mouse.leftButton.wasReleasedThisFrame)
        {
            isDragging = false;
        }
    }

    void StartDrag(Ray ray)
    {
        drag_plane = new Plane(
            Vector3.forward,
            transform.position
        );

        if (drag_plane.Raycast(ray, out float enter))
        {
            offset = transform.position - ray.GetPoint(enter);
            isDragging = true;
        }
    }

    void Drag(Ray ray)
    {
        if (drag_plane.Raycast(ray, out float enter))
        {
            Vector3 targetPoint = ray.GetPoint(enter) + offset;

            transform.position = targetPoint;
        }
    }
}
