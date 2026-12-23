using UnityEngine;
using UnityEngine.UI;
using UnityEngine.EventSystems;
using UnityEngine.InputSystem;

[RequireComponent(typeof(Camera))]
public class OrbitCamera : MonoBehaviour
{
    [Header("Target Settings")]
    [SerializeField] private Transform target;
    [SerializeField] private Vector3 targetOffset = new Vector3(0f, 0.30f, 0f);

    [Header("Control Sensitivity")]
    [SerializeField] private float orbitSpeed = 0.25f;
    [SerializeField] private float panSpeed = 0.0015f;
    [SerializeField] private float zoomSpeed = 0.15f;
    [SerializeField] private float minDistance = 0.35f;
    [SerializeField] private float maxDistance = 4.0f;
    [SerializeField] private float minPitch = 5f;
    [SerializeField] private float maxPitch = 85f;

    private Camera _cam;
    private Vector3 _pivot, _initPivot;
    private float _distance, _yaw, _pitch, _initDistance, _initYaw, _initPitch;
    private bool _isOrbiting, _isPanning;

    void Start()
    {
        _cam = GetComponent<Camera>();
        _pivot = target != null ? target.position + targetOffset : new Vector3(-0.25f, 0.25f, 0.30f);

        Vector3 offset = transform.position - _pivot;
        _distance = Mathf.Clamp(offset.magnitude, minDistance, maxDistance);

        Vector3 euler = Quaternion.LookRotation(-offset.normalized, Vector3.up).eulerAngles;
        _yaw = euler.y;
        _pitch = Mathf.Clamp(euler.x > 180f ? euler.x - 360f : euler.x, minPitch, maxPitch);

        _initPivot = _pivot;
        _initDistance = _distance;
        _initYaw = _yaw;
        _initPitch = _pitch;

        ApplyTransform();
    }

    void LateUpdate()
    {
        if (_cam == null || !_cam.enabled) return;

        Mouse mouse = Mouse.current;
        Keyboard keyboard = Keyboard.current;

        bool typingInput = EventSystem.current != null &&
                           EventSystem.current.currentSelectedGameObject != null &&
                           EventSystem.current.currentSelectedGameObject.GetComponent<InputField>() != null;

        if (!typingInput && keyboard != null && keyboard.rKey.wasPressedThisFrame)
        {
            ResetView();
            return;
        }
        if (mouse == null) return;

        bool overUI = EventSystem.current != null && EventSystem.current.IsPointerOverGameObject();
        if (mouse.rightButton.wasPressedThisFrame && !overUI) _isOrbiting = true;
        if (!mouse.rightButton.isPressed) _isOrbiting = false;
        if (mouse.middleButton.wasPressedThisFrame && !overUI) _isPanning = true;
        if (!mouse.middleButton.isPressed) _isPanning = false;

        Vector2 delta = mouse.delta.ReadValue();
        if (_isOrbiting)
        {
            _yaw += delta.x * orbitSpeed;
            _pitch = Mathf.Clamp(_pitch - delta.y * orbitSpeed, minPitch, maxPitch);
        }
        if (_isPanning)
        {
            float scale = panSpeed * _distance;
            _pivot -= transform.right * (delta.x * scale);
            _pivot -= transform.up * (delta.y * scale);
        }
        if (!overUI)
        {
            float scrollY = mouse.scroll.ReadValue().y;
            if (Mathf.Abs(scrollY) > 0.01f)
            {
                float step = Mathf.Abs(scrollY) > 10f ? scrollY / 120f : scrollY;
                _distance = Mathf.Clamp(_distance - step * zoomSpeed, minDistance, maxDistance);
            }
        }

        ApplyTransform();
    }

    public void ResetView()
    {
        _pivot = _initPivot;
        _distance = _initDistance;
        _yaw = _initYaw;
        _pitch = _initPitch;
        ApplyTransform();
    }

    private void ApplyTransform()
    {
        Quaternion rot = Quaternion.Euler(_pitch, _yaw, 0f);
        transform.rotation = rot;
        transform.position = _pivot + rot * new Vector3(0f, 0f, -_distance);
    }
}