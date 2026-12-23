using UnityEngine;
using UnityEngine.UI;

public class CameraSwitcher : MonoBehaviour
{
    [SerializeField] private Camera overviewCamera;
    [SerializeField] private Camera rgbdCamera;
    [SerializeField] private Text buttonLabel;

    private bool _isOverview = true;

    void Start() => ApplyCameraState();

    public void ToggleCamera()
    {
        _isOverview = !_isOverview;
        ApplyCameraState();
    }

    private void ApplyCameraState()
    {
        if (overviewCamera != null) overviewCamera.enabled = _isOverview;
        if (rgbdCamera != null) rgbdCamera.enabled = !_isOverview;
        if (buttonLabel != null)
            buttonLabel.text = _isOverview ? "Góc nhìn: Camera" : "Góc nhìn: Tự do 3D";
    }
}