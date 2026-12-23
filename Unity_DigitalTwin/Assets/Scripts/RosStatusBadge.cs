using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;

public class RosStatusBadge : MonoBehaviour
{
    [SerializeField] private Image statusDot;
    [SerializeField] private Text connectionText;
    [SerializeField] private string modeTag = "SIM";

    private ROSConnection _ros;
    private float _nextCheck;
    private static readonly Color ColOnline  = new Color(0.13f, 0.77f, 0.37f); // #22C55E
    private static readonly Color ColOffline = new Color(0.94f, 0.27f, 0.27f); // #EF4444

    void Start()
    {
        _ros = ROSConnection.GetOrCreateInstance();
        if (connectionText != null) connectionText.supportRichText = true;
    }

    void Update()
    {
        if (_ros == null || Time.unscaledTime < _nextCheck) return;
        _nextCheck = Time.unscaledTime + 0.5f;

        bool connected = _ros.HasConnectionThread && !_ros.HasConnectionError;
        if (statusDot != null) statusDot.color = connected ? ColOnline : ColOffline;

        if (connectionText != null)
        {
            string env = modeTag.Equals("REAL", System.StringComparison.OrdinalIgnoreCase) ? "Robot thật" : "Mô phỏng";
            string st = connected
                ? "<color=#4ADE80><b>Trực tuyến</b></color>"
                : "<color=#F87171><b>Ngoại tuyến</b></color>";
            connectionText.text = $"<b>ROS 2</b> <color=#94A3B8>({env})</color> · {st} <color=#94A3B8>· {_ros.RosIPAddress}</color>";
        }
    }
}