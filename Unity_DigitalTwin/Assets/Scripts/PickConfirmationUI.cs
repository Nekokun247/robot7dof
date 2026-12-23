using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class PickConfirmationUI : MonoBehaviour
{
    [Header("ROS 2 Topics")]
    [SerializeField] private string pickRequestTopic = "/hmi/pick_request";
    [SerializeField] private string commandTopic = "/hmi/command";

    [Header("UI References")]
    [SerializeField] private GameObject confirmCardPanel;
    [SerializeField] private Text titleText;
    [SerializeField] private Text targetInfoText;
    [SerializeField] private Button btnConfirmPick;
    [SerializeField] private Button btnRejectPick;

    [Header("Optional Reference")]
    [SerializeField] private DigitalTwinHMI hmiController;

    private ROSConnection _ros;
    private bool _pendingShow = false;
    private bool _pendingHide = false;
    private string _pendingInfo = string.Empty;

    void Start()
    {
        if (hmiController == null) hmiController = FindFirstObjectByType<DigitalTwinHMI>();
        if (confirmCardPanel != null) confirmCardPanel.SetActive(false);

        if (btnConfirmPick != null) btnConfirmPick.onClick.AddListener(OnConfirmClicked);
        if (btnRejectPick != null) btnRejectPick.onClick.AddListener(OnRejectClicked);

        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<StringMsg>(commandTopic);
        _ros.Subscribe<StringMsg>(pickRequestTopic, OnPickRequestReceived);
    }

    void Update()
    {
        if (_pendingHide)
        {
            _pendingHide = false;
            if (confirmCardPanel != null) confirmCardPanel.SetActive(false);
        }

        if (_pendingShow)
        {
            _pendingShow = false;
            if (titleText != null) titleText.text = "Đã phát hiện vật gắp — Chờ xác nhận";
            if (targetInfoText != null) targetInfoText.text = _pendingInfo;
            if (confirmCardPanel != null) confirmCardPanel.SetActive(true);
        }
    }

    private void OnPickRequestReceived(StringMsg msg)
    {
        if (msg == null || string.IsNullOrWhiteSpace(msg.data)) return;

        string raw = msg.data.Trim();
        if (raw.StartsWith("HIDE", System.StringComparison.OrdinalIgnoreCase))
        {
            _pendingHide = true;
            return;
        }

        string info = raw.StartsWith("SHOW|", System.StringComparison.OrdinalIgnoreCase)
            ? raw.Substring(5).Trim()
            : raw;

        _pendingInfo = string.IsNullOrEmpty(info) ? "Đã khóa mục tiêu gắp — Xác nhận thực thi?" : info;
        _pendingShow = true;
    }

    public void OnConfirmClicked()
    {
        if (_ros != null)
            _ros.Publish(commandTopic, new StringMsg { data = "CONFIRM_PICK" });

        if (confirmCardPanel != null) confirmCardPanel.SetActive(false);
        if (hmiController != null)
            hmiController.ShowExternalFeedback("Đã xác nhận gắp vật", DigitalTwinHMI.FeedbackTone.Success);
    }

    public void OnRejectClicked()
    {
        if (_ros != null)
            _ros.Publish(commandTopic, new StringMsg { data = "REJECT_PICK" });

        if (confirmCardPanel != null) confirmCardPanel.SetActive(false);
        if (hmiController != null)
            hmiController.ShowExternalFeedback("Đã bỏ qua — Quét lại mục tiêu", DigitalTwinHMI.FeedbackTone.Neutral);
    }

    public void ForceHideCard()
    {
        if (confirmCardPanel != null) confirmCardPanel.SetActive(false);
    }
}