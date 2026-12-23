using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class TelemetryHUD : MonoBehaviour
{
    [Serializable]
    public class JointBarUI
    {
        public Text nameText;
        public Slider barSlider;
        public Image fillImage;
        public Text angleText;
    }

    [Header("Robot References")]
    [SerializeField] private Transform robotRoot;
    [SerializeField] private Transform worldOrigin;
    [SerializeField] private Transform toolLink;

    [Header("ROS 2 Topics & Thresholds")]
    [SerializeField] private string fsmStateTopic = "/hmi/state";
    [SerializeField] private string gripperVisionTopic = "/hmi/vision_status";
    [SerializeField] private float updateInterval = 0.05f;
    [SerializeField] private float yellowThreshold = 0.75f;
    [SerializeField] private float redThreshold = 0.90f;

    [Header("UI References")]
    [SerializeField] private GameObject telemetryBody;
    [SerializeField] private Text titleText;
    [SerializeField] private Button collapseButton;
    [SerializeField] private Outline collapseButtonOutline;
    [SerializeField] private Text collapseButtonText;
    [SerializeField] private Text fsmStateText;
    [SerializeField] private Text tcpPosText;
    [SerializeField] private Text tcpRpyText;
    [SerializeField] private Text gripperVisionText;
    [SerializeField] private JointBarUI[] jointBars = new JointBarUI[7];

    private struct JointBinding
    {
        public ArticulationBody body;
        public float lowerDeg, upperDeg;
        public JointBarUI ui;
    }

    private readonly List<JointBinding> _bindings = new List<JointBinding>();
    private string _fsmState = "IDLE";
    private string _gvStatus = "Tay kẹp: Đang mở · Thị giác: Chờ mục tiêu";
    private bool _fsmDirty = true, _gvDirty = true, _isCollapsed = false;
    private float _nextUpdateTime;

    private static readonly Color ColGreen        = new Color(0.13f, 0.77f, 0.37f);       // #22C55E
    private static readonly Color ColYellow       = new Color(0.98f, 0.75f, 0.14f);       // #FBBF24
    private static readonly Color ColRed          = new Color(0.94f, 0.27f, 0.27f);       // #EF4444
    private static readonly Color ColCyan         = new Color(0.22f, 0.74f, 0.97f);       // #38BDF8
    private static readonly Color ColTitleNormal  = new Color(0.89f, 0.91f, 0.94f, 1f);   // #E2E8F0
    private static readonly Color ColTitleMuted   = new Color(0.58f, 0.64f, 0.72f, 1f);   // #94A3B8
    private static readonly Color ColBtnIdleOut   = new Color(0.39f, 0.45f, 0.55f, 0.75f);// #64748B
    private static readonly Color ColBtnOpenOut   = new Color(0.22f, 0.74f, 0.97f, 0.88f);// #38BDF8
    private static readonly Color ColBtnIdleText  = new Color(0.80f, 0.84f, 0.88f, 1f);   // #CBD5E1
    private static readonly Color ColBtnOpenText  = new Color(0.97f, 0.98f, 0.99f, 1f);   // #F8FAFC

    void Start()
    {
        if (worldOrigin == null) worldOrigin = robotRoot;
        if (collapseButton != null) collapseButton.onClick.AddListener(ToggleCollapse);

        BindRevoluteJoints();
        ApplyCollapseVisuals();

        ROSConnection ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(fsmStateTopic, msg =>
        {
            if (msg == null || string.IsNullOrEmpty(msg.data)) return;
            _fsmState = msg.data.Trim().ToUpperInvariant();
            _fsmDirty = true;
        });
        ros.Subscribe<StringMsg>(gripperVisionTopic, msg =>
        {
            if (msg == null || string.IsNullOrEmpty(msg.data)) return;
            _gvStatus = FormatVisionStatus(msg.data.Trim());
            _gvDirty = true;
        });
    }

    void Update()
    {
        if (Time.unscaledTime < _nextUpdateTime) return;
        _nextUpdateTime = Time.unscaledTime + updateInterval;

        if (_fsmDirty && fsmStateText != null)
        {
            _fsmDirty = false;
            fsmStateText.text = $"Trạng thái: {FormatFsmLabel(_fsmState)}";
            fsmStateText.color = GetFsmColor(_fsmState);
        }
        if (_gvDirty && gripperVisionText != null)
        {
            _gvDirty = false;
            gripperVisionText.text = _gvStatus;
        }

        if (!_isCollapsed) UpdateTcpDisplay();
        UpdateJointBars();
    }

    public void ToggleCollapse()
    {
        _isCollapsed = !_isCollapsed;
        ApplyCollapseVisuals();

        if (telemetryBody != null && telemetryBody.transform.parent != null)
        {
            RectTransform cardRt = telemetryBody.transform.parent as RectTransform;
            RectTransform sidebarRt = telemetryBody.transform.parent.parent as RectTransform;
            if (cardRt != null) LayoutRebuilder.ForceRebuildLayoutImmediate(cardRt);
            if (sidebarRt != null) LayoutRebuilder.ForceRebuildLayoutImmediate(sidebarRt);
        }
    }

    private void ApplyCollapseVisuals()
    {
        if (telemetryBody != null) telemetryBody.SetActive(!_isCollapsed);

        if (titleText != null)
        {
            titleText.text = _isCollapsed ? "Tổng quan hệ thống (Đang ẩn)" : "Tổng quan hệ thống";
            titleText.color = _isCollapsed ? ColTitleMuted : ColTitleNormal;
        }

        if (collapseButtonText != null)
        {
            collapseButtonText.text = _isCollapsed ? "Mở" : "Ẩn";
            collapseButtonText.color = _isCollapsed ? ColBtnOpenText : ColBtnIdleText;
        }

        if (collapseButtonOutline != null)
            collapseButtonOutline.effectColor = _isCollapsed ? ColBtnOpenOut : ColBtnIdleOut;
    }

    private void BindRevoluteJoints()
    {
        _bindings.Clear();
        if (robotRoot == null) return;

        int idx = 0;
        foreach (var body in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (body.jointType != ArticulationJointType.RevoluteJoint) continue;
            if (idx >= jointBars.Length) break;

            JointBarUI ui = jointBars[idx];
            if (ui != null && ui.nameText != null) ui.nameText.text = $"J{idx + 1}";

            float lower = body.xDrive.lowerLimit;
            float upper = body.xDrive.upperLimit;
            if (upper - lower < 1f) { lower = -180f; upper = 180f; }

            _bindings.Add(new JointBinding { body = body, lowerDeg = lower, upperDeg = upper, ui = ui });
            idx++;
        }
    }

    private void UpdateTcpDisplay()
    {
        if (toolLink == null || worldOrigin == null) return;

        Vector3 pU = worldOrigin.InverseTransformPoint(toolLink.position);
        float rx = pU.z * 1000f;
        float ry = -pU.x * 1000f;
        float rz = pU.y * 1000f;

        Quaternion qU = Quaternion.Inverse(worldOrigin.rotation) * toolLink.rotation;
        Vector3 rpy = QuaternionToRpyDeg(new Quaternion(-qU.z, qU.x, -qU.y, qU.w));

        if (tcpPosText != null) tcpPosText.text = $"TCP (mm): {rx,6:F1}  | {ry,6:F1}  | {rz,6:F1}";
        if (tcpRpyText != null) tcpRpyText.text = $"RPY (°) : {rpy.x,6:F1}  | {rpy.y,6:F1}  | {rpy.z,6:F1}";
    }

    private void UpdateJointBars()
    {
        for (int i = 0; i < _bindings.Count; i++)
        {
            JointBinding b = _bindings[i];
            if (b.body == null || b.ui == null) continue;

            float deg = b.body.jointPosition.dofCount > 0
                ? b.body.jointPosition[0] * Mathf.Rad2Deg
                : b.body.xDrive.target;

            float span = b.upperDeg - b.lowerDeg;
            float t = Mathf.Clamp01((deg - b.lowerDeg) / span);
            float limitRatio = Mathf.Abs(deg - 0.5f * (b.lowerDeg + b.upperDeg)) / (0.5f * span);

            if (b.ui.barSlider != null) b.ui.barSlider.value = t;
            if (b.ui.fillImage != null)
                b.ui.fillImage.color = limitRatio >= redThreshold
                    ? ColRed
                    : (limitRatio >= yellowThreshold ? ColYellow : ColGreen);
            if (b.ui.angleText != null) b.ui.angleText.text = $"{deg,6:F1}°";
        }
    }

    private static Vector3 QuaternionToRpyDeg(Quaternion q)
    {
        float roll = Mathf.Atan2(2f * (q.w * q.x + q.y * q.z), 1f - 2f * (q.x * q.x + q.y * q.y)) * Mathf.Rad2Deg;
        float pitch = Mathf.Asin(Mathf.Clamp(2f * (q.w * q.y - q.z * q.x), -1f, 1f)) * Mathf.Rad2Deg;
        float yaw = Mathf.Atan2(2f * (q.w * q.z + q.x * q.y), 1f - 2f * (q.y * q.y + q.z * q.z)) * Mathf.Rad2Deg;
        return new Vector3(roll, pitch, yaw);
    }

    private static string FormatFsmLabel(string state)
    {
        return state switch
        {
            "IDLE"         => "Sẵn sàng",
            "DETECTING"    => "Đang nhận diện",
            "WAIT_CONFIRM" => "Chờ xác nhận gắp",
            "PLANNING"     => "Đang tính quỹ đạo",
            "PICKING"      => "Đang gắp vật",
            "AVOIDING"     => "Tránh vật cản",
            "DROPPING"     => "Đang thả vật",
            "HOMING"       => "Đang về Home",
            "PAUSED"       => "Đang tạm dừng",
            "RUNNING"      => "Đang vận hành",
            "MANUAL_IDLE"  => "Thủ công · Sẵn sàng",
            "MANUAL_FK"    => "Thủ công · Chạy FK",
            "MANUAL_IK"    => "Thủ công · Chạy IK",
            "ESTOP"        => "DỪNG KHẨN CẤP",
            "ERROR"        => "Lỗi hệ thống",
            _              => state
        };
    }

    private static string FormatVisionStatus(string raw)
    {
        return raw
            .Replace("Gripper: OPEN", "Tay kẹp: Đang mở")
            .Replace("Gripper: CLOSED", "Tay kẹp: Đang đóng")
            .Replace("  |  YOLO:", " · Thị giác:")
            .Replace("| YOLO:", "· Thị giác:");
    }

    private static Color GetFsmColor(string state)
    {
        if (state.Contains("ESTOP") || state.Contains("ERROR")) return ColRed;
        if (state.Contains("AVOID") || state.Contains("PAUSE") || state.Contains("WAIT") || state.Contains("MANUAL")) return ColYellow;
        if (state.Contains("PICK") || state.Contains("DROP") || state.Contains("PLAN") || state.Contains("RUNNING")) return ColGreen;
        return ColCyan;
    }
}