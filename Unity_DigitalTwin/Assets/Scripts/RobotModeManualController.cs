using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using RosMessageTypes.Std;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;

public class RobotModeManualController : MonoBehaviour
{
    [Serializable]
    public class FKJointSliderUI
    {
        public Text nameText;
        public Slider slider;
        public InputField valueInput;
    }

    [Header("Robot References")]
    [SerializeField] private Transform robotRoot;
    [SerializeField] private Transform worldOrigin;
    [SerializeField] private Transform toolLink;
    [SerializeField] private DigitalTwinHMI hmiController;

    [Header("ROS 2 Topics")]
    [SerializeField] private string commandTopic = "/hmi/command";
    [SerializeField] private string manualFkTopic = "/hmi/manual_fk";
    [SerializeField] private string manualIkTopic = "/hmi/manual_ik";
    [SerializeField] private string ikFrameId = "world";

    [Header("Mode Switcher UI")]
    [SerializeField] private Button btnModeAuto;
    [SerializeField] private Image imgModeAuto;
    [SerializeField] private Outline outModeAuto;
    [SerializeField] private Text txtModeAuto;
    [SerializeField] private Button btnModeManual;
    [SerializeField] private Image imgModeManual;
    [SerializeField] private Outline outModeManual;
    [SerializeField] private Text txtModeManual;

    [Header("Workspace Collapse & Panels")]
    [SerializeField] private GameObject workspaceBody;
    [SerializeField] private Text workspaceTitleText;
    [SerializeField] private Button btnCollapseWorkspace;
    [SerializeField] private Outline outCollapseWorkspace;
    [SerializeField] private Text txtCollapseWorkspace;
    [SerializeField] private GameObject jointMonitorPanel;
    [SerializeField] private GameObject manualBody;

    [Header("FK / IK Sub-Tab UI")]
    [SerializeField] private Button btnTabFK;
    [SerializeField] private Image imgTabFK;
    [SerializeField] private Outline outTabFK;
    [SerializeField] private Text txtTabFK;
    [SerializeField] private Button btnTabIK;
    [SerializeField] private Image imgTabIK;
    [SerializeField] private Outline outTabIK;
    [SerializeField] private Text txtTabIK;
    [SerializeField] private GameObject fkPanel;
    [SerializeField] private GameObject ikPanel;

    [Header("FK Controls (7 Khớp — Slider & Nhập số)")]
    [SerializeField] private FKJointSliderUI[] fkSliders = new FKJointSliderUI[7];
    [SerializeField] private Button btnSyncFK;
    [SerializeField] private Button btnSendFK;

    [Header("IK Controls (World FLU: mm & deg)")]
    [SerializeField] private InputField inputX;
    [SerializeField] private InputField inputY;
    [SerializeField] private InputField inputZ;
    [SerializeField] private InputField inputRoll;
    [SerializeField] private InputField inputPitch;
    [SerializeField] private InputField inputYaw;
    [SerializeField] private Button btnSyncIK;
    [SerializeField] private Button btnSendIK;

    [Header("Manual Gripper Controls")]
    [SerializeField] private Button btnGripperOpen;
    [SerializeField] private Button btnGripperClose;

    private struct JointInfo
    {
        public string rosName;
        public ArticulationBody body;
        public FKJointSliderUI ui;
    }

    private readonly List<JointInfo> _joints = new List<JointInfo>();
    private ROSConnection _ros;
    private bool _isManualMode = false;
    private bool _isIkTab = false;
    private bool _isWorkspaceCollapsed = false;

    public bool IsManualMode => _isManualMode;

    private static readonly Color ColAutoActiveBg     = new Color(0.08f, 0.50f, 0.24f, 1f);    // #15803D
    private static readonly Color ColAutoActiveBorder = new Color(0.29f, 0.87f, 0.50f, 0.88f); // #4ADE80
    private static readonly Color ColManActiveBg      = new Color(0.71f, 0.33f, 0.04f, 1f);    // #B45309
    private static readonly Color ColManActiveBorder  = new Color(0.98f, 0.75f, 0.14f, 0.88f); // #FBBF24
    private static readonly Color ColTabActiveBg      = new Color(0.01f, 0.52f, 0.78f, 1f);    // #0284C7
    private static readonly Color ColTabActiveBorder  = new Color(0.22f, 0.74f, 0.97f, 0.90f); // #38BDF8

    private static readonly Color ColInactiveBg       = new Color(0.12f, 0.16f, 0.23f, 1f);    // #1E293B
    private static readonly Color ColInactiveBorder   = new Color(0.39f, 0.45f, 0.55f, 0.75f); // #64748B
    private static readonly Color ColTextActive       = new Color(0.97f, 0.98f, 0.99f, 1f);    // #F8FAFC
    private static readonly Color ColTextInactive     = new Color(0.80f, 0.84f, 0.88f, 1f);    // #CBD5E1
    private static readonly Color ColTitleAuto        = new Color(0.89f, 0.91f, 0.94f, 1f);    // #E2E8F0
    private static readonly Color ColTitleMuted       = new Color(0.58f, 0.64f, 0.72f, 1f);    // #94A3B8
    private static readonly Color ColTitleManual      = new Color(0.98f, 0.75f, 0.14f, 1f);    // #FBBF24

    void Start()
    {
        if (worldOrigin == null) worldOrigin = robotRoot;
        if (hmiController == null) hmiController = FindFirstObjectByType<DigitalTwinHMI>();

        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<StringMsg>(commandTopic);
        _ros.RegisterPublisher<JointStateMsg>(manualFkTopic);
        _ros.RegisterPublisher<PoseStampedMsg>(manualIkTopic);

        SetupJointSliders();
        BindButtons();

        ApplyModeUI(false, publishToRos: false);
        ApplySubTabUI(false);
        ApplyWorkspaceCollapseUI();
    }

    private void SetupJointSliders()
    {
        _joints.Clear();
        if (robotRoot == null) return;

        int idx = 0;
        foreach (var body in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (body.jointType != ArticulationJointType.RevoluteJoint) continue;
            if (idx >= fkSliders.Length) break;

            UrdfJoint uj = body.GetComponent<UrdfJoint>();
            string rosName = (uj != null && !string.IsNullOrEmpty(uj.jointName))
                ? uj.jointName.Trim()
                : $"joint_{idx + 1}";

            FKJointSliderUI ui = fkSliders[idx];
            if (ui != null)
            {
                if (ui.nameText != null) ui.nameText.text = $"J{idx + 1}";

                float lower = body.xDrive.lowerLimit;
                float upper = body.xDrive.upperLimit;
                if (upper - lower < 1f) { lower = -180f; upper = 180f; }

                Slider capturedSlider = ui.slider;
                InputField capturedInput = ui.valueInput;

                if (capturedSlider != null)
                {
                    capturedSlider.minValue = lower;
                    capturedSlider.maxValue = upper;
                    capturedSlider.onValueChanged.AddListener(val =>
                    {
                        if (capturedInput != null)
                            capturedInput.SetTextWithoutNotify(val.ToString("F1", CultureInfo.InvariantCulture));
                    });
                }

                if (capturedInput != null && capturedSlider != null)
                {
                    capturedInput.onEndEdit.AddListener(rawText =>
                    {
                        if (TryParseRaw(rawText, out float parsed))
                        {
                            float clamped = Mathf.Clamp(parsed, capturedSlider.minValue, capturedSlider.maxValue);
                            capturedSlider.SetValueWithoutNotify(clamped);
                            capturedInput.SetTextWithoutNotify(clamped.ToString("F1", CultureInfo.InvariantCulture));
                        }
                        else
                        {
                            capturedInput.SetTextWithoutNotify(capturedSlider.value.ToString("F1", CultureInfo.InvariantCulture));
                        }
                    });
                }
            }

            _joints.Add(new JointInfo { rosName = rosName, body = body, ui = ui });
            idx++;
        }
    }

    private void BindButtons()
    {
        if (btnModeAuto != null) btnModeAuto.onClick.AddListener(() => SetManualMode(false));
        if (btnModeManual != null) btnModeManual.onClick.AddListener(() => SetManualMode(true));

        if (btnCollapseWorkspace != null) btnCollapseWorkspace.onClick.AddListener(ToggleWorkspaceCollapse);

        if (btnTabFK != null) btnTabFK.onClick.AddListener(() => SetSubTab(false));
        if (btnTabIK != null) btnTabIK.onClick.AddListener(() => SetSubTab(true));

        if (btnSyncFK != null) btnSyncFK.onClick.AddListener(SyncFKFromCurrentRobot);
        if (btnSendFK != null) btnSendFK.onClick.AddListener(SendFKCommand);

        if (btnSyncIK != null) btnSyncIK.onClick.AddListener(SyncIKFromCurrentTCP);
        if (btnSendIK != null) btnSendIK.onClick.AddListener(SendIKCommand);

        if (btnGripperOpen != null) btnGripperOpen.onClick.AddListener(() => SendGripperCommand(true));
        if (btnGripperClose != null) btnGripperClose.onClick.AddListener(() => SendGripperCommand(false));
    }

    public void ToggleWorkspaceCollapse()
    {
        _isWorkspaceCollapsed = !_isWorkspaceCollapsed;
        ApplyWorkspaceCollapseUI();
    }

    private void ApplyWorkspaceCollapseUI()
    {
        if (workspaceBody != null) workspaceBody.SetActive(!_isWorkspaceCollapsed);

        if (txtCollapseWorkspace != null)
        {
            txtCollapseWorkspace.text = _isWorkspaceCollapsed ? "Mở" : "Ẩn";
            txtCollapseWorkspace.color = _isWorkspaceCollapsed ? ColTextActive : ColTextInactive;
        }

        if (outCollapseWorkspace != null)
            outCollapseWorkspace.effectColor = _isWorkspaceCollapsed ? ColTabActiveBorder : ColInactiveBorder;

        RefreshWorkspaceHeader();
        RebuildSidebarLayout();
    }

    private void RefreshWorkspaceHeader()
    {
        if (workspaceTitleText == null) return;

        if (_isManualMode)
        {
            string tabTag = _isIkTab ? "IK" : "FK";
            workspaceTitleText.text = _isWorkspaceCollapsed
                ? $"Điều khiển thủ công · {tabTag} (Đang ẩn)"
                : "Điều khiển thủ công";
            workspaceTitleText.color = ColTitleManual;
        }
        else
        {
            workspaceTitleText.text = _isWorkspaceCollapsed
                ? "Góc khớp hiện tại (Đang ẩn)"
                : "Góc khớp hiện tại (J1–J7)";
            workspaceTitleText.color = _isWorkspaceCollapsed ? ColTitleMuted : ColTitleAuto;
        }
    }

    public void SetManualMode(bool manual)
    {
        if (_isManualMode == manual) return;
        ApplyModeUI(manual, publishToRos: true);
    }

    private void ApplyModeUI(bool manual, bool publishToRos)
    {
        _isManualMode = manual;

        if (jointMonitorPanel != null) jointMonitorPanel.SetActive(!manual);
        if (manualBody != null) manualBody.SetActive(manual);

        if (imgModeAuto != null) imgModeAuto.color = manual ? ColInactiveBg : ColAutoActiveBg;
        if (outModeAuto != null) outModeAuto.effectColor = manual ? ColInactiveBorder : ColAutoActiveBorder;
        if (txtModeAuto != null) txtModeAuto.color = manual ? ColTextInactive : ColTextActive;

        if (imgModeManual != null) imgModeManual.color = manual ? ColManActiveBg : ColInactiveBg;
        if (outModeManual != null) outModeManual.effectColor = manual ? ColManActiveBorder : ColInactiveBorder;
        if (txtModeManual != null) txtModeManual.color = manual ? ColTextActive : ColTextInactive;

        if (hmiController != null)
            hmiController.SetAutoModeActive(!manual);

        if (manual)
        {
            SyncFKFromCurrentRobot();
            SyncIKFromCurrentTCP();
            FindFirstObjectByType<PickConfirmationUI>()?.ForceHideCard();
        }

        RefreshWorkspaceHeader();
        RebuildSidebarLayout();

        if (publishToRos && _ros != null)
        {
            string cmd = manual ? "MODE:MANUAL" : "MODE:AUTO";
            _ros.Publish(commandTopic, new StringMsg { data = cmd });
            if (hmiController != null)
            {
                hmiController.ShowExternalFeedback(
                    manual ? "Chuyển sang chế độ Thủ công" : "Chuyển sang chế độ Tự động",
                    manual ? DigitalTwinHMI.FeedbackTone.Warning : DigitalTwinHMI.FeedbackTone.Success);
            }
        }
    }

    public void SetSubTab(bool ikTab)
    {
        ApplySubTabUI(ikTab);
        if (ikTab) SyncIKFromCurrentTCP();
        else SyncFKFromCurrentRobot();
    }

    private void ApplySubTabUI(bool ikTab)
    {
        _isIkTab = ikTab;

        if (fkPanel != null) fkPanel.SetActive(!ikTab);
        if (ikPanel != null) ikPanel.SetActive(ikTab);

        if (imgTabFK != null) imgTabFK.color = ikTab ? ColInactiveBg : ColTabActiveBg;
        if (outTabFK != null) outTabFK.effectColor = ikTab ? ColInactiveBorder : ColTabActiveBorder;
        if (txtTabFK != null) txtTabFK.color = ikTab ? ColTextInactive : ColTextActive;

        if (imgTabIK != null) imgTabIK.color = ikTab ? ColTabActiveBg : ColInactiveBg;
        if (outTabIK != null) outTabIK.effectColor = ikTab ? ColTabActiveBorder : ColInactiveBorder;
        if (txtTabIK != null) txtTabIK.color = ikTab ? ColTextActive : ColTextInactive;

        RefreshWorkspaceHeader();
        RebuildSidebarLayout();
    }

    private void RebuildSidebarLayout()
    {
        if (workspaceBody == null || workspaceBody.transform.parent == null) return;
        RectTransform cardRt = workspaceBody.transform.parent as RectTransform;
        RectTransform sidebarRt = workspaceBody.transform.parent.parent as RectTransform;
        if (cardRt != null) LayoutRebuilder.ForceRebuildLayoutImmediate(cardRt);
        if (sidebarRt != null) LayoutRebuilder.ForceRebuildLayoutImmediate(sidebarRt);
    }

    public void SyncFKFromCurrentRobot()
    {
        for (int i = 0; i < _joints.Count; i++)
        {
            JointInfo j = _joints[i];
            if (j.body == null || j.ui == null || j.ui.slider == null) continue;

            float deg = j.body.jointPosition.dofCount > 0
                ? j.body.jointPosition[0] * Mathf.Rad2Deg
                : j.body.xDrive.target;

            float clamped = Mathf.Clamp(deg, j.ui.slider.minValue, j.ui.slider.maxValue);
            j.ui.slider.SetValueWithoutNotify(clamped);
            if (j.ui.valueInput != null)
                j.ui.valueInput.SetTextWithoutNotify(clamped.ToString("F1", CultureInfo.InvariantCulture));
        }
    }

    public void SendFKCommand()
    {
        if (!_isManualMode || _ros == null || _joints.Count == 0) return;

        string[] names = new string[_joints.Count];
        double[] positionsRad = new double[_joints.Count];

        for (int i = 0; i < _joints.Count; i++)
        {
            JointInfo j = _joints[i];
            names[i] = j.rosName;

            float deg = (j.ui != null && j.ui.slider != null) ? j.ui.slider.value : 0f;

            if (j.ui != null && j.ui.valueInput != null && j.ui.slider != null &&
                TryParseRaw(j.ui.valueInput.text, out float typedDeg))
            {
                deg = Mathf.Clamp(typedDeg, j.ui.slider.minValue, j.ui.slider.maxValue);
                j.ui.slider.SetValueWithoutNotify(deg);
                j.ui.valueInput.SetTextWithoutNotify(deg.ToString("F1", CultureInfo.InvariantCulture));
            }

            positionsRad[i] = deg * Mathf.Deg2Rad;
        }

        var msg = new JointStateMsg
        {
            header = new HeaderMsg { frame_id = ikFrameId },
            name = names,
            position = positionsRad,
            velocity = Array.Empty<double>(),
            effort = Array.Empty<double>()
        };

        _ros.Publish(manualFkTopic, msg);
        if (hmiController != null)
            hmiController.ShowExternalFeedback("Gửi lệnh di chuyển FK (7 khớp)", DigitalTwinHMI.FeedbackTone.Info);
    }

    public void SyncIKFromCurrentTCP()
    {
        if (toolLink == null || worldOrigin == null) return;

        Vector3 pU = worldOrigin.InverseTransformPoint(toolLink.position);
        float rx = pU.z * 1000f;
        float ry = -pU.x * 1000f;
        float rz = pU.y * 1000f;

        Quaternion qU = Quaternion.Inverse(worldOrigin.rotation) * toolLink.rotation;
        Vector3 rpy = QuaternionToRpyDeg(new Quaternion(-qU.z, qU.x, -qU.y, qU.w));

        if (inputX != null) inputX.text = rx.ToString("F1", CultureInfo.InvariantCulture);
        if (inputY != null) inputY.text = ry.ToString("F1", CultureInfo.InvariantCulture);
        if (inputZ != null) inputZ.text = rz.ToString("F1", CultureInfo.InvariantCulture);
        if (inputRoll != null) inputRoll.text = rpy.x.ToString("F1", CultureInfo.InvariantCulture);
        if (inputPitch != null) inputPitch.text = rpy.y.ToString("F1", CultureInfo.InvariantCulture);
        if (inputYaw != null) inputYaw.text = rpy.z.ToString("F1", CultureInfo.InvariantCulture);
    }

    public void SendIKCommand()
    {
        if (!_isManualMode || _ros == null) return;

        if (!TryParseField(inputX, out float xMm) ||
            !TryParseField(inputY, out float yMm) ||
            !TryParseField(inputZ, out float zMm) ||
            !TryParseField(inputRoll, out float rollDeg) ||
            !TryParseField(inputPitch, out float pitchDeg) ||
            !TryParseField(inputYaw, out float yawDeg))
        {
            if (hmiController != null)
                hmiController.ShowExternalFeedback("Tọa độ IK không hợp lệ", DigitalTwinHMI.FeedbackTone.Danger);
            return;
        }

        Quaternion qRos = RpyDegToRosQuaternion(rollDeg, pitchDeg, yawDeg);

        var msg = new PoseStampedMsg
        {
            header = new HeaderMsg { frame_id = ikFrameId },
            pose = new PoseMsg
            {
                position = new PointMsg(xMm * 0.001, yMm * 0.001, zMm * 0.001),
                orientation = new QuaternionMsg(qRos.x, qRos.y, qRos.z, qRos.w)
            }
        };

        _ros.Publish(manualIkTopic, msg);
        if (hmiController != null)
            hmiController.ShowExternalFeedback($"Di chuyển IK tới ({xMm:F0}, {yMm:F0}, {zMm:F0} mm)", DigitalTwinHMI.FeedbackTone.Info);
    }

    public void SendGripperCommand(bool open)
    {
        if (!_isManualMode || _ros == null) return;
        string cmd = open ? "GRIPPER:OPEN" : "GRIPPER:CLOSE";
        _ros.Publish(commandTopic, new StringMsg { data = cmd });
        if (hmiController != null)
        {
            hmiController.ShowExternalFeedback(
                open ? "Đã gửi lệnh mở tay kẹp" : "Đã gửi lệnh đóng tay kẹp",
                open ? DigitalTwinHMI.FeedbackTone.Teal : DigitalTwinHMI.FeedbackTone.Warning);
        }
    }

    private static bool TryParseField(InputField field, out float value)
    {
        value = 0f;
        return field != null && TryParseRaw(field.text, out value);
    }

    private static bool TryParseRaw(string raw, out float value)
    {
        value = 0f;
        if (string.IsNullOrWhiteSpace(raw)) return false;
        string normalized = raw.Trim().Replace(',', '.');
        return float.TryParse(normalized, NumberStyles.Float, CultureInfo.InvariantCulture, out value);
    }

    private static Quaternion RpyDegToRosQuaternion(float rollDeg, float pitchDeg, float yawDeg)
    {
        float r = rollDeg * Mathf.Deg2Rad * 0.5f;
        float p = pitchDeg * Mathf.Deg2Rad * 0.5f;
        float y = yawDeg * Mathf.Deg2Rad * 0.5f;

        float cr = Mathf.Cos(r), sr = Mathf.Sin(r);
        float cp = Mathf.Cos(p), sp = Mathf.Sin(p);
        float cy = Mathf.Cos(y), sy = Mathf.Sin(y);

        return new Quaternion(
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy);
    }

    private static Vector3 QuaternionToRpyDeg(Quaternion q)
    {
        float roll = Mathf.Atan2(2f * (q.w * q.x + q.y * q.z), 1f - 2f * (q.x * q.x + q.y * q.y)) * Mathf.Rad2Deg;
        float pitch = Mathf.Asin(Mathf.Clamp(2f * (q.w * q.y - q.z * q.x), -1f, 1f)) * Mathf.Rad2Deg;
        float yaw = Mathf.Atan2(2f * (q.w * q.z + q.x * q.y), 1f - 2f * (q.y * q.y + q.z * q.z)) * Mathf.Rad2Deg;
        return new Vector3(roll, pitch, yaw);
    }
}