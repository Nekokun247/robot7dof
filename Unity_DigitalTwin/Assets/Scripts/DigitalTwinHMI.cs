using System;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

public class DigitalTwinHMI : MonoBehaviour
{
    public enum FeedbackTone
    {
        Neutral,
        Info,
        Success,
        Warning,
        Danger,
        Teal
    }

    [Header("ROS 2 Publisher")]
    [SerializeField] private string commandTopic = "/hmi/command";

    [Header("UI Buttons")]
    [SerializeField] private Button btnHome;
    [SerializeField] private Button btnStart;
    [SerializeField] private Button btnPause;
    [SerializeField] private Button btnReset;
    [SerializeField] private Button btnEStop;

    [Header("Command Status Feedback")]
    [SerializeField] private Outline statusBoxOutline;
    [SerializeField] private Text statusText;

    private ROSConnection _ros;

    private static readonly Color TextNeutral   = new Color(0.89f, 0.91f, 0.94f, 1f);    // #E2E8F0
    private static readonly Color BorderNeutral = new Color(0.39f, 0.45f, 0.55f, 0.78f); // #64748B
    private static readonly Color TextInfo      = new Color(0.38f, 0.65f, 0.98f, 1f);    // #60A5FA
    private static readonly Color BorderInfo    = new Color(0.23f, 0.51f, 0.96f, 0.78f); // #3B82F6
    private static readonly Color TextSuccess   = new Color(0.29f, 0.87f, 0.50f, 1f);    // #4ADE80
    private static readonly Color BorderSuccess = new Color(0.13f, 0.77f, 0.37f, 0.78f); // #22C55E
    private static readonly Color TextWarning   = new Color(0.98f, 0.75f, 0.14f, 1f);    // #FBBF24
    private static readonly Color BorderWarning = new Color(0.96f, 0.62f, 0.04f, 0.78f); // #F59E0B
    private static readonly Color TextDanger    = new Color(0.97f, 0.44f, 0.44f, 1f);    // #F87171
    private static readonly Color BorderDanger  = new Color(0.94f, 0.27f, 0.27f, 0.88f); // #EF4444
    private static readonly Color TextTeal      = new Color(0.18f, 0.83f, 0.75f, 1f);    // #2DD4BF
    private static readonly Color BorderTeal    = new Color(0.08f, 0.72f, 0.65f, 0.78f); // #14B8A6

    void Start()
    {
        _ros = ROSConnection.GetOrCreateInstance();
        _ros.RegisterPublisher<StringMsg>(commandTopic);

        if (btnHome != null) btnHome.onClick.AddListener(() => SendCommand("HOME"));
        if (btnStart != null) btnStart.onClick.AddListener(() => SendCommand("START"));
        if (btnPause != null) btnPause.onClick.AddListener(() => SendCommand("PAUSE"));
        if (btnReset != null) btnReset.onClick.AddListener(() => SendCommand("RESET"));
        if (btnEStop != null) btnEStop.onClick.AddListener(() => SendCommand("ESTOP"));

        if (statusText != null)
        {
            statusText.text = "Hệ thống sẵn sàng";
            statusText.color = new Color(0.80f, 0.84f, 0.88f, 1f);
        }
    }

    public void SendCommand(string cmd)
    {
        if (_ros == null) return;

        _ros.Publish(commandTopic, new StringMsg { data = cmd });

        if (cmd == "ESTOP")
            FindFirstObjectByType<PickConfirmationUI>()?.ForceHideCard();

        ShowExternalFeedback(FormatCommand(cmd), GetCommandTone(cmd));
        Debug.Log($"[DigitalTwinHMI] Publish {commandTopic}: {cmd}");
    }

    public void SetAutoModeActive(bool isAuto)
    {
        SetButtonStateVisual(btnStart, isAuto);
        SetButtonStateVisual(btnPause, isAuto);
    }

    private static void SetButtonStateVisual(Button btn, bool enabled)
    {
        if (btn == null) return;
        btn.interactable = enabled;

        Text lbl = btn.GetComponentInChildren<Text>(true);
        if (lbl != null)
        {
            Color tc = lbl.color;
            tc.a = enabled ? 1f : 0.40f;
            lbl.color = tc;
        }

        Outline ol = btn.GetComponent<Outline>();
        if (ol != null)
        {
            Color oc = ol.effectColor;
            oc.a = enabled ? 0.86f : 0.22f;
            ol.effectColor = oc;
        }
    }

    public void ShowExternalFeedback(string message, FeedbackTone tone = FeedbackTone.Neutral)
    {
        if (statusText != null)
        {
            statusText.text = $"[{DateTime.Now:HH:mm:ss}] {message}";
            statusText.color = GetToneTextColor(tone);
        }

        if (statusBoxOutline != null)
            statusBoxOutline.effectColor = GetToneBorderColor(tone);
    }

    private static FeedbackTone GetCommandTone(string cmd)
    {
        return cmd switch
        {
            "HOME"  => FeedbackTone.Info,
            "START" => FeedbackTone.Success,
            "PAUSE" => FeedbackTone.Warning,
            "RESET" => FeedbackTone.Neutral,
            "ESTOP" => FeedbackTone.Danger,
            _       => FeedbackTone.Neutral
        };
    }

    private static Color GetToneTextColor(FeedbackTone tone)
    {
        return tone switch
        {
            FeedbackTone.Info    => TextInfo,
            FeedbackTone.Success => TextSuccess,
            FeedbackTone.Warning => TextWarning,
            FeedbackTone.Danger  => TextDanger,
            FeedbackTone.Teal    => TextTeal,
            _                    => TextNeutral
        };
    }

    private static Color GetToneBorderColor(FeedbackTone tone)
    {
        return tone switch
        {
            FeedbackTone.Info    => BorderInfo,
            FeedbackTone.Success => BorderSuccess,
            FeedbackTone.Warning => BorderWarning,
            FeedbackTone.Danger  => BorderDanger,
            FeedbackTone.Teal    => BorderTeal,
            _                    => BorderNeutral
        };
    }

    private static string FormatCommand(string cmd)
    {
        return cmd switch
        {
            "HOME"  => "Đang đưa robot về vị trí Home",
            "START" => "Bắt đầu chu trình gắp thả",
            "PAUSE" => "Đã gửi lệnh tạm dừng",
            "RESET" => "Đã đặt lại trạng thái hệ thống",
            "ESTOP" => "ĐÃ KÍCH HOẠT DỪNG KHẨN CẤP",
            _       => $"Đã gửi lệnh: {cmd}"
        };
    }
}