using System;
using System.IO;
using System.Reflection;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.Events;
using UnityEngine.EventSystems;
using UnityEditor;
using UnityEditor.Events;

public static class DigitalTwinHMIBuilder
{
    // Bảng màu chuẩn Modern Industrial Dark (Đồng nhất toàn giao diện)
    private static readonly Color ColStudioBg      = Hex("#161C27", 255);
    private static readonly Color ColHeaderBg      = Hex("#0F172A", 244);
    private static readonly Color ColCardBg        = Hex("#0F172A", 236);
    private static readonly Color ColInnerDark     = Hex("#090E1A", 248);
    private static readonly Color ColControlBg     = Hex("#1E293B", 255);
    private static readonly Color ColTrackBg       = Hex("#334155", 255);
    private static readonly Color ColSlateBtn      = Hex("#283548", 255);
    private static readonly Color ColCardOutline   = Hex("#334155", 210);
    private static readonly Color ColBtnOutline    = Hex("#64748B", 190);
    private static readonly Color ColDivider       = Hex("#334155", 185);
    private static readonly Color ColShadow        = Hex("#020617", 160);

    private static readonly Color ColCyanBorder    = Hex("#38BDF8", 220);
    private static readonly Color ColGreenBorder   = Hex("#4ADE80", 220);
    private static readonly Color ColAmberBorder   = Hex("#FBBF24", 220);
    private static readonly Color ColBlueBorder    = Hex("#60A5FA", 220);
    private static readonly Color ColTealBorder    = Hex("#2DD4BF", 200);
    private static readonly Color ColRedBorder     = Hex("#FCA5A5", 230);

    private static readonly Color ColTextPrimary   = Hex("#F8FAFC", 255);
    private static readonly Color ColTextHeader    = Hex("#E2E8F0", 255);
    private static readonly Color ColTextData      = Hex("#F1F5F9", 255);
    private static readonly Color ColTextSub       = Hex("#CBD5E1", 255);
    private static readonly Color ColTextMuted     = Hex("#94A3B8", 255);

    private static readonly Color ColBlue          = Hex("#1D4ED8", 255);
    private static readonly Color ColSky           = Hex("#0284C7", 255);
    private static readonly Color ColDeepSky       = Hex("#0369A1", 255);
    private static readonly Color ColGreen         = Hex("#15803D", 255);
    private static readonly Color ColBarGreen      = Hex("#22C55E", 255);
    private static readonly Color ColTeal          = Hex("#0F766E", 255);
    private static readonly Color ColAmber         = Hex("#B45309", 255);
    private static readonly Color ColRed           = Hex("#DC2626", 255);
    private static readonly Color ColLedRed        = Hex("#EF4444", 255);
    private static readonly Color ColFsmCyan       = Hex("#38BDF8", 255);
    private static readonly Color ColWarnYellow    = Hex("#FBBF24", 255);

    private static Sprite _uiSprite;
    private static Sprite _knobSprite;
    private static Font _fontRegular;
    private static Font _fontSemiBold;
    private static Font _fontBold;
    private static Font _fontMono;

    private class BuiltRefs
    {
        // Vùng 1: Top_HeaderBar
        public Image imgStatusDot;
        public Text txtConnection;
        public Image badgeClearanceBg;
        public Outline outClearanceBg;
        public Text txtClearance;
        public Button btnClearTrail;
        public Button btnModeAuto;
        public Image imgModeAuto;
        public Outline outModeAuto;
        public Text txtModeAuto;
        public Button btnModeManual;
        public Image imgModeManual;
        public Outline outModeManual;
        public Text txtModeManual;
        public Button btnSwitchCamera;
        public Text txtSwitchCamera;
        public Button btnResetView;

        // Vùng 2: Left_ControlSidebar (Telemetry + Workspace)
        public GameObject telemetryBody;
        public Text txtTelemetryTitle;
        public Button btnCollapse;
        public Outline outCollapse;
        public Text txtCollapse;
        public Text txtFsmState;
        public Text txtTcpPos;
        public Text txtTcpRpy;
        public Text txtGripperVision;

        public GameObject workspaceBody;
        public Text txtWorkspaceTitle;
        public Button btnCollapseWorkspace;
        public Outline outCollapseWorkspace;
        public Text txtCollapseWorkspace;

        public GameObject panelJointMonitor;
        public Text[] jointNames = new Text[7];
        public Slider[] jointSliders = new Slider[7];
        public Image[] jointFills = new Image[7];
        public Text[] jointAngles = new Text[7];

        public GameObject panelManualControl;
        public Button btnTabFK;
        public Image imgTabFK;
        public Outline outTabFK;
        public Text txtTabFK;
        public Button btnTabIK;
        public Image imgTabIK;
        public Outline outTabIK;
        public Text txtTabIK;
        public GameObject fkPanel;
        public GameObject ikPanel;
        public Text[] fkNames = new Text[7];
        public Slider[] fkSliders = new Slider[7];
        public InputField[] fkInputs = new InputField[7];
        public Button btnSyncFK;
        public Button btnSendFK;
        public InputField inputX, inputY, inputZ, inputRoll, inputPitch, inputYaw;
        public Button btnSyncIK;
        public Button btnSendIK;
        public Button btnGripperOpen;
        public Button btnGripperClose;

        // Vùng 3: BottomLeft_HmiCommands (Cố định góc dưới-trái)
        public Button btnHome, btnStart, btnPause, btnReset, btnEStop;
        public Outline outCommandStatusBox;
        public Text txtCommandStatus;

        // Vùng 4: BottomRight_VideoDock
        public RawImage orbbecVideoFeed;
        public LayoutElement videoLayoutElement;
        public GameObject txtNoSignalObj;
        public Button btnChannel;
        public Image imgChannel;
        public Outline outChannel;
        public Text txtChannel;
        public Button btnZoom;
        public Text txtZoom;
        public Button btnHide;
        public Outline outHide;
        public Text txtHide;

        // Vùng 5: TopCenter_ConfirmCard
        public GameObject confirmCardPanel;
        public Text txtConfirmTitle;
        public Text txtTargetInfo;
        public Button btnConfirmPick;
        public Button btnRejectPick;
    }

    [MenuItem("Digital Twin/1. Tạo Giao Diện HMI (Zero-Overlap)")]
    public static void BuildFullHMI()
    {
        Canvas existing = UnityEngine.Object.FindFirstObjectByType<Canvas>();
        if (existing != null)
        {
            bool replace = EditorUtility.DisplayDialog(
                "Cập nhật giao diện Digital Twin HMI",
                $"Phát hiện '{existing.name}'. Bạn có muốn dựng lại giao diện và áp dụng đúng bộ font Inter_18pt / JetBrainsMono không?",
                "Thay thế & Cập nhật",
                "Hủy");
            if (!replace) return;
            Undo.DestroyObjectImmediate(existing.gameObject);
        }

        LoadResources();
        EnsureEventSystem();
        ApplyStudioCameraBackground();

        GameObject canvasGo = new GameObject("Canvas", typeof(RectTransform), typeof(Canvas), typeof(CanvasScaler), typeof(GraphicRaycaster));
        Undo.RegisterCreatedObjectUndo(canvasGo, "Create Digital Twin HMI Canvas");
        canvasGo.layer = LayerMask.NameToLayer("UI");

        Canvas canvas = canvasGo.GetComponent<Canvas>();
        canvas.renderMode = RenderMode.ScreenSpaceOverlay;

        CanvasScaler scaler = canvasGo.GetComponent<CanvasScaler>();
        scaler.uiScaleMode = CanvasScaler.ScaleMode.ScaleWithScreenSize;
        scaler.referenceResolution = new Vector2(1920f, 1080f);
        scaler.screenMatchMode = CanvasScaler.ScreenMatchMode.MatchWidthOrHeight;
        scaler.matchWidthOrHeight = 0.5f;

        BuiltRefs refs = new BuiltRefs();

        BuildZone1_TopHeaderBar(canvasGo.transform, refs);
        BuildZone2_LeftControlSidebar(canvasGo.transform, refs);
        BuildZone3_BottomLeftCommands(canvasGo.transform, refs);
        BuildZone4_BottomRightVideoDock(canvasGo.transform, refs);
        BuildZone5_TopCenterConfirmCard(canvasGo.transform, refs);

        Canvas.ForceUpdateCanvases();
        LayoutRebuilder.ForceRebuildLayoutImmediate(canvasGo.GetComponent<RectTransform>());

        AutoBindToScene(refs);

        Selection.activeGameObject = canvasGo;
        Debug.Log("[DigitalTwinHMIBuilder] Đã dựng xong giao diện đồng bộ hoàn chỉnh. Nhấn Ctrl + S để lưu Scene.");
    }

    private static void ApplyStudioCameraBackground()
    {
        foreach (Camera cam in UnityEngine.Object.FindObjectsByType<Camera>(FindObjectsSortMode.None))
        {
            if (cam.clearFlags == CameraClearFlags.SolidColor || cam.clearFlags == CameraClearFlags.Skybox)
            {
                cam.clearFlags = CameraClearFlags.SolidColor;
                cam.backgroundColor = ColStudioBg;
                EditorUtility.SetDirty(cam);
            }
        }
    }

    // =========================================================================
    // VÙNG 1: TOP HEADER BAR (Cao 58 px)
    // =========================================================================
    private static void BuildZone1_TopHeaderBar(Transform canvasTf, BuiltRefs r)
    {
        GameObject bar = CreateUIObject("Top_HeaderBar", canvasTf);
        RectTransform rt = bar.GetComponent<RectTransform>();
        rt.anchorMin = new Vector2(0f, 1f);
        rt.anchorMax = new Vector2(1f, 1f);
        rt.pivot = new Vector2(0.5f, 1f);
        rt.anchoredPosition = Vector2.zero;
        rt.sizeDelta = new Vector2(0f, 58f);

        bar.AddComponent<Image>().color = ColHeaderBg;

        HorizontalLayoutGroup hlg = bar.AddComponent<HorizontalLayoutGroup>();
        hlg.padding = new RectOffset(14, 14, 8, 8);
        hlg.spacing = 10f;
        hlg.childAlignment = TextAnchor.MiddleCenter;
        hlg.childControlWidth = true;
        hlg.childControlHeight = true;
        hlg.childForceExpandWidth = false;
        hlg.childForceExpandHeight = false;

        GameObject bottomLine = CreateUIObject("Header_BottomBorder", bar.transform);
        bottomLine.AddComponent<LayoutElement>().ignoreLayout = true;
        RectTransform lrt = bottomLine.GetComponent<RectTransform>();
        lrt.anchorMin = new Vector2(0f, 0f);
        lrt.anchorMax = new Vector2(1f, 0f);
        lrt.pivot = new Vector2(0.5f, 0f);
        lrt.anchoredPosition = Vector2.zero;
        lrt.sizeDelta = new Vector2(0f, 1f);
        bottomLine.AddComponent<Image>().color = ColDivider;

        // 1A. Pill_Connection (Trái — khóa flexW = 0)
        GameObject pill = CreatePanel("Pill_Connection", bar.transform, ColInnerDark, ColCardOutline, 1f);
        AddLayoutElement(pill, minW: 360f, prefW: 392f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);
        HorizontalLayoutGroup pillHlg = pill.AddComponent<HorizontalLayoutGroup>();
        pillHlg.padding = new RectOffset(14, 14, 0, 0);
        pillHlg.spacing = 10f;
        pillHlg.childAlignment = TextAnchor.MiddleLeft;
        pillHlg.childControlWidth = true;
        pillHlg.childControlHeight = true;
        pillHlg.childForceExpandWidth = false;
        pillHlg.childForceExpandHeight = false;

        GameObject dotGo = CreateUIObject("Img_StatusDot", pill.transform);
        r.imgStatusDot = dotGo.AddComponent<Image>();
        r.imgStatusDot.sprite = _knobSprite;
        r.imgStatusDot.preserveAspect = true;
        r.imgStatusDot.color = ColLedRed;
        AddLayoutElement(dotGo, minW: 12f, prefW: 12f, flexW: 0f, minH: 12f, prefH: 12f, flexH: 0f);

        r.txtConnection = CreateText("Txt_Connection", pill.transform,
            "<b>ROS 2</b> <color=#94A3B8>(Mô phỏng)</color> · <color=#F87171><b>Ngoại tuyến</b></color>",
            _fontSemiBold, 14, ColTextPrimary, TextAnchor.MiddleLeft, bestFit: true, minSize: 12, maxSize: 14);
        r.txtConnection.supportRichText = true;
        AddLayoutElement(r.txtConnection.gameObject, flexW: 1f, prefH: 30f, flexH: 0f);

        CreateSpacer("Spacer_Left", bar.transform, flexW: 1f);

        // 1B. Badge_Clearance & Btn_ClearTrail (Giữa)
        GameObject badge = CreatePanel("Badge_Clearance", bar.transform, ColInnerDark, ColCardOutline, 1.2f);
        r.badgeClearanceBg = badge.GetComponent<Image>();
        r.outClearanceBg = badge.GetComponent<Outline>();
        AddLayoutElement(badge, minW: 320f, prefW: 368f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);

        r.txtClearance = CreateText("Txt_Clearance", badge.transform, "Khoảng cách: Không có vật cản",
            _fontBold, 15, ColTextPrimary, TextAnchor.MiddleCenter, bestFit: true, minSize: 12, maxSize: 15);
        StretchFull(r.txtClearance.rectTransform, 14f, 14f, 0f, 0f);

        r.btnClearTrail = CreateRaisedButton("Btn_ClearTrail", bar.transform, "Xóa quỹ đạo", ColControlBg, ColBtnOutline,
            _fontSemiBold, 14, ColTextPrimary, out _, out _, out _);
        AddLayoutElement(r.btnClearTrail.gameObject, minW: 124f, prefW: 124f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);

        CreateSpacer("Spacer_Right", bar.transform, flexW: 1f);

        // 1C. Cụm nút nổi Tự động | Thủ công + Vạch ngăn + Góc nhìn: Camera | ↺
        r.btnModeAuto = CreateRaisedButton("Btn_ModeAuto", bar.transform, "Tự động", ColGreen, ColGreenBorder,
            _fontBold, 15, ColTextPrimary, out r.imgModeAuto, out r.outModeAuto, out r.txtModeAuto);
        AddLayoutElement(r.btnModeAuto.gameObject, minW: 112f, prefW: 112f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);

        r.btnModeManual = CreateRaisedButton("Btn_ModeManual", bar.transform, "Thủ công", ColControlBg, ColBtnOutline,
            _fontSemiBold, 15, ColTextSub, out r.imgModeManual, out r.outModeManual, out r.txtModeManual);
        AddLayoutElement(r.btnModeManual.gameObject, minW: 118f, prefW: 118f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);

        GameObject vDiv = CreateUIObject("Divider_Header", bar.transform);
        vDiv.AddComponent<Image>().color = ColDivider;
        AddLayoutElement(vDiv, minW: 1f, prefW: 1f, flexW: 0f, minH: 26f, prefH: 26f, flexH: 0f);

        r.btnSwitchCamera = CreateRaisedButton("Btn_SwitchCamera", bar.transform, "Góc nhìn: Camera", ColControlBg, ColCyanBorder,
            _fontSemiBold, 14, ColTextPrimary, out _, out _, out r.txtSwitchCamera);
        AddLayoutElement(r.btnSwitchCamera.gameObject, minW: 186f, prefW: 186f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);

        r.btnResetView = CreateRaisedButton("Btn_ResetView", bar.transform, "↺", ColControlBg, ColBtnOutline,
            _fontBold, 19, ColTextPrimary, out _, out _, out _);
        AddLayoutElement(r.btnResetView.gameObject, minW: 42f, prefW: 42f, flexW: 0f, minH: 42f, prefH: 42f, flexH: 0f);
    }

    // =========================================================================
    // VÙNG 2: LEFT CONTROL SIDEBAR (Telemetry + Workspace, neo Top-Left)
    // =========================================================================
    private static void BuildZone2_LeftControlSidebar(Transform canvasTf, BuiltRefs r)
    {
        GameObject sidebar = CreateUIObject("Left_ControlSidebar", canvasTf);
        RectTransform rt = sidebar.GetComponent<RectTransform>();
        rt.anchorMin = new Vector2(0f, 1f);
        rt.anchorMax = new Vector2(0f, 1f);
        rt.pivot = new Vector2(0f, 1f);
        rt.anchoredPosition = new Vector2(14f, -70f);
        rt.sizeDelta = new Vector2(436f, 680f);

        VerticalLayoutGroup vlg = sidebar.AddComponent<VerticalLayoutGroup>();
        vlg.spacing = 10f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        ContentSizeFitter csf = sidebar.AddComponent<ContentSizeFitter>();
        csf.horizontalFit = ContentSizeFitter.FitMode.Unconstrained;
        csf.verticalFit = ContentSizeFitter.FitMode.PreferredSize;

        BuildSidebarTier1_Telemetry(sidebar.transform, r);
        BuildSidebarTier2_Workspace(sidebar.transform, r);
    }

    private static void BuildSidebarTier1_Telemetry(Transform parent, BuiltRefs r)
    {
        GameObject card = CreatePanel("Card_TelemetryHeader", parent, ColCardBg, ColCardOutline, 1f);
        AddLayoutElement(card, flexH: 0f);

        VerticalLayoutGroup vlg = card.AddComponent<VerticalLayoutGroup>();
        vlg.padding = new RectOffset(16, 16, 12, 12);
        vlg.spacing = 8f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        GameObject headerRow = CreateUIObject("HeaderRow", card.transform);
        AddLayoutElement(headerRow, minH: 28f, prefH: 28f, flexH: 0f);
        HorizontalLayoutGroup hlg = headerRow.AddComponent<HorizontalLayoutGroup>();
        hlg.spacing = 8f;
        hlg.childAlignment = TextAnchor.MiddleLeft;
        hlg.childControlWidth = true;
        hlg.childControlHeight = true;
        hlg.childForceExpandWidth = false;
        hlg.childForceExpandHeight = false;

        r.txtTelemetryTitle = CreateText("Txt_Title", headerRow.transform, "Tổng quan hệ thống",
            _fontBold, 15, ColTextHeader, TextAnchor.MiddleLeft, bestFit: true, minSize: 13, maxSize: 15);
        AddLayoutElement(r.txtTelemetryTitle.gameObject, flexW: 1f, prefH: 26f, flexH: 0f);

        r.btnCollapse = CreateRaisedButton("Btn_Collapse", headerRow.transform, "Ẩn", ColControlBg, ColBtnOutline,
            _fontSemiBold, 13, ColTextSub, out _, out r.outCollapse, out r.txtCollapse);
        AddLayoutElement(r.btnCollapse.gameObject, minW: 54f, prefW: 54f, flexW: 0f, minH: 26f, prefH: 26f, flexH: 0f);

        r.telemetryBody = CreateUIObject("TelemetryBody", card.transform);
        AddLayoutElement(r.telemetryBody, flexH: 0f);
        VerticalLayoutGroup bodyVlg = r.telemetryBody.AddComponent<VerticalLayoutGroup>();
        bodyVlg.spacing = 6f;
        bodyVlg.childAlignment = TextAnchor.UpperLeft;
        bodyVlg.childControlWidth = true;
        bodyVlg.childControlHeight = true;
        bodyVlg.childForceExpandWidth = true;
        bodyVlg.childForceExpandHeight = false;

        GameObject fsmBox = CreatePanel("FsmStatusBox", r.telemetryBody.transform, ColInnerDark, ColCardOutline, 1f);
        AddLayoutElement(fsmBox, minH: 34f, prefH: 34f, flexH: 0f);
        r.txtFsmState = CreateText("Txt_FsmState", fsmBox.transform, "Trạng thái: Sẵn sàng",
            _fontBold, 16, ColFsmCyan, TextAnchor.MiddleLeft, bestFit: true, minSize: 13, maxSize: 16);
        StretchFull(r.txtFsmState.rectTransform, 12f, 10f, 0f, 0f);

        r.txtTcpPos = CreateText("Txt_TcpPos", r.telemetryBody.transform, "TCP (mm):   0.0  |    0.0  |    0.0",
            _fontMono, 15, ColTextData, TextAnchor.MiddleLeft);
        r.txtTcpPos.horizontalOverflow = HorizontalWrapMode.Overflow;
        AddLayoutElement(r.txtTcpPos.gameObject, minH: 24f, prefH: 24f, flexH: 0f);

        r.txtTcpRpy = CreateText("Txt_TcpRpy", r.telemetryBody.transform, "RPY (°) :   0.0  |    0.0  |    0.0",
            _fontMono, 15, ColTextSub, TextAnchor.MiddleLeft);
        r.txtTcpRpy.horizontalOverflow = HorizontalWrapMode.Overflow;
        AddLayoutElement(r.txtTcpRpy.gameObject, minH: 24f, prefH: 24f, flexH: 0f);

        CreateHorizontalDivider("Divider_Tele", r.telemetryBody.transform);

        r.txtGripperVision = CreateText("Txt_GripperVision", r.telemetryBody.transform, "Tay kẹp: Đang mở · Thị giác: Chờ mục tiêu",
            _fontSemiBold, 14, ColTextSub, TextAnchor.MiddleLeft, bestFit: true, minSize: 12, maxSize: 14);
        AddLayoutElement(r.txtGripperVision.gameObject, minH: 24f, prefH: 24f, flexH: 0f);
    }

    private static void BuildSidebarTier2_Workspace(Transform parent, BuiltRefs r)
    {
        GameObject card = CreatePanel("Card_ModeWorkspace", parent, ColCardBg, ColCardOutline, 1f);
        AddLayoutElement(card, flexH: 0f);

        VerticalLayoutGroup vlg = card.AddComponent<VerticalLayoutGroup>();
        vlg.padding = new RectOffset(16, 16, 12, 14);
        vlg.spacing = 10f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        GameObject wsHeader = CreateUIObject("WorkspaceHeaderRow", card.transform);
        AddLayoutElement(wsHeader, minH: 28f, prefH: 28f, flexH: 0f);
        HorizontalLayoutGroup wsHlg = wsHeader.AddComponent<HorizontalLayoutGroup>();
        wsHlg.spacing = 8f;
        wsHlg.childAlignment = TextAnchor.MiddleLeft;
        wsHlg.childControlWidth = true;
        wsHlg.childControlHeight = true;
        wsHlg.childForceExpandWidth = false;
        wsHlg.childForceExpandHeight = false;

        r.txtWorkspaceTitle = CreateText("Txt_WorkspaceTitle", wsHeader.transform, "Góc khớp hiện tại (J1–J7)",
            _fontBold, 15, ColTextHeader, TextAnchor.MiddleLeft, bestFit: true, minSize: 13, maxSize: 15);
        AddLayoutElement(r.txtWorkspaceTitle.gameObject, flexW: 1f, prefH: 26f, flexH: 0f);

        r.btnCollapseWorkspace = CreateRaisedButton("Btn_CollapseWorkspace", wsHeader.transform, "Ẩn", ColControlBg, ColBtnOutline,
            _fontSemiBold, 13, ColTextSub, out _, out r.outCollapseWorkspace, out r.txtCollapseWorkspace);
        AddLayoutElement(r.btnCollapseWorkspace.gameObject, minW: 54f, prefW: 54f, flexW: 0f, minH: 26f, prefH: 26f, flexH: 0f);

        r.workspaceBody = CreateUIObject("WorkspaceBody", card.transform);
        AddLayoutElement(r.workspaceBody, flexH: 0f);
        VerticalLayoutGroup wbVlg = r.workspaceBody.AddComponent<VerticalLayoutGroup>();
        wbVlg.spacing = 10f;
        wbVlg.childAlignment = TextAnchor.UpperLeft;
        wbVlg.childControlWidth = true;
        wbVlg.childControlHeight = true;
        wbVlg.childForceExpandWidth = true;
        wbVlg.childForceExpandHeight = false;

        // --- A. PANEL GIÁM SÁT 7 KHỚP (Chế độ Tự động) ---
        r.panelJointMonitor = CreateUIObject("Panel_JointMonitor", r.workspaceBody.transform);
        AddLayoutElement(r.panelJointMonitor, flexH: 0f);
        VerticalLayoutGroup jmVlg = r.panelJointMonitor.AddComponent<VerticalLayoutGroup>();
        jmVlg.spacing = 10f;
        jmVlg.childAlignment = TextAnchor.UpperLeft;
        jmVlg.childControlWidth = true;
        jmVlg.childControlHeight = true;
        jmVlg.childForceExpandWidth = true;
        jmVlg.childForceExpandHeight = false;

        for (int i = 0; i < 7; i++)
        {
            GameObject row = CreateUIObject($"JointRow_{i + 1}", r.panelJointMonitor.transform);
            AddLayoutElement(row, minH: 30f, prefH: 30f, flexH: 0f);

            HorizontalLayoutGroup rowHlg = row.AddComponent<HorizontalLayoutGroup>();
            rowHlg.spacing = 10f;
            rowHlg.childAlignment = TextAnchor.MiddleLeft;
            rowHlg.childControlWidth = true;
            rowHlg.childControlHeight = false;
            rowHlg.childForceExpandWidth = false;
            rowHlg.childForceExpandHeight = false;

            Text jName = CreateText("Txt_Name", row.transform, $"J{i + 1}", _fontBold, 15, ColTextPrimary, TextAnchor.MiddleLeft);
            jName.rectTransform.sizeDelta = new Vector2(28f, 24f);
            AddLayoutElement(jName.gameObject, minW: 28f, prefW: 28f, flexW: 0f);

            Slider bar = CreateCustomSlider("Slider_Bar", row.transform, interactive: false, height: 10f,
                fillColor: ColBarGreen, minVal: 0f, maxVal: 1f, initVal: 0.5f, out Image fillImg);
            AddLayoutElement(bar.gameObject, minW: 160f, flexW: 1f, prefH: 10f, flexH: 0f);

            Text jAngle = CreateText("Txt_Angle", row.transform, "  0.0°", _fontMono, 15, ColTextData, TextAnchor.MiddleRight);
            jAngle.horizontalOverflow = HorizontalWrapMode.Overflow;
            jAngle.rectTransform.sizeDelta = new Vector2(68f, 24f);
            AddLayoutElement(jAngle.gameObject, minW: 68f, prefW: 68f, flexW: 0f);

            r.jointNames[i] = jName;
            r.jointSliders[i] = bar;
            r.jointFills[i] = fillImg;
            r.jointAngles[i] = jAngle;
        }

        // --- B. PANEL ĐIỀU KHIỂN THỦ CÔNG FK / IK (Chế độ Thủ công) ---
        r.panelManualControl = CreateUIObject("Panel_ManualControl", r.workspaceBody.transform);
        AddLayoutElement(r.panelManualControl, flexH: 0f);
        VerticalLayoutGroup mcVlg = r.panelManualControl.AddComponent<VerticalLayoutGroup>();
        mcVlg.spacing = 10f;
        mcVlg.childAlignment = TextAnchor.UpperLeft;
        mcVlg.childControlWidth = true;
        mcVlg.childControlHeight = true;
        mcVlg.childForceExpandWidth = true;
        mcVlg.childForceExpandHeight = false;

        GameObject subTabRow = CreateUIObject("SubTabRow", r.panelManualControl.transform);
        AddLayoutElement(subTabRow, minH: 40f, prefH: 40f, flexH: 0f);
        SetupExpandRow(subTabRow, 10f);

        r.btnTabFK = CreateRaisedButton("Btn_TabFK", subTabRow.transform, "Khớp (FK)", ColSky, ColCyanBorder,
            _fontBold, 15, ColTextPrimary, out r.imgTabFK, out r.outTabFK, out r.txtTabFK);
        r.btnTabIK = CreateRaisedButton("Btn_TabIK", subTabRow.transform, "Tọa độ (IK)", ColControlBg, ColBtnOutline,
            _fontSemiBold, 15, ColTextSub, out r.imgTabIK, out r.outTabIK, out r.txtTabIK);

        // Tab con 1: FK_Panel
        r.fkPanel = CreateUIObject("FK_Panel", r.panelManualControl.transform);
        AddLayoutElement(r.fkPanel, flexH: 0f);
        VerticalLayoutGroup fkVlg = r.fkPanel.AddComponent<VerticalLayoutGroup>();
        fkVlg.spacing = 8f;
        fkVlg.childAlignment = TextAnchor.UpperLeft;
        fkVlg.childControlWidth = true;
        fkVlg.childControlHeight = true;
        fkVlg.childForceExpandWidth = true;
        fkVlg.childForceExpandHeight = false;

        for (int i = 0; i < 7; i++)
        {
            GameObject row = CreateUIObject($"FKRow_{i + 1}", r.fkPanel.transform);
            AddLayoutElement(row, minH: 30f, prefH: 30f, flexH: 0f);

            HorizontalLayoutGroup rowHlg = row.AddComponent<HorizontalLayoutGroup>();
            rowHlg.spacing = 8f;
            rowHlg.childAlignment = TextAnchor.MiddleLeft;
            rowHlg.childControlWidth = true;
            rowHlg.childControlHeight = false;
            rowHlg.childForceExpandWidth = false;
            rowHlg.childForceExpandHeight = false;

            Text fName = CreateText("Txt_FKName", row.transform, $"J{i + 1}", _fontBold, 15, ColTextPrimary, TextAnchor.MiddleLeft);
            fName.rectTransform.sizeDelta = new Vector2(28f, 24f);
            AddLayoutElement(fName.gameObject, minW: 28f, prefW: 28f, flexW: 0f);

            Slider fSlider = CreateCustomSlider("Slider_FK", row.transform, interactive: true, height: 22f,
                fillColor: ColSky, minVal: -180f, maxVal: 180f, initVal: 0f, out _);
            AddLayoutElement(fSlider.gameObject, minW: 150f, flexW: 1f, prefH: 22f, flexH: 0f);

            InputField fInput = CreateCompactNumberInput(row.transform, "Input_FKVal", "0.0", 74f, 28f);

            Text degUnit = CreateText("Txt_Deg", row.transform, "°", _fontMono, 14, ColTextSub, TextAnchor.MiddleLeft);
            degUnit.rectTransform.sizeDelta = new Vector2(12f, 24f);
            AddLayoutElement(degUnit.gameObject, minW: 12f, prefW: 12f, flexW: 0f);

            r.fkNames[i] = fName;
            r.fkSliders[i] = fSlider;
            r.fkInputs[i] = fInput;
        }

        GameObject fkAct = CreateUIObject("FK_ActionRow", r.fkPanel.transform);
        AddLayoutElement(fkAct, minH: 40f, prefH: 40f, flexH: 0f);
        SetupExpandRow(fkAct, 10f);
        r.btnSyncFK = CreateRaisedButton("Btn_SyncFK", fkAct.transform, "Đồng bộ góc", ColSlateBtn, ColBtnOutline,
            _fontSemiBold, 14, ColTextPrimary, out _, out _, out _);
        r.btnSendFK = CreateRaisedButton("Btn_SendFK", fkAct.transform, "Di chuyển FK", ColBlue, ColBlueBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);

        // Tab con 2: IK_Panel
        r.ikPanel = CreateUIObject("IK_Panel", r.panelManualControl.transform);
        AddLayoutElement(r.ikPanel, flexH: 0f);
        VerticalLayoutGroup ikVlg = r.ikPanel.AddComponent<VerticalLayoutGroup>();
        ikVlg.spacing = 10f;
        ikVlg.childAlignment = TextAnchor.UpperLeft;
        ikVlg.childControlWidth = true;
        ikVlg.childControlHeight = true;
        ikVlg.childForceExpandWidth = true;
        ikVlg.childForceExpandHeight = false;

        Text ikHint = CreateText("Txt_IKHint", r.ikPanel.transform, "Hệ tọa độ World (mm / độ)",
            _fontRegular, 13, ColTextMuted, TextAnchor.MiddleLeft);
        AddLayoutElement(ikHint.gameObject, minH: 20f, prefH: 20f, flexH: 0f);

        GameObject posRow = CreateUIObject("IK_PosRow", r.ikPanel.transform);
        AddLayoutElement(posRow, minH: 62f, prefH: 62f, flexH: 0f);
        SetupExpandRow(posRow, 10f);
        r.inputX = CreateLabeledInput(posRow.transform, "Field_X", "X (mm)", "Input_X", "300.0");
        r.inputY = CreateLabeledInput(posRow.transform, "Field_Y", "Y (mm)", "Input_Y", "200.0");
        r.inputZ = CreateLabeledInput(posRow.transform, "Field_Z", "Z (mm)", "Input_Z", "250.0");

        GameObject rpyRow = CreateUIObject("IK_RpyRow", r.ikPanel.transform);
        AddLayoutElement(rpyRow, minH: 62f, prefH: 62f, flexH: 0f);
        SetupExpandRow(rpyRow, 10f);
        r.inputRoll  = CreateLabeledInput(rpyRow.transform, "Field_Roll",  "Roll (°)",  "Input_Roll",  "180.0");
        r.inputPitch = CreateLabeledInput(rpyRow.transform, "Field_Pitch", "Pitch (°)", "Input_Pitch", "0.0");
        r.inputYaw   = CreateLabeledInput(rpyRow.transform, "Field_Yaw",   "Yaw (°)",   "Input_Yaw",   "0.0");

        GameObject ikAct = CreateUIObject("IK_ActionRow", r.ikPanel.transform);
        AddLayoutElement(ikAct, minH: 40f, prefH: 40f, flexH: 0f);
        SetupExpandRow(ikAct, 10f);
        r.btnSyncIK = CreateRaisedButton("Btn_SyncIK", ikAct.transform, "Đồng bộ TCP", ColSlateBtn, ColBtnOutline,
            _fontSemiBold, 14, ColTextPrimary, out _, out _, out _);
        r.btnSendIK = CreateRaisedButton("Btn_SendIK", ikAct.transform, "Di chuyển IK", ColBlue, ColBlueBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);

        CreateHorizontalDivider("Divider_Manual", r.panelManualControl.transform);

        GameObject gripRow = CreateUIObject("GripperRow", r.panelManualControl.transform);
        AddLayoutElement(gripRow, minH: 40f, prefH: 40f, flexH: 0f);
        SetupExpandRow(gripRow, 10f);
        r.btnGripperOpen = CreateRaisedButton("Btn_GripperOpen", gripRow.transform, "Mở kẹp", ColTeal, ColTealBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);
        r.btnGripperClose = CreateRaisedButton("Btn_GripperClose", gripRow.transform, "Đóng kẹp", ColAmber, ColAmberBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);

        r.ikPanel.SetActive(false);
        r.panelManualControl.SetActive(false);
    }

    // =========================================================================
    // VÙNG 3: KHỐI 5 NÚT VẬN HÀNH CỐ ĐỊNH TẠI GÓC DƯỚI-TRÁI (436 × 206 px)
    // =========================================================================
    private static void BuildZone3_BottomLeftCommands(Transform canvasTf, BuiltRefs r)
    {
        GameObject card = CreatePanel("BottomLeft_HmiCommands", canvasTf, ColCardBg, ColCardOutline, 1f);
        RectTransform rt = card.GetComponent<RectTransform>();
        rt.anchorMin = new Vector2(0f, 0f);
        rt.anchorMax = new Vector2(0f, 0f);
        rt.pivot = new Vector2(0f, 0f);
        rt.anchoredPosition = new Vector2(14f, 14f);
        rt.sizeDelta = new Vector2(436f, 206f);

        VerticalLayoutGroup vlg = card.AddComponent<VerticalLayoutGroup>();
        vlg.padding = new RectOffset(14, 14, 12, 12);
        vlg.spacing = 10f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        Text cmdTitle = CreateText("Txt_CommandTitle", card.transform, "Điều khiển vận hành",
            _fontBold, 15, ColTextHeader, TextAnchor.MiddleLeft);
        AddLayoutElement(cmdTitle.gameObject, minH: 22f, prefH: 22f, flexH: 0f);

        // Hàng 1: 2 nút chu trình lớn (Chạy | Tạm dừng)
        GameObject cycleRow = CreateUIObject("CycleButtonsRow", card.transform);
        AddLayoutElement(cycleRow, minH: 44f, prefH: 44f, flexH: 0f);
        SetupExpandRow(cycleRow, 10f);

        r.btnStart = CreateRaisedButton("Btn_Start", cycleRow.transform, "Chạy", ColGreen, ColGreenBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);
        r.btnPause = CreateRaisedButton("Btn_Pause", cycleRow.transform, "Tạm dừng", ColAmber, ColAmberBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);

        // Hàng 2: 3 nút hệ thống & khẩn cấp (Home | Đặt lại | E-STOP)
        GameObject sysRow = CreateUIObject("SystemButtonsRow", card.transform);
        AddLayoutElement(sysRow, minH: 46f, prefH: 46f, flexH: 0f);
        HorizontalLayoutGroup sysHlg = sysRow.AddComponent<HorizontalLayoutGroup>();
        sysHlg.spacing = 10f;
        sysHlg.childAlignment = TextAnchor.MiddleCenter;
        sysHlg.childControlWidth = true;
        sysHlg.childControlHeight = true;
        sysHlg.childForceExpandWidth = false;
        sysHlg.childForceExpandHeight = true;

        r.btnHome = CreateRaisedButton("Btn_Home", sysRow.transform, "Home", ColBlue, ColBlueBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);
        AddLayoutElement(r.btnHome.gameObject, flexW: 1f);

        r.btnReset = CreateRaisedButton("Btn_Reset", sysRow.transform, "Đặt lại", ColSlateBtn, ColBtnOutline,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);
        AddLayoutElement(r.btnReset.gameObject, flexW: 1f);

        r.btnEStop = CreateRaisedButton("Btn_EStop", sysRow.transform, "E-STOP", ColRed, ColRedBorder,
            _fontBold, 16, ColTextPrimary, out _, out _, out _);
        AddLayoutElement(r.btnEStop.gameObject, flexW: 1.45f);

        // Hộp nhật ký lệnh lớn (38 px, cỡ chữ SemiBold 15 px, đổi màu theo nút bấm)
        GameObject logBox = CreatePanel("CommandStatusBox", card.transform, ColInnerDark, ColCardOutline, 1.2f);
        r.outCommandStatusBox = logBox.GetComponent<Outline>();
        AddLayoutElement(logBox, minH: 38f, prefH: 38f, flexH: 0f);
        r.txtCommandStatus = CreateText("Txt_CommandStatus", logBox.transform, "Hệ thống sẵn sàng",
            _fontSemiBold, 15, ColTextSub, TextAnchor.MiddleLeft, bestFit: true, minSize: 13, maxSize: 15);
        StretchFull(r.txtCommandStatus.rectTransform, 12f, 12f, 0f, 0f);
    }

    // =========================================================================
    // VÙNG 4: BOTTOM-RIGHT VIDEO DOCK
    // =========================================================================
    private static void BuildZone4_BottomRightVideoDock(Transform canvasTf, BuiltRefs r)
    {
        GameObject dock = CreatePanel("BottomRight_VideoDock", canvasTf, ColCardBg, ColCardOutline, 1f);
        RectTransform rt = dock.GetComponent<RectTransform>();
        rt.anchorMin = new Vector2(1f, 0f);
        rt.anchorMax = new Vector2(1f, 0f);
        rt.pivot = new Vector2(1f, 0f);
        rt.anchoredPosition = new Vector2(-14f, 14f);

        VerticalLayoutGroup vlg = dock.AddComponent<VerticalLayoutGroup>();
        vlg.padding = new RectOffset(10, 10, 10, 10);
        vlg.spacing = 8f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = false;
        vlg.childForceExpandHeight = false;

        ContentSizeFitter csf = dock.AddComponent<ContentSizeFitter>();
        csf.horizontalFit = ContentSizeFitter.FitMode.PreferredSize;
        csf.verticalFit = ContentSizeFitter.FitMode.PreferredSize;

        GameObject toolbar = CreateUIObject("PiP_Toolbar", dock.transform);
        AddLayoutElement(toolbar, prefW: 384f, minH: 36f, prefH: 36f, flexH: 0f);
        SetupExpandRow(toolbar, 8f);

        r.btnChannel = CreateRaisedButton("Btn_Channel", toolbar.transform, "Ảnh gốc", ColDeepSky, ColCyanBorder,
            _fontSemiBold, 14, ColTextPrimary, out r.imgChannel, out r.outChannel, out r.txtChannel);
        r.btnZoom = CreateRaisedButton("Btn_Zoom", toolbar.transform, "Phóng to", ColControlBg, ColBtnOutline,
            _fontSemiBold, 14, ColTextPrimary, out _, out _, out r.txtZoom);
        r.btnHide = CreateRaisedButton("Btn_Hide", toolbar.transform, "Ẩn", ColSlateBtn, ColBtnOutline,
            _fontSemiBold, 14, ColTextSub, out _, out r.outHide, out r.txtHide);

        GameObject feedGo = CreateUIObject("OrbbecVideoFeed", dock.transform);
        r.orbbecVideoFeed = feedGo.AddComponent<RawImage>();
        r.orbbecVideoFeed.color = ColInnerDark;
        Outline feedOl = feedGo.AddComponent<Outline>();
        feedOl.effectColor = ColCardOutline;
        feedOl.effectDistance = new Vector2(1f, -1f);
        r.videoLayoutElement = AddLayoutElement(feedGo, prefW: 384f, prefH: 288f, flexH: 0f);

        Text noSig = CreateText("Txt_NoSignal", feedGo.transform, "Đang chờ tín hiệu camera...",
            _fontRegular, 14, ColTextMuted, TextAnchor.MiddleCenter);
        StretchFull(noSig.rectTransform, 12f, 12f, 0f, 0f);
        r.txtNoSignalObj = noSig.gameObject;
    }

    // =========================================================================
    // VÙNG 5: TOP-CENTER CONFIRM CARD (Ẩn mặc định khi Play)
    // =========================================================================
    private static void BuildZone5_TopCenterConfirmCard(Transform canvasTf, BuiltRefs r)
    {
        GameObject card = CreatePanel("TopCenter_ConfirmCard", canvasTf, Hex("#0F172A", 248), ColAmberBorder, 2f);
        RectTransform rt = card.GetComponent<RectTransform>();
        rt.anchorMin = new Vector2(0.5f, 1f);
        rt.anchorMax = new Vector2(0.5f, 1f);
        rt.pivot = new Vector2(0.5f, 1f);
        rt.anchoredPosition = new Vector2(0f, -70f);
        rt.sizeDelta = new Vector2(560f, 140f);

        VerticalLayoutGroup vlg = card.AddComponent<VerticalLayoutGroup>();
        vlg.padding = new RectOffset(18, 18, 14, 14);
        vlg.spacing = 8f;
        vlg.childAlignment = TextAnchor.UpperCenter;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        r.txtConfirmTitle = CreateText("Txt_ConfirmTitle", card.transform, "Đã phát hiện vật gắp — Chờ xác nhận",
            _fontBold, 16, ColWarnYellow, TextAnchor.MiddleCenter);
        AddLayoutElement(r.txtConfirmTitle.gameObject, minH: 24f, prefH: 24f, flexH: 0f);

        r.txtTargetInfo = CreateText("Txt_TargetInfo", card.transform, "Khối 28×28×92 mm · XYZ: 320, 145, 46 mm · Yaw: 15.0°",
            _fontMono, 15, ColTextPrimary, TextAnchor.MiddleCenter, bestFit: true, minSize: 12, maxSize: 15);
        AddLayoutElement(r.txtTargetInfo.gameObject, minH: 26f, prefH: 26f, flexH: 0f);

        GameObject btnRow = CreateUIObject("ConfirmBtnRow", card.transform);
        AddLayoutElement(btnRow, minH: 42f, prefH: 42f, flexH: 0f);
        SetupExpandRow(btnRow, 12f);

        r.btnConfirmPick = CreateRaisedButton("Btn_ConfirmPick", btnRow.transform, "Xác nhận gắp", ColGreen, ColGreenBorder,
            _fontBold, 15, ColTextPrimary, out _, out _, out _);
        r.btnRejectPick = CreateRaisedButton("Btn_RejectPick", btnRow.transform, "Bỏ qua / Quét lại", ColSlateBtn, ColBtnOutline,
            _fontSemiBold, 15, ColTextPrimary, out _, out _, out _);

        r.confirmCardPanel = card;
    }

    // =========================================================================
    // TỰ ĐỘNG ÁNH XẠ INSPECTOR CHO ROSMANAGER & MAIN CAMERA
    // =========================================================================
    private static void AutoBindToScene(BuiltRefs r)
    {
        GameObject rosManager = GameObject.Find("ROSManager");
        if (rosManager == null)
        {
            Debug.LogWarning("[DigitalTwinHMIBuilder] Không tìm thấy 'ROSManager' để tự ánh xạ.");
            return;
        }

        int boundCount = 0;

        if (TryGetSO(rosManager, "RosStatusBadge", out SerializedObject soBadge))
        {
            SetObj(soBadge, "statusDot", r.imgStatusDot);
            SetObj(soBadge, "connectionText", r.txtConnection);
            soBadge.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "DigitalTwinHMI", out SerializedObject soHmi))
        {
            SetObj(soHmi, "btnHome", r.btnHome);
            SetObj(soHmi, "btnStart", r.btnStart);
            SetObj(soHmi, "btnPause", r.btnPause);
            SetObj(soHmi, "btnReset", r.btnReset);
            SetObj(soHmi, "btnEStop", r.btnEStop);
            SetObj(soHmi, "statusBoxOutline", r.outCommandStatusBox);
            SetObj(soHmi, "statusText", r.txtCommandStatus);
            soHmi.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "TelemetryHUD", out SerializedObject soTele))
        {
            SetObj(soTele, "telemetryBody", r.telemetryBody);
            SetObj(soTele, "titleText", r.txtTelemetryTitle);
            SetObj(soTele, "collapseButton", r.btnCollapse);
            SetObj(soTele, "collapseButtonOutline", r.outCollapse);
            SetObj(soTele, "collapseButtonText", r.txtCollapse);
            SetObj(soTele, "fsmStateText", r.txtFsmState);
            SetObj(soTele, "tcpPosText", r.txtTcpPos);
            SetObj(soTele, "tcpRpyText", r.txtTcpRpy);
            SetObj(soTele, "gripperVisionText", r.txtGripperVision);

            SerializedProperty arr = soTele.FindProperty("jointBars");
            if (arr != null)
            {
                arr.arraySize = 7;
                for (int i = 0; i < 7; i++)
                {
                    SerializedProperty el = arr.GetArrayElementAtIndex(i);
                    SetRel(el, "nameText", r.jointNames[i]);
                    SetRel(el, "barSlider", r.jointSliders[i]);
                    SetRel(el, "fillImage", r.jointFills[i]);
                    SetRel(el, "angleText", r.jointAngles[i]);
                }
            }
            soTele.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "SafetyClearanceMonitor", out SerializedObject soSafe))
        {
            SetObj(soSafe, "badgeBackground", r.badgeClearanceBg);
            SetObj(soSafe, "badgeOutline", r.outClearanceBg);
            SetObj(soSafe, "clearanceText", r.txtClearance);
            soSafe.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "TrajectoryVisualizer", out SerializedObject soTraj))
        {
            SetObj(soTraj, "clearTrailButton", r.btnClearTrail);
            soTraj.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "RosCameraFeed", out SerializedObject soCam))
        {
            SetObj(soCam, "targetDisplay", r.orbbecVideoFeed);
            SetObj(soCam, "videoLayoutElement", r.videoLayoutElement);
            SetObj(soCam, "noSignalOverlay", r.txtNoSignalObj);
            SetObj(soCam, "channelButton", r.btnChannel);
            SetObj(soCam, "channelButtonImage", r.imgChannel);
            SetObj(soCam, "channelButtonOutline", r.outChannel);
            SetObj(soCam, "channelButtonText", r.txtChannel);
            SetObj(soCam, "zoomButton", r.btnZoom);
            SetObj(soCam, "zoomButtonText", r.txtZoom);
            SetObj(soCam, "hideButton", r.btnHide);
            SetObj(soCam, "hideButtonOutline", r.outHide);
            SetObj(soCam, "hideButtonText", r.txtHide);
            soCam.ApplyModifiedProperties();
            boundCount++;
        }

        Component camSwitcher = rosManager.GetComponent("CameraSwitcher");
        if (camSwitcher != null)
        {
            SerializedObject soSw = new SerializedObject(camSwitcher);
            SetObj(soSw, "buttonLabel", r.txtSwitchCamera);
            soSw.ApplyModifiedProperties();
            BindPersistentVoidClick(r.btnSwitchCamera, camSwitcher, "ToggleCamera");
            boundCount++;
        }

        if (TryGetSO(rosManager, "RobotModeManualController", out SerializedObject soMan))
        {
            SetObj(soMan, "btnModeAuto", r.btnModeAuto);
            SetObj(soMan, "imgModeAuto", r.imgModeAuto);
            SetObj(soMan, "outModeAuto", r.outModeAuto);
            SetObj(soMan, "txtModeAuto", r.txtModeAuto);
            SetObj(soMan, "btnModeManual", r.btnModeManual);
            SetObj(soMan, "imgModeManual", r.imgModeManual);
            SetObj(soMan, "outModeManual", r.outModeManual);
            SetObj(soMan, "txtModeManual", r.txtModeManual);
            SetObj(soMan, "workspaceBody", r.workspaceBody);
            SetObj(soMan, "workspaceTitleText", r.txtWorkspaceTitle);
            SetObj(soMan, "btnCollapseWorkspace", r.btnCollapseWorkspace);
            SetObj(soMan, "outCollapseWorkspace", r.outCollapseWorkspace);
            SetObj(soMan, "txtCollapseWorkspace", r.txtCollapseWorkspace);
            SetObj(soMan, "jointMonitorPanel", r.panelJointMonitor);
            SetObj(soMan, "manualBody", r.panelManualControl);
            SetObj(soMan, "btnTabFK", r.btnTabFK);
            SetObj(soMan, "imgTabFK", r.imgTabFK);
            SetObj(soMan, "outTabFK", r.outTabFK);
            SetObj(soMan, "txtTabFK", r.txtTabFK);
            SetObj(soMan, "btnTabIK", r.btnTabIK);
            SetObj(soMan, "imgTabIK", r.imgTabIK);
            SetObj(soMan, "outTabIK", r.outTabIK);
            SetObj(soMan, "txtTabIK", r.txtTabIK);
            SetObj(soMan, "fkPanel", r.fkPanel);
            SetObj(soMan, "ikPanel", r.ikPanel);
            SetObj(soMan, "btnSyncFK", r.btnSyncFK);
            SetObj(soMan, "btnSendFK", r.btnSendFK);
            SetObj(soMan, "inputX", r.inputX);
            SetObj(soMan, "inputY", r.inputY);
            SetObj(soMan, "inputZ", r.inputZ);
            SetObj(soMan, "inputRoll", r.inputRoll);
            SetObj(soMan, "inputPitch", r.inputPitch);
            SetObj(soMan, "inputYaw", r.inputYaw);
            SetObj(soMan, "btnSyncIK", r.btnSyncIK);
            SetObj(soMan, "btnSendIK", r.btnSendIK);
            SetObj(soMan, "btnGripperOpen", r.btnGripperOpen);
            SetObj(soMan, "btnGripperClose", r.btnGripperClose);

            SerializedProperty fkArr = soMan.FindProperty("fkSliders");
            if (fkArr != null)
            {
                fkArr.arraySize = 7;
                for (int i = 0; i < 7; i++)
                {
                    SerializedProperty el = fkArr.GetArrayElementAtIndex(i);
                    SetRel(el, "nameText", r.fkNames[i]);
                    SetRel(el, "slider", r.fkSliders[i]);
                    SetRel(el, "valueInput", r.fkInputs[i]);
                }
            }
            soMan.ApplyModifiedProperties();
            boundCount++;
        }

        if (TryGetSO(rosManager, "PickConfirmationUI", out SerializedObject soConf))
        {
            SetObj(soConf, "confirmCardPanel", r.confirmCardPanel);
            SetObj(soConf, "titleText", r.txtConfirmTitle);
            SetObj(soConf, "targetInfoText", r.txtTargetInfo);
            SetObj(soConf, "btnConfirmPick", r.btnConfirmPick);
            SetObj(soConf, "btnRejectPick", r.btnRejectPick);
            soConf.ApplyModifiedProperties();
            boundCount++;
        }

        if (Camera.main != null)
        {
            Component orbit = Camera.main.GetComponent("OrbitCamera");
            if (orbit != null) BindPersistentVoidClick(r.btnResetView, orbit, "ResetView");
        }

        EditorUtility.SetDirty(rosManager);
        Debug.Log($"[DigitalTwinHMIBuilder] Đã tự động ánh xạ {boundCount} script UI trên ROSManager.");
    }

    // =========================================================================
    // CÁC HÀM TIỆN ÍCH NẠP TÀI NGUYÊN & DỰNG UI
    // =========================================================================
    private static void LoadResources()
    {
        _uiSprite = AssetDatabase.GetBuiltinExtraResource<Sprite>("UI/Skin/UISprite.psd");
        _knobSprite = AssetDatabase.GetBuiltinExtraResource<Sprite>("UI/Skin/Knob.psd");

        Font fallback = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");

        _fontRegular = FindProjectFont(fallback,
            "Inter_18pt-Regular", "Inter-Regular", "Inter_24pt-Regular", "Inter_28pt-Regular");

        _fontSemiBold = FindProjectFont(_fontRegular,
            "Inter_18pt-SemiBold", "Inter-SemiBold", "Inter_24pt-SemiBold", "Inter_28pt-SemiBold",
            "Inter_18pt-Medium", "Inter-Medium");

        _fontBold = FindProjectFont(_fontSemiBold,
            "Inter_18pt-Bold", "Inter-Bold", "Inter_24pt-Bold", "Inter_28pt-Bold");

        _fontMono = FindProjectFont(fallback,
            "JetBrainsMono-Medium", "JetBrainsMono-Regular", "JetBrainsMonoNL-Medium", "JetBrainsMonoNL-Regular", "JetBrainsMono");

        Debug.Log($"[DigitalTwinHMIBuilder] Font đã nạp — Regular: {_fontRegular.name} | SemiBold: {_fontSemiBold.name} | Bold: {_fontBold.name} | Mono: {_fontMono.name}");
    }

    private static Font FindProjectFont(Font fallback, params string[] keywords)
    {
        string[] guids = AssetDatabase.FindAssets("t:Font", new[] { "Assets" });
        if (guids == null || guids.Length == 0) return fallback;

        // Vòng 1: Ưu tiên khớp chính xác tên file (không tính đuôi .ttf/.otf)
        foreach (string kw in keywords)
        {
            foreach (string g in guids)
            {
                string path = AssetDatabase.GUIDToAssetPath(g);
                string fileName = Path.GetFileNameWithoutExtension(path);
                if (string.Equals(fileName, kw, StringComparison.OrdinalIgnoreCase))
                {
                    Font f = AssetDatabase.LoadAssetAtPath<Font>(path);
                    if (f != null) return f;
                }
            }
        }

        // Vòng 2: Khớp chứa từ khóa (loại trừ bản Italic để tránh nhận nhầm)
        foreach (string kw in keywords)
        {
            foreach (string g in guids)
            {
                string path = AssetDatabase.GUIDToAssetPath(g);
                string fileName = Path.GetFileNameWithoutExtension(path);
                if (fileName.IndexOf("Italic", StringComparison.OrdinalIgnoreCase) >= 0) continue;
                if (fileName.IndexOf(kw, StringComparison.OrdinalIgnoreCase) >= 0)
                {
                    Font f = AssetDatabase.LoadAssetAtPath<Font>(path);
                    if (f != null) return f;
                }
            }
        }

        return fallback;
    }

    private static void EnsureEventSystem()
    {
        if (UnityEngine.Object.FindFirstObjectByType<EventSystem>() != null) return;
        GameObject es = new GameObject("EventSystem", typeof(EventSystem));
        Undo.RegisterCreatedObjectUndo(es, "Create EventSystem");

        Type newInputModule = Type.GetType("UnityEngine.InputSystem.UI.InputSystemUIInputModule, Unity.InputSystem");
        if (newInputModule != null) es.AddComponent(newInputModule);
        else es.AddComponent<StandaloneInputModule>();
    }

    private static GameObject CreateUIObject(string name, Transform parent)
    {
        GameObject go = new GameObject(name, typeof(RectTransform));
        go.layer = LayerMask.NameToLayer("UI");
        go.transform.SetParent(parent, false);
        return go;
    }

    private static GameObject CreatePanel(string name, Transform parent, Color bgColor, Color outlineColor, float outlineDist)
    {
        GameObject go = CreateUIObject(name, parent);
        Image img = go.AddComponent<Image>();
        img.sprite = _uiSprite;
        img.type = Image.Type.Sliced;
        img.pixelsPerUnitMultiplier = 1.25f;
        img.color = bgColor;

        if (outlineColor.a > 0.01f)
        {
            Outline ol = go.AddComponent<Outline>();
            ol.effectColor = outlineColor;
            ol.effectDistance = new Vector2(outlineDist, -outlineDist);
        }
        return go;
    }

    private static Button CreateRaisedButton(
        string name, Transform parent, string label, Color bgColor, Color outlineColor,
        Font font, int fontSize, Color textColor,
        out Image bgImg, out Outline outlineComp, out Text labelText, bool bestFit = false)
    {
        GameObject go = CreateUIObject(name, parent);
        bgImg = go.AddComponent<Image>();
        bgImg.sprite = _uiSprite;
        bgImg.type = Image.Type.Sliced;
        bgImg.pixelsPerUnitMultiplier = 1.25f;
        bgImg.color = bgColor;

        outlineComp = go.AddComponent<Outline>();
        outlineComp.effectColor = outlineColor;
        outlineComp.effectDistance = new Vector2(1.2f, -1.2f);

        Shadow dropShadow = go.AddComponent<Shadow>();
        dropShadow.effectColor = ColShadow;
        dropShadow.effectDistance = new Vector2(0f, -2.5f);

        Button btn = go.AddComponent<Button>();
        btn.targetGraphic = bgImg;

        ColorBlock cb = btn.colors;
        cb.normalColor = Color.white;
        cb.highlightedColor = new Color(1.16f, 1.16f, 1.16f, 1f);
        cb.pressedColor = new Color(0.82f, 0.82f, 0.82f, 1f);
        cb.selectedColor = Color.white;
        cb.disabledColor = new Color(0.45f, 0.48f, 0.54f, 0.38f);
        cb.fadeDuration = 0.08f;
        btn.colors = cb;

        labelText = CreateText("Text", go.transform, label, font, fontSize, textColor,
            TextAnchor.MiddleCenter, bestFit: bestFit, minSize: 12, maxSize: fontSize);
        StretchFull(labelText.rectTransform, 6f, 6f, 0f, 0f);
        return btn;
    }

    private static Text CreateText(
        string name, Transform parent, string content, Font font, int fontSize, Color color,
        TextAnchor alignment, bool bestFit = false, int minSize = 11, int maxSize = 16)
    {
        GameObject go = CreateUIObject(name, parent);
        Text txt = go.AddComponent<Text>();
        txt.text = content;
        txt.font = font;
        txt.fontSize = fontSize;
        txt.color = color;
        txt.alignment = alignment;
        txt.resizeTextForBestFit = bestFit;
        txt.resizeTextMinSize = minSize;
        txt.resizeTextMaxSize = maxSize;
        txt.raycastTarget = false;
        return txt;
    }

    private static Slider CreateCustomSlider(
        string name, Transform parent, bool interactive, float height, Color fillColor,
        float minVal, float maxVal, float initVal, out Image fillImage)
    {
        GameObject go = CreateUIObject(name, parent);
        go.GetComponent<RectTransform>().sizeDelta = new Vector2(180f, height);

        Slider slider = go.AddComponent<Slider>();
        slider.interactable = interactive;
        slider.transition = interactive ? Selectable.Transition.ColorTint : Selectable.Transition.None;
        slider.direction = Slider.Direction.LeftToRight;
        slider.minValue = minVal;
        slider.maxValue = maxVal;

        const float trackHeight = 6f;
        const float handleDiameter = 14f;

        GameObject bgGo = CreateUIObject("Background", go.transform);
        RectTransform bgRt = bgGo.GetComponent<RectTransform>();
        if (interactive)
        {
            bgRt.anchorMin = new Vector2(0f, 0.5f);
            bgRt.anchorMax = new Vector2(1f, 0.5f);
            bgRt.pivot = new Vector2(0.5f, 0.5f);
            bgRt.sizeDelta = new Vector2(0f, trackHeight);
            bgRt.anchoredPosition = Vector2.zero;
        }
        else StretchFull(bgRt);

        Image bgImg = bgGo.AddComponent<Image>();
        bgImg.sprite = _uiSprite;
        bgImg.type = Image.Type.Sliced;
        bgImg.pixelsPerUnitMultiplier = 2.5f;
        bgImg.color = ColTrackBg;

        GameObject fillArea = CreateUIObject("Fill Area", go.transform);
        RectTransform faRt = fillArea.GetComponent<RectTransform>();
        if (interactive)
        {
            faRt.anchorMin = new Vector2(0f, 0.5f);
            faRt.anchorMax = new Vector2(1f, 0.5f);
            faRt.pivot = new Vector2(0.5f, 0.5f);
            faRt.sizeDelta = new Vector2(0f, trackHeight);
            faRt.anchoredPosition = Vector2.zero;
        }
        else StretchFull(faRt);

        GameObject fillGo = CreateUIObject("Fill", fillArea.transform);
        RectTransform fRt = fillGo.GetComponent<RectTransform>();
        fRt.anchorMin = Vector2.zero;
        fRt.anchorMax = new Vector2(0f, 1f);
        fRt.offsetMin = Vector2.zero;
        fRt.offsetMax = Vector2.zero;

        fillImage = fillGo.AddComponent<Image>();
        fillImage.sprite = _uiSprite;
        fillImage.type = Image.Type.Sliced;
        fillImage.pixelsPerUnitMultiplier = 2.5f;
        fillImage.color = fillColor;
        slider.fillRect = fRt;

        if (interactive)
        {
            GameObject handleArea = CreateUIObject("Handle Slide Area", go.transform);
            RectTransform haRt = handleArea.GetComponent<RectTransform>();
            haRt.anchorMin = new Vector2(0f, 0.5f);
            haRt.anchorMax = new Vector2(1f, 0.5f);
            haRt.pivot = new Vector2(0.5f, 0.5f);
            haRt.sizeDelta = new Vector2(-handleDiameter, handleDiameter);
            haRt.anchoredPosition = Vector2.zero;

            GameObject handleGo = CreateUIObject("Handle", handleArea.transform);
            RectTransform hRt = handleGo.GetComponent<RectTransform>();
            hRt.sizeDelta = new Vector2(handleDiameter, 0f);
            hRt.anchoredPosition = Vector2.zero;

            Image hImg = handleGo.AddComponent<Image>();
            hImg.sprite = _knobSprite;
            hImg.preserveAspect = true;
            hImg.color = ColTextPrimary;

            slider.handleRect = hRt;
            slider.targetGraphic = hImg;
        }

        slider.value = initVal;
        return slider;
    }

    private static InputField CreateCompactNumberInput(Transform parent, string inputName, string defaultVal, float width, float height)
    {
        GameObject inputGo = CreatePanel(inputName, parent, ColInnerDark, ColBtnOutline, 1f);
        inputGo.GetComponent<RectTransform>().sizeDelta = new Vector2(width, height);
        AddLayoutElement(inputGo, minW: width, prefW: width, flexW: 0f, minH: height, prefH: height, flexH: 0f);

        Text placeholder = CreateText("Placeholder", inputGo.transform, "0.0", _fontMono, 14, ColTextMuted, TextAnchor.MiddleRight);
        StretchFull(placeholder.rectTransform, 6f, 8f, 1f, 1f);

        Text valueText = CreateText("Text", inputGo.transform, defaultVal, _fontMono, 14, ColTextData, TextAnchor.MiddleRight);
        valueText.supportRichText = false;
        StretchFull(valueText.rectTransform, 6f, 8f, 1f, 1f);

        InputField field = inputGo.AddComponent<InputField>();
        field.targetGraphic = inputGo.GetComponent<Image>();
        field.textComponent = valueText;
        field.placeholder = placeholder;
        field.contentType = InputField.ContentType.DecimalNumber;
        field.selectionColor = new Color(0.01f, 0.52f, 0.78f, 0.45f);
        field.text = defaultVal;
        return field;
    }

    private static InputField CreateLabeledInput(Transform parent, string fieldName, string labelText, string inputName, string defaultVal)
    {
        GameObject col = CreateUIObject(fieldName, parent);
        VerticalLayoutGroup vlg = col.AddComponent<VerticalLayoutGroup>();
        vlg.spacing = 4f;
        vlg.childAlignment = TextAnchor.UpperLeft;
        vlg.childControlWidth = true;
        vlg.childControlHeight = true;
        vlg.childForceExpandWidth = true;
        vlg.childForceExpandHeight = false;

        Text lbl = CreateText("Label", col.transform, labelText, _fontSemiBold, 13, ColTextSub, TextAnchor.MiddleLeft);
        AddLayoutElement(lbl.gameObject, minH: 20f, prefH: 20f, flexH: 0f);

        GameObject inputGo = CreatePanel(inputName, col.transform, ColInnerDark, ColBtnOutline, 1f);
        AddLayoutElement(inputGo, minH: 38f, prefH: 38f, flexH: 0f);

        Text placeholder = CreateText("Placeholder", inputGo.transform, "0.0", _fontMono, 15, ColTextMuted, TextAnchor.MiddleCenter);
        StretchFull(placeholder.rectTransform, 6f, 6f, 2f, 2f);

        Text valueText = CreateText("Text", inputGo.transform, defaultVal, _fontMono, 15, ColTextPrimary, TextAnchor.MiddleCenter);
        valueText.supportRichText = false;
        StretchFull(valueText.rectTransform, 6f, 6f, 2f, 2f);

        InputField field = inputGo.AddComponent<InputField>();
        field.targetGraphic = inputGo.GetComponent<Image>();
        field.textComponent = valueText;
        field.placeholder = placeholder;
        field.contentType = InputField.ContentType.DecimalNumber;
        field.selectionColor = new Color(0.01f, 0.52f, 0.78f, 0.45f);
        field.text = defaultVal;
        return field;
    }

    private static void CreateHorizontalDivider(string name, Transform parent)
    {
        GameObject div = CreateUIObject(name, parent);
        div.AddComponent<Image>().color = ColDivider;
        AddLayoutElement(div, minH: 1f, prefH: 1f, flexH: 0f);
    }

    private static void CreateSpacer(string name, Transform parent, float flexW)
    {
        GameObject sp = CreateUIObject(name, parent);
        AddLayoutElement(sp, flexW: flexW);
    }

    private static void SetupExpandRow(GameObject go, float spacing)
    {
        HorizontalLayoutGroup hlg = go.AddComponent<HorizontalLayoutGroup>();
        hlg.spacing = spacing;
        hlg.childAlignment = TextAnchor.MiddleCenter;
        hlg.childControlWidth = true;
        hlg.childControlHeight = true;
        hlg.childForceExpandWidth = true;
        hlg.childForceExpandHeight = true;
    }

    private static LayoutElement AddLayoutElement(
        GameObject go,
        float minW = -1f, float prefW = -1f, float flexW = -1f,
        float minH = -1f, float prefH = -1f, float flexH = -1f)
    {
        LayoutElement le = go.AddComponent<LayoutElement>();
        if (minW >= 0f) le.minWidth = minW;
        if (prefW >= 0f) le.preferredWidth = prefW;
        if (flexW >= 0f) le.flexibleWidth = flexW;
        if (minH >= 0f) le.minHeight = minH;
        if (prefH >= 0f) le.preferredHeight = prefH;
        if (flexH >= 0f) le.flexibleHeight = flexH;
        return le;
    }

    private static void StretchFull(RectTransform rt, float left = 0f, float right = 0f, float top = 0f, float bottom = 0f)
    {
        rt.anchorMin = Vector2.zero;
        rt.anchorMax = Vector2.one;
        rt.pivot = new Vector2(0.5f, 0.5f);
        rt.offsetMin = new Vector2(left, bottom);
        rt.offsetMax = new Vector2(-right, -top);
    }

    private static bool TryGetSO(GameObject go, string componentName, out SerializedObject so)
    {
        Component c = go.GetComponent(componentName);
        if (c == null) { so = null; return false; }
        so = new SerializedObject(c);
        return true;
    }

    private static void SetObj(SerializedObject so, string propName, UnityEngine.Object val)
    {
        SerializedProperty p = so.FindProperty(propName);
        if (p != null) p.objectReferenceValue = val;
    }

    private static void SetRel(SerializedProperty parent, string relName, UnityEngine.Object val)
    {
        SerializedProperty p = parent.FindPropertyRelative(relName);
        if (p != null) p.objectReferenceValue = val;
    }

    private static void BindPersistentVoidClick(Button btn, Component target, string methodName)
    {
        if (btn == null || target == null) return;
        MethodInfo mi = target.GetType().GetMethod(methodName, BindingFlags.Instance | BindingFlags.Public);
        if (mi == null) return;
        UnityAction action = (UnityAction)Delegate.CreateDelegate(typeof(UnityAction), target, mi);
        UnityEventTools.AddVoidPersistentListener(btn.onClick, action);
    }

    private static Color Hex(string hex, byte alpha)
    {
        ColorUtility.TryParseHtmlString(hex, out Color c);
        c.a = alpha / 255f;
        return c;
    }
}