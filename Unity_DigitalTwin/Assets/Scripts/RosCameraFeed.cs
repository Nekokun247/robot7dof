using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class RosCameraFeed : MonoBehaviour
{
    [Header("Raw Camera Topic (Orbbec)")]
    [SerializeField] private bool useCompressed = false;
    [SerializeField] private string rawImageTopic = "/camera/color/image_raw";
    [SerializeField] private string compressedImageTopic = "/camera/color/image_raw/compressed";

    [Header("YOLO Overlay Topic")]
    [SerializeField] private string yoloRawTopic = "/yolo/debug_image";
    [SerializeField] private string yoloCompressedTopic = "/yolo/debug_image/compressed";

    [Header("UI References")]
    [SerializeField] private RawImage targetDisplay;
    [SerializeField] private LayoutElement videoLayoutElement;
    [SerializeField] private GameObject noSignalOverlay;
    [SerializeField] private Button channelButton;
    [SerializeField] private Image channelButtonImage;
    [SerializeField] private Outline channelButtonOutline;
    [SerializeField] private Text channelButtonText;
    [SerializeField] private Button zoomButton;
    [SerializeField] private Text zoomButtonText;
    [SerializeField] private Button hideButton;
    [SerializeField] private Outline hideButtonOutline;
    [SerializeField] private Text hideButtonText;

    [Header("PiP Sizes (Tỷ lệ 4:3)")]
    [SerializeField] private Vector2 normalSize = new Vector2(384f, 288f);
    [SerializeField] private Vector2 expandedSize = new Vector2(640f, 480f);

    private ROSConnection _ros;
    private Texture2D _texture;
    private byte[] _rgbBuffer;
    private string _activeTopic;
    private bool _isYoloMode;
    private bool _isExpanded;
    private bool _isHidden;

    private static readonly Color ColPipRawBg     = new Color(0.01f, 0.41f, 0.63f, 1f);    // #0369A1
    private static readonly Color ColPipRawOut    = new Color(0.22f, 0.74f, 0.97f, 0.86f); // #38BDF8
    private static readonly Color ColPipYoloBg    = new Color(0.06f, 0.46f, 0.43f, 1f);    // #0F766E
    private static readonly Color ColPipYoloOut   = new Color(0.18f, 0.83f, 0.75f, 0.86f); // #2DD4BF
    private static readonly Color ColHideIdleOut  = new Color(0.39f, 0.45f, 0.55f, 0.75f); // #64748B
    private static readonly Color ColHideIdleText = new Color(0.80f, 0.84f, 0.88f, 1f);    // #CBD5E1
    private static readonly Color ColHideOpenText = new Color(0.97f, 0.98f, 0.99f, 1f);    // #F8FAFC

    void Start()
    {
        if (targetDisplay == null)
        {
            Debug.LogError("[RosCameraFeed] Chưa gán Target Display!");
            return;
        }

        if (videoLayoutElement == null)
            videoLayoutElement = targetDisplay.GetComponent<LayoutElement>();

        if (channelButton != null) channelButton.onClick.AddListener(ToggleSourceChannel);
        if (zoomButton != null) zoomButton.onClick.AddListener(ToggleZoomSize);
        if (hideButton != null) hideButton.onClick.AddListener(ToggleHideFeed);

        _ros = ROSConnection.GetOrCreateInstance();
        ApplyPipLayout();
        ApplyHideButtonVisuals();
        SubscribeActiveTopic();
    }

    public void ToggleSourceChannel()
    {
        _isYoloMode = !_isYoloMode;
        SubscribeActiveTopic();
        if (channelButtonText != null) channelButtonText.text = _isYoloMode ? "Ảnh YOLO" : "Ảnh gốc";
        if (channelButtonImage != null) channelButtonImage.color = _isYoloMode ? ColPipYoloBg : ColPipRawBg;
        if (channelButtonOutline != null) channelButtonOutline.effectColor = _isYoloMode ? ColPipYoloOut : ColPipRawOut;
    }

    public void ToggleZoomSize()
    {
        if (_isHidden)
        {
            _isHidden = false;
            ApplyHideButtonVisuals();
        }

        _isExpanded = !_isExpanded;
        ApplyPipLayout();
        if (zoomButtonText != null) zoomButtonText.text = _isExpanded ? "Thu nhỏ" : "Phóng to";
    }

    public void ToggleHideFeed()
    {
        _isHidden = !_isHidden;
        ApplyPipLayout();
        ApplyHideButtonVisuals();
    }

    private void ApplyHideButtonVisuals()
    {
        if (hideButtonText != null)
        {
            hideButtonText.text = _isHidden ? "Hiện cam" : "Ẩn";
            hideButtonText.color = _isHidden ? ColHideOpenText : ColHideIdleText;
        }

        if (hideButtonOutline != null)
            hideButtonOutline.effectColor = _isHidden ? ColPipRawOut : ColHideIdleOut;
    }

    private void ApplyPipLayout()
    {
        targetDisplay.gameObject.SetActive(!_isHidden);
        Vector2 size = _isExpanded ? expandedSize : normalSize;

        if (videoLayoutElement != null)
        {
            videoLayoutElement.preferredWidth = size.x;
            videoLayoutElement.preferredHeight = size.y;
        }
        else
        {
            targetDisplay.rectTransform.sizeDelta = size;
        }
    }

    private void SubscribeActiveTopic()
    {
        if (_ros == null) return;

        if (!string.IsNullOrEmpty(_activeTopic))
            _ros.Unsubscribe(_activeTopic);

        _activeTopic = _isYoloMode
            ? (useCompressed ? yoloCompressedTopic : yoloRawTopic)
            : (useCompressed ? compressedImageTopic : rawImageTopic);

        if (useCompressed)
        {
            targetDisplay.uvRect = new Rect(0, 0, 1, 1);
            if (_texture == null) _texture = new Texture2D(2, 2, TextureFormat.RGB24, false);
            targetDisplay.texture = _texture;
            _ros.Subscribe<CompressedImageMsg>(_activeTopic, OnCompressedImageReceived);
        }
        else
        {
            targetDisplay.uvRect = new Rect(0, 1, 1, -1);
            _ros.Subscribe<ImageMsg>(_activeTopic, OnRawImageReceived);
        }
    }

    private void RevealVideoFeed()
    {
        if (targetDisplay.color != Color.white) targetDisplay.color = Color.white;
        if (noSignalOverlay != null && noSignalOverlay.activeSelf) noSignalOverlay.SetActive(false);
    }

    private void OnCompressedImageReceived(CompressedImageMsg msg)
    {
        if (msg.data == null || msg.data.Length == 0) return;
        RevealVideoFeed();
        _texture.LoadImage(msg.data);
    }

    private void OnRawImageReceived(ImageMsg msg)
    {
        if (msg.data == null || msg.data.Length == 0) return;

        int w = (int)msg.width;
        int h = (int)msg.height;
        if (w <= 0 || h <= 0) return;

        if (_texture == null || _texture.width != w || _texture.height != h)
        {
            _texture = new Texture2D(w, h, TextureFormat.RGB24, false);
            targetDisplay.texture = _texture;
        }

        string enc = msg.encoding.ToLowerInvariant();
        if (enc == "rgb8")
        {
            RevealVideoFeed();
            _texture.LoadRawTextureData(msg.data);
            _texture.Apply(false);
        }
        else if (enc == "bgr8")
        {
            RevealVideoFeed();
            int len = msg.data.Length;
            if (_rgbBuffer == null || _rgbBuffer.Length != len) _rgbBuffer = new byte[len];

            for (int i = 0; i + 2 < len; i += 3)
            {
                _rgbBuffer[i] = msg.data[i + 2];
                _rgbBuffer[i + 1] = msg.data[i + 1];
                _rgbBuffer[i + 2] = msg.data[i];
            }

            _texture.LoadRawTextureData(_rgbBuffer);
            _texture.Apply(false);
        }
    }

    void OnDestroy()
    {
        if (_texture != null) Destroy(_texture);
    }
}