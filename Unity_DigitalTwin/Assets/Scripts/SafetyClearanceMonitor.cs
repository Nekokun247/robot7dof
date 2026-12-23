using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;

public class SafetyClearanceMonitor : MonoBehaviour
{
    [Header("Robot & Scene References")]
    [SerializeField] private Transform robotRoot;
    [SerializeField] private Transform toolLink;
    [SerializeField] private PlanningSceneVisualizer sceneVisualizer;

    [Header("UI References")]
    [SerializeField] private Image badgeBackground;
    [SerializeField] private Outline badgeOutline;
    [SerializeField] private Text clearanceText;

    [Header("Safety Thresholds (mét)")]
    [SerializeField] private float armLinkRadius = 0.032f;
    [SerializeField] private float showLineDistance = 0.20f;
    [SerializeField] private float warningDistance = 0.08f;
    [SerializeField] private float dangerDistance = 0.04f;

    private readonly List<Transform> _armLinks = new List<Transform>();
    private LineRenderer _clearanceLine;
    private Material _lineMat;
    private Material _alertMat;
    private PlanningSceneVisualizer.TrackedSceneObject _lastAlertedObj;

    private static readonly Color ColIdleBg    = new Color(0.04f, 0.05f, 0.10f, 0.97f); // #090E1A
    private static readonly Color ColIdleOut   = new Color(0.20f, 0.25f, 0.33f, 0.82f); // #334155
    private static readonly Color ColSafeBg    = new Color(0.08f, 0.50f, 0.24f, 0.96f); // #15803D
    private static readonly Color ColSafeOut   = new Color(0.29f, 0.87f, 0.50f, 0.88f); // #4ADE80
    private static readonly Color ColWarnBg    = new Color(0.71f, 0.33f, 0.04f, 0.96f); // #B45309
    private static readonly Color ColWarnOut   = new Color(0.98f, 0.75f, 0.14f, 0.88f); // #FBBF24
    private static readonly Color ColDangerBg  = new Color(0.86f, 0.15f, 0.15f, 0.98f); // #DC2626
    private static readonly Color ColDangerOut = new Color(0.99f, 0.65f, 0.65f, 0.92f); // #FCA5A5

    void Start()
    {
        if (sceneVisualizer == null) sceneVisualizer = FindFirstObjectByType<PlanningSceneVisualizer>();
        CollectArmLinks();

        Shader sh = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Sprites/Default");
        _alertMat = new Material(sh);
        _lineMat = new Material(sh);

        GameObject lineObj = new GameObject("ClearanceDistanceLine");
        lineObj.transform.SetParent(transform, false);
        _clearanceLine = lineObj.AddComponent<LineRenderer>();
        _clearanceLine.positionCount = 2;
        _clearanceLine.useWorldSpace = true;
        _clearanceLine.startWidth = 0.005f;
        _clearanceLine.endWidth = 0.005f;
        _clearanceLine.sharedMaterial = _lineMat;
        _clearanceLine.enabled = false;
    }

    void Update()
    {
        if (sceneVisualizer == null || _armLinks.Count == 0) return;

        float minSurfaceDist = float.MaxValue;
        Vector3 bestArmPt = Vector3.zero;
        Vector3 bestObsPt = Vector3.zero;
        PlanningSceneVisualizer.TrackedSceneObject closestObs = null;

        foreach (var kvp in sceneVisualizer.TrackedObjects)
        {
            var obs = kvp.Value;
            if (!obs.isObstacle || obs.meshTransform == null) continue;

            for (int i = 0; i < _armLinks.Count; i++)
            {
                Transform curr = _armLinks[i];
                if (curr == null) continue;

                Evaluate(curr.position, obs, ref minSurfaceDist, ref bestArmPt, ref bestObsPt, ref closestObs);

                if (i > 0 && _armLinks[i - 1] != null)
                {
                    Vector3 prev = _armLinks[i - 1].position;
                    Evaluate(Vector3.Lerp(prev, curr.position, 0.35f), obs, ref minSurfaceDist, ref bestArmPt, ref bestObsPt, ref closestObs);
                    Evaluate(Vector3.Lerp(prev, curr.position, 0.70f), obs, ref minSurfaceDist, ref bestArmPt, ref bestObsPt, ref closestObs);
                }
            }
        }

        UpdateHighlight(closestObs, minSurfaceDist);
        UpdateVisuals(closestObs, minSurfaceDist, bestArmPt, bestObsPt);
    }

    private void CollectArmLinks()
    {
        _armLinks.Clear();
        if (robotRoot == null) return;

        foreach (var body in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (body.jointType == ArticulationJointType.FixedJoint) continue;
            string n = body.gameObject.name.ToLowerInvariant();
            if (n.Contains("cam") || n.Contains("world") || n.Contains("base")) continue;
            _armLinks.Add(body.transform);
        }

        if (toolLink != null && !_armLinks.Contains(toolLink))
            _armLinks.Add(toolLink);
    }

    private void Evaluate(
        Vector3 samplePos,
        PlanningSceneVisualizer.TrackedSceneObject obs,
        ref float minDist,
        ref Vector3 bestArmPt,
        ref Vector3 bestObsPt,
        ref PlanningSceneVisualizer.TrackedSceneObject closestObs)
    {
        Vector3 obsPt = ClosestPointOnPrimitive(samplePos, obs.meshTransform, obs.isCylinder);
        float d = Mathf.Max(0f, Vector3.Distance(samplePos, obsPt) - armLinkRadius);
        if (d < minDist)
        {
            minDist = d;
            bestArmPt = samplePos;
            bestObsPt = obsPt;
            closestObs = obs;
        }
    }

    private static Vector3 ClosestPointOnPrimitive(Vector3 worldPt, Transform meshTf, bool isCylinder)
    {
        Vector3 lp = meshTf.InverseTransformPoint(worldPt);
        if (isCylinder)
        {
            float y = Mathf.Clamp(lp.y, -1f, 1f);
            Vector2 xz = new Vector2(lp.x, lp.z);
            if (xz.magnitude > 0.5f) xz = xz.normalized * 0.5f;
            return meshTf.TransformPoint(new Vector3(xz.x, y, xz.y));
        }

        return meshTf.TransformPoint(new Vector3(
            Mathf.Clamp(lp.x, -0.5f, 0.5f),
            Mathf.Clamp(lp.y, -0.5f, 0.5f),
            Mathf.Clamp(lp.z, -0.5f, 0.5f)));
    }

    private void UpdateHighlight(PlanningSceneVisualizer.TrackedSceneObject closestObs, float minDist)
    {
        bool alert = closestObs != null && minDist < warningDistance;
        if (_lastAlertedObj != null && (_lastAlertedObj != closestObs || !alert))
        {
            if (_lastAlertedObj.meshRenderer != null && _lastAlertedObj.defaultMaterial != null)
                _lastAlertedObj.meshRenderer.sharedMaterial = _lastAlertedObj.defaultMaterial;
            _lastAlertedObj = null;
        }

        if (alert && closestObs.meshRenderer != null)
        {
            float pulse = 0.55f + 0.45f * Mathf.Sin(Time.time * 12f);
            Color flash = Color.Lerp(new Color(1f, 0.45f, 0.1f, 0.85f), new Color(1f, 0.08f, 0.08f, 0.95f), pulse);
            _alertMat.color = flash;
            if (_alertMat.HasProperty("_BaseColor")) _alertMat.SetColor("_BaseColor", flash);
            closestObs.meshRenderer.sharedMaterial = _alertMat;
            _lastAlertedObj = closestObs;
        }
    }

    private void UpdateVisuals(PlanningSceneVisualizer.TrackedSceneObject closestObs, float minDist, Vector3 armPt, Vector3 obsPt)
    {
        if (closestObs == null || minDist == float.MaxValue)
        {
            _clearanceLine.enabled = false;
            if (clearanceText != null) clearanceText.text = "Khoảng cách: Không có vật cản";
            if (badgeBackground != null) badgeBackground.color = ColIdleBg;
            if (badgeOutline != null) badgeOutline.effectColor = ColIdleOut;
            return;
        }

        bool danger = minDist < dangerDistance;
        bool warn = minDist < warningDistance;

        if (clearanceText != null)
        {
            string level = danger ? "Nguy hiểm" : (warn ? "Cảnh báo" : "An toàn");
            clearanceText.text = $"{level} · {minDist * 1000f:F0} mm ({closestObs.id})";
        }

        if (badgeBackground != null)
            badgeBackground.color = danger ? ColDangerBg : (warn ? ColWarnBg : ColSafeBg);
        if (badgeOutline != null)
            badgeOutline.effectColor = danger ? ColDangerOut : (warn ? ColWarnOut : ColSafeOut);

        if (minDist <= showLineDistance)
        {
            _clearanceLine.enabled = true;
            _clearanceLine.SetPosition(0, armPt);
            _clearanceLine.SetPosition(1, obsPt);
            Color lc = danger ? Color.red : (warn ? Color.yellow : Color.green);
            _lineMat.color = lc;
            if (_lineMat.HasProperty("_BaseColor")) _lineMat.SetColor("_BaseColor", lc);
        }
        else
        {
            _clearanceLine.enabled = false;
        }
    }

    void OnDestroy()
    {
        if (_lineMat != null) Destroy(_lineMat);
        if (_alertMat != null) Destroy(_alertMat);
    }
}