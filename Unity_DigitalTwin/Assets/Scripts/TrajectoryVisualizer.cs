using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using RosMessageTypes.Nav;

public class TrajectoryVisualizer : MonoBehaviour
{
    [Header("References")]
    [SerializeField] private Transform worldOrigin;
    [SerializeField] private Transform toolLink;
    [SerializeField] private Button clearTrailButton;

    [Header("Actual TCP Trail (Xanh lam)")]
    [SerializeField] private bool recordTrail = true;
    [SerializeField] private float minPointDistance = 0.003f;
    [SerializeField] private int maxTrailPoints = 600;
    [SerializeField] private float trailWidth = 0.0045f;

    [Header("Planned Cartesian Path (Xanh lá)")]
    [SerializeField] private string plannedPathTopic = "/planned_tcp_path";
    [SerializeField] private float plannedWidth = 0.006f;

    private readonly List<Vector3> _trailPoints = new List<Vector3>();
    private LineRenderer _trailLine, _plannedLine;
    private Material _trailMat, _plannedMat;

    void Start()
    {
        if (clearTrailButton != null) clearTrailButton.onClick.AddListener(ClearAllTrajectories);
        _trailMat = CreateUnlitMaterial(new Color(0.05f, 0.82f, 1.0f, 0.95f));
        _plannedMat = CreateUnlitMaterial(new Color(0.20f, 1.0f, 0.42f, 0.95f));
        _trailLine = CreateLine("TCP_ActualTrail", _trailMat, trailWidth);
        _plannedLine = CreateLine("TCP_PlannedPath", _plannedMat, plannedWidth);

        ROSConnection.GetOrCreateInstance().Subscribe<PathMsg>(plannedPathTopic, OnPlannedPathReceived);
    }

    void LateUpdate()
    {
        if (!recordTrail || toolLink == null) return;
        Vector3 pos = toolLink.position;
        if (_trailPoints.Count == 0 || Vector3.Distance(_trailPoints[_trailPoints.Count - 1], pos) >= minPointDistance)
        {
            _trailPoints.Add(pos);
            if (_trailPoints.Count > maxTrailPoints) _trailPoints.RemoveAt(0);
            _trailLine.positionCount = _trailPoints.Count;
            _trailLine.SetPositions(_trailPoints.ToArray());
        }
    }

    private void OnPlannedPathReceived(PathMsg msg)
    {
        if (msg?.poses == null || msg.poses.Length == 0) { _plannedLine.positionCount = 0; return; }
        Vector3[] pts = new Vector3[msg.poses.Length];
        for (int i = 0; i < msg.poses.Length; i++)
        {
            var p = msg.poses[i].pose.position;
            Vector3 localUnity = new Vector3<FLU>((float)p.x, (float)p.y, (float)p.z).toUnity;
            pts[i] = worldOrigin != null ? worldOrigin.TransformPoint(localUnity) : localUnity;
        }
        _plannedLine.positionCount = pts.Length;
        _plannedLine.SetPositions(pts);
    }

    public void ClearAllTrajectories()
    {
        _trailPoints.Clear();
        if (_trailLine != null) _trailLine.positionCount = 0;
        if (_plannedLine != null) _plannedLine.positionCount = 0;
    }

    private LineRenderer CreateLine(string name, Material mat, float width)
    {
        GameObject go = new GameObject(name);
        go.transform.SetParent(transform, false);
        LineRenderer lr = go.AddComponent<LineRenderer>();
        lr.useWorldSpace = true;
        lr.positionCount = 0;
        lr.startWidth = width;
        lr.endWidth = width;
        lr.numCornerVertices = 2;
        lr.numCapVertices = 2;
        lr.sharedMaterial = mat;
        return lr;
    }

    private static Material CreateUnlitMaterial(Color c)
    {
        Shader sh = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Sprites/Default");
        Material mat = new Material(sh) { color = c };
        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", c);
        return mat;
    }

    void OnDestroy()
    {
        if (_trailMat != null) Destroy(_trailMat);
        if (_plannedMat != null) Destroy(_plannedMat);
    }
}