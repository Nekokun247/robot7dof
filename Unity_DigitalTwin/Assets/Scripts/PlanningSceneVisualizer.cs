using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using RosMessageTypes.Moveit;
using RosMessageTypes.Shape;
using RosMessageTypes.Geometry;

public class PlanningSceneVisualizer : MonoBehaviour
{
    public class TrackedSceneObject
    {
        public string id;
        public GameObject rootObj;
        public Transform meshTransform;
        public Renderer meshRenderer;
        public Material defaultMaterial;
        public bool isObstacle;
        public bool isCylinder;
    }

    [Header("ROS & Transform References")]
    [SerializeField] private string planningSceneTopic = "/monitored_planning_scene";
    [SerializeField] private Transform worldOrigin;
    [SerializeField] private Transform toolLinkTransform;

    [Header("Materials (URP/Lit)")]
    [SerializeField] private Material obstacleMaterial;
    [SerializeField] private Material graspObjectMaterial;
    [SerializeField] private Material trayMaterial;

    [Header("Coordinate Axes Gizmo (ROS FLU)")]
    [SerializeField] private bool showAxesOnTargetsAndTrays = true;
    [SerializeField] private bool showAxesOnObstacles = false;
    [SerializeField] private float axisLength = 0.06f;
    [SerializeField] private float axisThickness = 0.004f;

    private readonly Dictionary<string, TrackedSceneObject> _trackedObjects = new Dictionary<string, TrackedSceneObject>();
    private readonly HashSet<string> _ignoredCameraBoxes = new HashSet<string>
    {
        "cam_foot", "cam_column", "cam_brace", "cam_arm", "cam_body"
    };

    private Material _axisRedMat, _axisGreenMat, _axisBlueMat;
    public IReadOnlyDictionary<string, TrackedSceneObject> TrackedObjects => _trackedObjects;

    void Start()
    {
        _axisRedMat = CreateUnlitMaterial(new Color(0.95f, 0.20f, 0.20f));
        _axisGreenMat = CreateUnlitMaterial(new Color(0.20f, 0.90f, 0.25f));
        _axisBlueMat = CreateUnlitMaterial(new Color(0.20f, 0.55f, 1.00f));

        ROSConnection.GetOrCreateInstance().Subscribe<PlanningSceneMsg>(planningSceneTopic, OnPlanningSceneUpdate);
    }

    private void OnPlanningSceneUpdate(PlanningSceneMsg msg)
    {
        if (msg.world?.collision_objects != null)
        {
            foreach (var colObj in msg.world.collision_objects)
            {
                if (_ignoredCameraBoxes.Contains(colObj.id)) continue;
                ProcessCollisionObject(colObj, worldOrigin, false);
            }
        }

        if (msg.robot_state?.attached_collision_objects != null)
        {
            Transform parent = toolLinkTransform != null ? toolLinkTransform : worldOrigin;
            foreach (var attached in msg.robot_state.attached_collision_objects)
                ProcessCollisionObject(attached.@object, parent, true);
        }
    }

    private void ProcessCollisionObject(CollisionObjectMsg colObj, Transform parentFrame, bool isAttached)
    {
        if (colObj.operation == CollisionObjectMsg.REMOVE)
        {
            if (_trackedObjects.TryGetValue(colObj.id, out TrackedSceneObject existing))
            {
                if (existing.rootObj != null) Destroy(existing.rootObj);
                _trackedObjects.Remove(colObj.id);
            }
            return;
        }

        if (colObj.primitives == null || colObj.primitives.Length == 0) return;

        SolidPrimitiveMsg prim = colObj.primitives[0];
        PoseMsg pose = colObj.primitive_poses.Length > 0 ? colObj.primitive_poses[0] : colObj.pose;

        if (!_trackedObjects.TryGetValue(colObj.id, out TrackedSceneObject tracked) || tracked.rootObj == null)
        {
            tracked = CreateTrackedObject(colObj.id, prim, isAttached);
            _trackedObjects[colObj.id] = tracked;
        }
        else
        {
            ApplyPrimitiveScale(tracked.meshTransform, prim);
            tracked.isObstacle = !isAttached && !IsTargetId(colObj.id) && !IsTrayId(colObj.id);
        }

        if (tracked.rootObj.transform.parent != parentFrame)
            tracked.rootObj.transform.SetParent(parentFrame, false);

        tracked.rootObj.transform.localPosition = new Vector3<FLU>(
            (float)pose.position.x, (float)pose.position.y, (float)pose.position.z).toUnity;
        tracked.rootObj.transform.localRotation = new Quaternion<FLU>(
            (float)pose.orientation.x, (float)pose.orientation.y, (float)pose.orientation.z, (float)pose.orientation.w).toUnity;
    }

    private TrackedSceneObject CreateTrackedObject(string id, SolidPrimitiveMsg prim, bool isAttached)
    {
        bool isTarget = isAttached || IsTargetId(id);
        bool isTray = IsTrayId(id);
        bool isCylinder = prim.type == SolidPrimitiveMsg.CYLINDER;

        GameObject root = new GameObject(id);
        GameObject meshGo = GameObject.CreatePrimitive(isCylinder ? PrimitiveType.Cylinder : PrimitiveType.Cube);
        meshGo.name = "Mesh";
        meshGo.transform.SetParent(root.transform, false);
        ApplyPrimitiveScale(meshGo.transform, prim);
        Destroy(meshGo.GetComponent<Collider>());

        Renderer rend = meshGo.GetComponent<Renderer>();
        Material chosenMat = obstacleMaterial;
        if (isTarget && graspObjectMaterial != null) chosenMat = graspObjectMaterial;
        else if (isTray && trayMaterial != null) chosenMat = trayMaterial;
        else if (isTray && graspObjectMaterial != null) chosenMat = graspObjectMaterial;

        if (rend != null && chosenMat != null) rend.sharedMaterial = chosenMat;

        if ((showAxesOnTargetsAndTrays && (isTarget || isTray)) || (showAxesOnObstacles && !isTarget && !isTray))
            AttachRosFluAxes(root.transform);

        return new TrackedSceneObject
        {
            id = id,
            rootObj = root,
            meshTransform = meshGo.transform,
            meshRenderer = rend,
            defaultMaterial = rend != null ? rend.sharedMaterial : chosenMat,
            isObstacle = !isTarget && !isTray,
            isCylinder = isCylinder
        };
    }

    private static void ApplyPrimitiveScale(Transform meshTf, SolidPrimitiveMsg prim)
    {
        if (prim.type == SolidPrimitiveMsg.CYLINDER && prim.dimensions.Length >= 2)
        {
            float d = (float)prim.dimensions[1] * 2f;
            meshTf.localScale = new Vector3(d, (float)prim.dimensions[0] * 0.5f, d);
        }
        else if (prim.dimensions.Length >= 3)
        {
            meshTf.localScale = new Vector3((float)prim.dimensions[1], (float)prim.dimensions[2], (float)prim.dimensions[0]);
        }
    }

    private void AttachRosFluAxes(Transform parent)
    {
        GameObject axes = new GameObject("Axes_FLU");
        axes.transform.SetParent(parent, false);
        CreateAxisRod(axes.transform, "X_Ros", Vector3.forward, _axisRedMat);
        CreateAxisRod(axes.transform, "Y_Ros", Vector3.left, _axisGreenMat);
        CreateAxisRod(axes.transform, "Z_Ros", Vector3.up, _axisBlueMat);
    }

    private void CreateAxisRod(Transform parent, string name, Vector3 dir, Material mat)
    {
        GameObject rod = GameObject.CreatePrimitive(PrimitiveType.Cube);
        rod.name = name;
        Destroy(rod.GetComponent<Collider>());
        rod.transform.SetParent(parent, false);
        rod.transform.localRotation = Quaternion.FromToRotation(Vector3.up, dir);
        rod.transform.localScale = new Vector3(axisThickness, axisLength, axisThickness);
        rod.transform.localPosition = dir * (axisLength * 0.5f);
        rod.GetComponent<Renderer>().sharedMaterial = mat;
    }

    private static bool IsTargetId(string id)
    {
        string s = id.ToLowerInvariant();
        return s.Contains("cube") || s.Contains("block") || s.Contains("target") || s.Contains("pick");
    }

    private static bool IsTrayId(string id)
    {
        string s = id.ToLowerInvariant();
        return s.Contains("tray") || s.Contains("khay") || s.Contains("drop");
    }

    private static Material CreateUnlitMaterial(Color c)
    {
        Shader shader = Shader.Find("Universal Render Pipeline/Unlit") ?? Shader.Find("Sprites/Default");
        Material mat = new Material(shader) { color = c };
        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", c);
        return mat;
    }

    void OnDestroy()
    {
        if (_axisRedMat != null) Destroy(_axisRedMat);
        if (_axisGreenMat != null) Destroy(_axisGreenMat);
        if (_axisBlueMat != null) Destroy(_axisBlueMat);
    }
}