using System.Collections.Generic;
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.UrdfImporter;
using RosMessageTypes.Sensor;

public class RobotJointStateSubscriber : MonoBehaviour
{
    [SerializeField] private string jointStatesTopic = "/joint_states";
    [SerializeField] private Transform robotRoot;

    private readonly Dictionary<string, ArticulationBody> _jointMap = new Dictionary<string, ArticulationBody>();
    private bool _loggedFirstMessage = false;

    void Start()
    {
        if (robotRoot == null) robotRoot = transform;

        foreach (var body in robotRoot.GetComponentsInChildren<ArticulationBody>(true))
        {
            if (body.jointType == ArticulationJointType.FixedJoint) continue;

            body.useGravity = false;
            ArticulationDrive drive = body.xDrive;
            if (drive.stiffness < 1000f) drive.stiffness = 100000f;
            if (drive.damping < 100f) drive.damping = 10000f;
            if (drive.forceLimit < 100f) drive.forceLimit = 10000f;
            body.xDrive = drive;

            UrdfJoint urdfJoint = body.GetComponent<UrdfJoint>();
            if (urdfJoint != null && !string.IsNullOrEmpty(urdfJoint.jointName))
                _jointMap[urdfJoint.jointName.Trim()] = body;

            string goName = body.gameObject.name.Trim();
            if (!_jointMap.ContainsKey(goName))
                _jointMap[goName] = body;
        }

        ROSConnection.GetOrCreateInstance().Subscribe<JointStateMsg>(jointStatesTopic, OnJointStateReceived);
        Debug.Log($"[DigitalTwin] Đã ánh xạ {_jointMap.Count} khóa khớp: {string.Join(", ", _jointMap.Keys)}");
    }

    private void OnJointStateReceived(JointStateMsg msg)
    {
        int count = Mathf.Min(msg.name.Length, msg.position.Length);
        int matched = 0;
        List<string> missed = null;

        for (int i = 0; i < count; i++)
        {
            string rosName = msg.name[i].Trim();
            if (!_jointMap.TryGetValue(rosName, out ArticulationBody body))
            {
                if (!_loggedFirstMessage)
                {
                    missed ??= new List<string>();
                    missed.Add(rosName);
                }
                continue;
            }

            matched++;
            ArticulationDrive drive = body.xDrive;
            drive.target = (body.jointType == ArticulationJointType.RevoluteJoint)
                ? (float)(msg.position[i] * Mathf.Rad2Deg)
                : (float)msg.position[i];
            body.xDrive = drive;
        }

        if (!_loggedFirstMessage)
        {
            _loggedFirstMessage = true;
            Debug.Log($"[DigitalTwin] Nhận gói /joint_states đầu tiên: khớp {matched}/{count}. " +
                      (missed != null ? $"Không tìm thấy: {string.Join(", ", missed)}" : "Khớp toàn bộ!"));
        }
    }
}