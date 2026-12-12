using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public class PathDoneSubscriber : MonoBehaviour {


    public bool PathDone { get; private set; }

    private void Start() {
        if (Manager.Instance.ModeROS != ROSConfiguration.AUTOMATIC_ROS)
        {
            enabled = false;
            return;
        }
        ROSConnection ros = ROSConnection.GetOrCreateInstance();

        ros.Subscribe<BoolMsg>(ROSTopics.PathDone, ReceivePathStatus);
    }

    private void ReceivePathStatus(BoolMsg msg) {
        PathDone = msg.data;

        if (PathDone) {
            Debug.Log("ROS: A* destination reached.");
        }
    }

    public void ResetPathDone() {
        PathDone = false;
    }
}
