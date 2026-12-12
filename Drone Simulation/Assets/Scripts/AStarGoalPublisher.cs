using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

public class AStarGoalPublisher : MonoBehaviour {


    private ROSConnection ros;

    private void Start() {
        if (Manager.Instance.ModeROS != ROSConfiguration.AUTOMATIC_ROS)
        {
            enabled = false;
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PoseStampedMsg>(ROSTopics.NavigationGoal);
    }

    public void PublishGoal(Vector3 unityPosition) {
        PoseStampedMsg message = new PoseStampedMsg();
        message.header.frame_id = "map";
        message.pose.position = unityPosition.To<FLU>();
        message.pose.orientation.w = 1.0;
        ros.Publish(ROSTopics.NavigationGoal, message);
        Debug.Log("A* navigation goal sent: " + unityPosition);
    }
}
