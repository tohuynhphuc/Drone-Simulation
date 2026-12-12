using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

public class MoveToPointPublisher : MonoBehaviour
{

    [Header("Objects")]
    [SerializeField] public Transform drone;

    [Header("Publishing")]
    [SerializeField] private float posePublishRate = 20f;
    [SerializeField] private float goalPublishRate = 10f;

    private ROSConnection ros;
    private ArticulationBody droneBody;
    private bool isRosConnectionInitialized = false;

    private float nextPosePublishTime;
    private float nextGoalPublishTime;

    // Persistent direct goal
    private bool hasFixedGoal = false;
    private Vector3 fixedGoal;

    private void Start()
    {
        if (drone != null)
        {
            droneBody = drone.GetComponent<ArticulationBody>();
        }
        if (Manager.Instance != null && Manager.Instance.ModeROS != ROSConfiguration.MANUAL_LOCAL && droneBody == null)
        {
            Debug.LogError("MoveToPointPublisher requires the drone's ArticulationBody for velocity feedback.");
        }
        InitializeROS();
    }

    /// <summary>
    /// Registers the pose and goal publishers.
    /// </summary>
    private void InitializeROS()
    {
        if (Manager.Instance == null || Manager.Instance.ModeROS == ROSConfiguration.MANUAL_LOCAL)
        {
            isRosConnectionInitialized = false;
            return;
        }
        if (isRosConnectionInitialized) return;

        ros = ROSConnection.GetOrCreateInstance();

        if (Manager.Instance.ModeROS == ROSConfiguration.AUTOMATIC_ROS)
            ros.RegisterPublisher<PointMsg>(ROSTopics.MovementGoal);
        ros.RegisterPublisher<PoseStampedMsg>(ROSTopics.DronePose);
        ros.RegisterPublisher<Vector3StampedMsg>(ROSTopics.ActualVelocity);

        isRosConnectionInitialized = true;
        Debug.Log("MoveToPointPublisher initialized");
    }

    /// <summary>
    /// Publishes the pose and the persistent direct goal (if any) at the configured maximum rates.
    /// </summary>
    private void Update()
    {
        InitializeROS();
        if (!isRosConnectionInitialized) return;

        if (Time.time >= nextPosePublishTime)
        {
            PublishPose();
            PublishVelocity();
            nextPosePublishTime = Time.time + 1f / posePublishRate;
        }

        if (Time.time >= nextGoalPublishTime && Manager.Instance.ModeROS == ROSConfiguration.AUTOMATIC_ROS)
        {
            // New persistent fixed-position system.
            if (hasFixedGoal)
            {
                PublishGoal(fixedGoal);
                nextGoalPublishTime = Time.time + 1f / goalPublishRate;
            }
        }
    }

    /// <summary>
    /// Publishes the drone's current position and orientation in the map frame.
    /// </summary>
    private void PublishPose()
    {
        if (drone == null) return;

        PoseStampedMsg message = new PoseStampedMsg();

        message.header.frame_id = "map";
        message.pose.position = drone.position.To<FLU>();
        message.pose.orientation = drone.rotation.To<FLU>();

        ros.Publish(ROSTopics.DronePose, message);
    }

    /// <summary>
    /// Publishes actual world-space velocity in the ROS map frame (m/s).
    /// </summary>
    private void PublishVelocity()
    {
        if (droneBody == null) return;

        Vector3StampedMsg message = new Vector3StampedMsg();
        message.header.frame_id = "map";
        message.vector = droneBody.velocity.To<FLU>();
        ros.Publish(ROSTopics.ActualVelocity, message);
    }

    /// <summary>
    /// Publishes a position goal to ROS.
    /// </summary>
    /// <param name="targetPosition">Desired target position.</param>
    public void PublishGoal(Vector3 targetPosition)
    {
        if (Manager.Instance.ModeROS != ROSConfiguration.AUTOMATIC_ROS) return;
        InitializeROS();
        if (!isRosConnectionInitialized) return;

        PointMsg message = targetPosition.To<FLU>();
        ros.Publish(ROSTopics.MovementGoal, message);
    }

    /// <summary>
    /// Stores a goal and publishes it immediately.
    /// </summary>
    /// <param name="position">Desired position.</param>
    public void SetFixedGoal(Vector3 position)
    {
        fixedGoal = position;
        hasFixedGoal = true;
        PublishGoal(fixedGoal);
    }

    /// <summary>
    /// Stops this component from repeatedly publishing its current direct goal. Does not cancel a
    /// goal already received by the ROS point controller.
    /// </summary>
    public void ClearTarget()
    {
        hasFixedGoal = false;
    }

}
