using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

// <chatgpt>
/// <summary>
/// Publishes the drone's current pose and direct position goals to ROS in the FLU coordinate frame.
/// </summary>
public class MoveToPointPublisher : MonoBehaviour {
    // </chatgpt>
    [Header("ROS Topics")]
    [SerializeField] private string goalTopic = "/drone/goal";
    [SerializeField] private string poseTopic = "/drone/pose";

    [Header("Objects")]
    [SerializeField] public Transform drone;

    [Header("Publishing")]
    [SerializeField] private float posePublishRate = 20f;
    [SerializeField] private float goalPublishRate = 10f;

    private ROSConnection ros;

    private float nextPosePublishTime;
    private float nextGoalPublishTime;

    private bool initialized = false;

    // Persistent direct goal.
    private bool hasFixedGoal = false;
    private Vector3 fixedGoal;

    private void Start() {
        InitializeROS();
    }

    // <chatgpt>
    /// <summary>
    /// Registers the pose and goal publishers once, when the Manager exists and ROS is enabled.
    /// </summary>
    private void InitializeROS() {
        // </chatgpt>
        if (initialized || Manager.Instance == null || !Manager.Instance.UseROS) {
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher<PointMsg>(goalTopic);

        ros.RegisterPublisher<PoseStampedMsg>(poseTopic);

        initialized = true;

        Debug.Log("MoveToPointPublisher initialized");
    }

    // <chatgpt>
    /// <summary>
    /// Publishes the pose and any persistent direct goal at their configured maximum rates.
    /// </summary>
    private void Update() {
        // </chatgpt>
        if (Manager.Instance == null || !Manager.Instance.UseROS) {
            return;
        }

        InitializeROS();

        if (!initialized) {
            return;
        }

        // ========================================================
        // Publish drone pose
        // ========================================================

        if (Time.time >= nextPosePublishTime) {
            PublishPose();

            nextPosePublishTime = Time.time + 1f / posePublishRate;
        }

        // ========================================================
        // Publish movement target
        // ========================================================

        if (Time.time < nextGoalPublishTime) {
            return;
        }

        // New persistent fixed-position system.
        if (hasFixedGoal) {
            PublishGoal(fixedGoal);

            nextGoalPublishTime = Time.time + 1f / goalPublishRate;
        }
    }

    // ============================================================
    // POSE
    // ============================================================

    // <chatgpt>
    /// <summary>
    /// Converts the drone's Unity position and orientation to ROS FLU and publishes them in the map frame.
    /// </summary>
    private void PublishPose() {
        // </chatgpt>
        if (drone == null) {
            return;
        }

        PoseStampedMsg message = new PoseStampedMsg();

        message.header.frame_id = "map";
        // <chatgpt>
        // Review: the header timestamp is not populated. Current position control uses
        // the pose values, but consumers needing time synchronization or pose freshness
        // will need a consistent ROS timestamp.
        // </chatgpt>

        message.pose.position = drone.position.To<FLU>();

        message.pose.orientation = drone.rotation.To<FLU>();

        ros.Publish(poseTopic, message);
    }

    // ============================================================
    // ONE-SHOT GOAL
    // ============================================================

    // <chatgpt>
    /// <summary>
    /// Publishes a single position goal after converting it from Unity coordinates to ROS FLU.
    /// </summary>
    /// <param name="targetPosition">Desired position in Unity world coordinates.</param>
    public void PublishGoal(Vector3 targetPosition) {
        // </chatgpt>
        InitializeROS();

        if (!initialized) {
            return;
        }

        PointMsg message = targetPosition.To<FLU>();

        ros.Publish(goalTopic, message);
    }

    // ============================================================
    // NEW PERSISTENT FIXED GOAL
    //
    // This goal keeps publishing at goalPublishRate until
    // ClearTarget() is called.
    // ============================================================

    // <chatgpt>
    /// <summary>
    /// Stores a goal, publishes it immediately and continues publishing it until ClearTarget is called.
    /// </summary>
    /// <param name="position">Desired position in Unity world coordinates.</param>
    public void SetFixedGoal(Vector3 position) {
        // </chatgpt>
        fixedGoal = position;

        hasFixedGoal = true;

        // Send once immediately instead of waiting for Update().
        PublishGoal(fixedGoal);
    }

    // ============================================================
    // CLEAR ALL GOALS
    // ============================================================

    // <chatgpt>
    /// <summary>
    /// Stops this component from repeatedly publishing its current direct goal.
    /// Does not cancel a goal already received by the ROS point controller.
    /// </summary>
    public void ClearTarget() {
        // </chatgpt>
        // <chatgpt>
        // Review: move_to_point.py retains its last goal until arrival or replacement.
        // Actual cancellation requires an explicit ROS-side protocol; leave that change
        // for the navigation review.
        // </chatgpt>
        hasFixedGoal = false;
    }

    // <chatgpt>
    // No current callers in the project's custom C# scripts. Proposed removal:
    // public bool HasFixedGoal() {
    //     return hasFixedGoal;
    // }
    // </chatgpt>
}
