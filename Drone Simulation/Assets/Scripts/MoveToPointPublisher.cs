using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

public class MoveToPointPublisher : MonoBehaviour
{
    [Header("ROS Topics")]
    [SerializeField] private string goalTopic = "/drone/goal";
    [SerializeField] private string poseTopic = "/drone/pose";

    [Header("Objects")]
    [SerializeField] public Transform drone;
    [SerializeField] private Transform target;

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


    private void Start()
    {
        InitializeROS();
    }


    private void InitializeROS()
    {
        if (
            initialized ||
            Manager.Instance == null ||
            !Manager.Instance.UseROS
        )
        {
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher<PointMsg>(
            goalTopic
        );

        ros.RegisterPublisher<PoseStampedMsg>(
            poseTopic
        );

        initialized = true;

        Debug.Log(
            "MoveToPointPublisher initialized"
        );
    }


    private void Update()
    {
        if (
            Manager.Instance == null ||
            !Manager.Instance.UseROS
        )
        {
            return;
        }

        InitializeROS();

        if (!initialized)
        {
            return;
        }


        // ========================================================
        // Publish drone pose
        // ========================================================

        if (Time.time >= nextPosePublishTime)
        {
            PublishPose();

            nextPosePublishTime =
                Time.time + 1f / posePublishRate;
        }


        // ========================================================
        // Publish movement target
        // ========================================================

        if (Time.time < nextGoalPublishTime)
        {
            return;
        }


        // Old Transform-based target system.
        if (target != null)
        {
            Vector3 goalPosition =
                target.position
                + Vector3.up
                * Manager.Instance.pickupHoverHeight;

            PublishGoal(
                goalPosition
            );

            nextGoalPublishTime =
                Time.time + 1f / goalPublishRate;

            return;
        }


        // New persistent fixed-position system.
        if (hasFixedGoal)
        {
            PublishGoal(
                fixedGoal
            );

            nextGoalPublishTime =
                Time.time + 1f / goalPublishRate;
        }
    }


    // ============================================================
    // POSE
    // ============================================================

    private void PublishPose()
    {
        if (drone == null)
        {
            return;
        }

        PoseStampedMsg message =
            new PoseStampedMsg();

        message.header.frame_id =
            "map";

        message.pose.position =
            drone.position.To<FLU>();

        message.pose.orientation =
            drone.rotation.To<FLU>();

        ros.Publish(
            poseTopic,
            message
        );
    }


    // ============================================================
    // ONE-SHOT GOAL
    // ============================================================

    public void PublishGoal(
        Vector3 targetPosition)
    {
        InitializeROS();

        if (!initialized)
        {
            return;
        }

        PointMsg message =
            targetPosition.To<FLU>();

        ros.Publish(
            goalTopic,
            message
        );
    }


    // ============================================================
    // OLD TRANSFORM TARGET
    // ============================================================

    public void SetTarget(
        Transform newTarget)
    {
        hasFixedGoal = false;

        target =
            newTarget;
    }


    // ============================================================
    // NEW PERSISTENT FIXED GOAL
    //
    // This goal keeps publishing at goalPublishRate until
    // ClearTarget() is called.
    // ============================================================

    public void SetFixedGoal(
        Vector3 position)
    {
        target = null;

        fixedGoal =
            position;

        hasFixedGoal =
            true;


        // Send once immediately instead of waiting for Update().
        PublishGoal(
            fixedGoal
        );
    }


    // ============================================================
    // CLEAR ALL GOALS
    // ============================================================

    public void ClearTarget()
    {
        target = null;

        hasFixedGoal =
            false;
    }


    public bool HasFixedGoal()
    {
        return hasFixedGoal;
    }
}
