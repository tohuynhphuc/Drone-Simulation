using RosMessageTypes.Nav;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

[RequireComponent(typeof(LineRenderer))]
public class AStarPathVisualizer : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField]
    private string pathTopic = "/drone/astar_path";

    [Header("Path Display")]
    [SerializeField]
    private float lineWidth = 0.08f;

    [SerializeField]
    private float verticalOffset = 0.05f;

    private ROSConnection ros;
    private LineRenderer lineRenderer;


    private void Start()
    {
        lineRenderer =
            GetComponent<LineRenderer>();

        ConfigureLineRenderer();


        ros =
            ROSConnection.GetOrCreateInstance();


        ros.Subscribe<PathMsg>(
            pathTopic,
            PathCallback
        );


        Debug.Log(
            "A* Path Visualizer subscribed to "
            + pathTopic
        );
    }


    private void ConfigureLineRenderer()
    {
        lineRenderer.useWorldSpace =
            true;

        lineRenderer.startWidth =
            lineWidth;

        lineRenderer.endWidth =
            lineWidth;

        lineRenderer.positionCount =
            0;

        lineRenderer.numCornerVertices =
            3;

        lineRenderer.numCapVertices =
            3;
    }


    private void PathCallback(
        PathMsg msg)
    {
        if (
            msg == null ||
            msg.poses == null ||
            msg.poses.Length == 0
        )
        {
            ClearPath();

            return;
        }


        lineRenderer.positionCount =
            msg.poses.Length;


        for (
            int i = 0;
            i < msg.poses.Length;
            i++
        )
        {
            Vector3 unityPosition =
                msg.poses[i]
                    .pose
                    .position
                    .From<FLU>();


            // Lift the line slightly so it doesn't
            // visually intersect geometry.
            unityPosition.y +=
                verticalOffset;


            lineRenderer.SetPosition(
                i,
                unityPosition
            );
        }


        Debug.Log(
            "Displayed A* path with "
            + msg.poses.Length
            + " points."
        );
    }


    public void ClearPath()
    {
        lineRenderer.positionCount =
            0;
    }
}
