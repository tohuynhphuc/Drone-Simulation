using RosMessageTypes.Nav;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

[RequireComponent(typeof(LineRenderer))]
public class AStarPathVisualizer : MonoBehaviour
{

    [SerializeField] private LineRenderer lineRenderer;
    [SerializeField] private float lineWidth = 0.08f;
    [SerializeField] private float verticalOffset = 0.05f;

    private ROSConnection ros;

    private void Start()
    {
        ConfigureLineRenderer();

        if (Manager.Instance.ModeROS == ROSConfiguration.AUTOMATIC_ROS)
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<PathMsg>(ROSTopics.ActivePath, PathCallback);
            Debug.Log("Active path visualizer subscribed to " + ROSTopics.ActivePath);
        }

    }

    private void ConfigureLineRenderer()
    {
        lineRenderer.startWidth = lineWidth;
        lineRenderer.endWidth = lineWidth;
    }

    private void PathCallback(PathMsg msg)
    {
        if (msg == null || msg.poses == null || msg.poses.Length == 0)
        {
            ClearPath();
            return;
        }

        lineRenderer.positionCount = msg.poses.Length;

        for (int i = 0; i < msg.poses.Length; i++)
        {
            Vector3 pathVertexPosition = msg.poses[i].pose.position.From<FLU>();
            pathVertexPosition.y += verticalOffset;

            lineRenderer.SetPosition(i, pathVertexPosition);
        }

        Debug.Log("Displayed active path with " + msg.poses.Length + " points.");
    }

    public void ClearPath()
    {
        lineRenderer.positionCount = 0;
    }
}
