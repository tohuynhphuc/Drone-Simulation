using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Sensor;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using UnityEngine;

public class DroneObstacleSensor : MonoBehaviour {

    [Header("Detection")]
    [SerializeField] private float rangeMax = 3f;
    [SerializeField] private float travelRadius = 0.5f;
    [SerializeField] private float scanRate = 10f;
    [SerializeField] private float predictionTime = 0.2f;

    [Header("Point Cloud")]
    [SerializeField, Range(1f, 90f)] private float horizontalAngleStep = 5f;
    [SerializeField, Range(1f, 90f)] private float verticalAngleStep = 5f;

    private LayerMask obstacleMask;
    private LayerMask scanMask;
    private ROSConnection ros;
    private readonly List<Vector3> obstaclePoints = new List<Vector3>();

    private ArticulationBody body;
    private DroneFlightController controller;
    private float scanTimer;

    private void Start() {
        body = GetComponent<ArticulationBody>();
        controller = GetComponent<DroneFlightController>();
        obstacleMask = LayerMask.GetMask("Obstacle");
        scanMask = LayerMask.GetMask("Map", "Obstacle");

        if (Manager.Instance.ModeROS != ROSConfiguration.MANUAL_LOCAL) {
            ros = ROSConnection.GetOrCreateInstance();
            ros.RegisterPublisher<PointCloudMsg>(ROSTopics.ObstaclePoints);
        }
    }

    private void Update() {
        scanTimer += Time.deltaTime;

        if (scanTimer >= 1f / scanRate) {
            scanTimer = 0f;
            DetectObstacles();
        }
    }

    private void DetectObstacles() {
        if (controller.IsEmergencyBraking) return;

        Vector3 center = transform.position;
        Collider[] nearby = Physics.OverlapSphere(center, rangeMax, obstacleMask,
            QueryTriggerInteraction.Ignore);

        Vector3 velocity = body.velocity;
        if (nearby.Length == 0 || velocity.sqrMagnitude < 0.0001f) {
            return;
        }

        float travelDistance = velocity.magnitude * predictionTime;
        RaycastHit[] hits = Physics.SphereCastAll(center, travelRadius, velocity.normalized,
            travelDistance, obstacleMask, QueryTriggerInteraction.Ignore);

        foreach (RaycastHit hit in hits) {
            if (System.Array.IndexOf(nearby, hit.collider) >= 0) {
                Debug.LogWarning("EMERGENCY BRAKE: " + hit.collider.gameObject.name);
                controller.EmergencyBrake();
                GeneratePointCloud();
                PublishPointCloud();
                return;
            }
        }
    }

    private void GeneratePointCloud() {
        obstaclePoints.Clear();
        Vector3 center = transform.position;

        int horizontalCount = Mathf.CeilToInt(360f / horizontalAngleStep);
        int verticalCount = Mathf.CeilToInt(180f / verticalAngleStep);

        for (int v = 0; v <= verticalCount; v++) {
            float elevation = (-90f + 180f * v / verticalCount) * Mathf.Deg2Rad;
            float horizontal = Mathf.Cos(elevation);
            int rayCount = v == 0 || v == verticalCount ? 1 : horizontalCount;

            for (int h = 0; h < rayCount; h++) {
                float azimuth = 2f * Mathf.PI * h / horizontalCount;
                Vector3 direction = new Vector3(horizontal * Mathf.Sin(azimuth),
                    Mathf.Sin(elevation), horizontal * Mathf.Cos(azimuth));

                // Map geometry blocks the scan, but only unexpected obstacles are recorded.
                if (Physics.Raycast(center, direction, out RaycastHit hit, rangeMax,
                        scanMask, QueryTriggerInteraction.Ignore)
                    && (obstacleMask.value & (1 << hit.collider.gameObject.layer)) != 0) {
                    obstaclePoints.Add(hit.point);
                }
            }
        }

        Debug.Log("Obstacle point cloud: " + obstaclePoints.Count + " points.");
    }

    private void PublishPointCloud() {
        if (ros == null) return;

        PointCloudMsg message = new PointCloudMsg();
        message.header.frame_id = "map";
        long timestamp = System.DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        message.header.stamp.sec = (uint)(timestamp / 1000);
        message.header.stamp.nanosec = (uint)((timestamp % 1000) * 1000000);
        message.points = new Point32Msg[obstaclePoints.Count];

        for (int i = 0; i < obstaclePoints.Count; i++) {
            PointMsg point = obstaclePoints[i].To<FLU>();
            message.points[i] = new Point32Msg((float)point.x, (float)point.y, (float)point.z);
        }

        ros.Publish(ROSTopics.ObstaclePoints, message);
    }

    private void OnDrawGizmosSelected() {
        Vector3 center = transform.position;
        Gizmos.color = Color.yellow;
        Gizmos.DrawWireSphere(center, rangeMax);

        Gizmos.color = Color.red;
        Gizmos.DrawWireSphere(center, travelRadius);

        Gizmos.color = Color.cyan;
        foreach (Vector3 point in obstaclePoints) {
            Gizmos.DrawSphere(point, 0.025f);
        }
        Gizmos.color = Color.red;

        if (body != null && body.velocity.sqrMagnitude >= 0.0001f) {
            Vector3 end = center + body.velocity * predictionTime;
            Gizmos.DrawLine(center, end);
            Gizmos.DrawWireSphere(end, travelRadius);
        }
    }
}
