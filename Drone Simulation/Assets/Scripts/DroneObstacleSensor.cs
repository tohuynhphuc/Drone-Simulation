using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;

public class DroneObstacleSensor : MonoBehaviour
{
    [Header("ROS")]
    [SerializeField] private string scanTopic = "/drone/scan";

    [Header("Sensor")]
    [SerializeField] private float rangeMin = 0.03f;
    [SerializeField] private float rangeMax = 3.0f;
    [SerializeField] private float scanAngle = 180f;
    [SerializeField] private float rayAngleStep = 5f;
    [SerializeField] private float publishRate = 10f;

    [Header("Detection")]
    [SerializeField] private LayerMask obstacleMask;

    private ROSConnection ros;
    private float publishTimer;

    private int rayCount;

    private void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<LaserScanMsg>(scanTopic);

        rayCount = Mathf.RoundToInt(scanAngle / rayAngleStep) + 1;

        publishTimer = 0f;

        Debug.Log(
            $"DroneObstacleSensor started. " +
            $"Publishing {rayCount} rays to {scanTopic}"
        );
    }

    private void Update()
    {
        publishTimer += Time.deltaTime;

        if (publishTimer >= 1f / publishRate)
        {
            publishTimer = 0f;
            PublishScan();
        }
    }

    private void PublishScan()
    {
        LaserScanMsg scan = new LaserScanMsg();

        scan.header.frame_id = "sonar_link";

        scan.angle_min = -scanAngle * 0.5f * Mathf.Deg2Rad;
        scan.angle_max = scanAngle * 0.5f * Mathf.Deg2Rad;
        scan.angle_increment = rayAngleStep * Mathf.Deg2Rad;

        scan.range_min = rangeMin;
        scan.range_max = rangeMax;

        scan.ranges = new float[rayCount];
        scan.intensities = new float[rayCount];

        for (int i = 0; i < rayCount; i++)
        {
            float angle = -scanAngle * 0.5f + i * rayAngleStep;

            Vector3 direction =
                Quaternion.AngleAxis(angle, transform.up) * transform.forward;

            if (i == 0 || i == rayCount / 2 || i == rayCount - 1)
            {
                Debug.Log(
                    $"Ray {i}: angle={angle}, direction={direction}"
                );
            }

            Ray ray = new Ray(transform.position, direction);

            if (Physics.Raycast(
                    ray,
                    out RaycastHit hit,
                    rangeMax,
                    obstacleMask,
                    QueryTriggerInteraction.Ignore))
            {
                float distance = hit.distance;

                distance = Mathf.Clamp(
                    distance,
                    rangeMin,
                    rangeMax
                );

                scan.ranges[i] = distance;
                scan.intensities[i] = 1f;

                Debug.DrawRay(
                    transform.position,
                    direction * distance,
                    Color.red
                );
            }
            else
            {
                scan.ranges[i] = rangeMax;
                scan.intensities[i] = 0f;

                Debug.DrawRay(
                    transform.position,
                    direction * rangeMax,
                    Color.green
                );
            }
        }

        ros.Publish(scanTopic, scan);
    }
}