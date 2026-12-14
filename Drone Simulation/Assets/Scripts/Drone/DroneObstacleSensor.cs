using UnityEngine;

public class DroneObstacleSensor : MonoBehaviour {

    [Header("Detection")]
    [SerializeField] private float rangeMax = 3f;
    [SerializeField] private float travelRadius = 0.5f;
    [SerializeField] private float scanRate = 10f;
    [SerializeField] private float predictionTime = 0.2f;

    private LayerMask obstacleMask;

    private ArticulationBody body;
    private DroneFlightController controller;
    private float scanTimer;

    private void Start() {
        body = GetComponent<ArticulationBody>();
        controller = GetComponent<DroneFlightController>();
        obstacleMask = LayerMask.GetMask("Map", "Obstacle");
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
                return;
            }
        }
    }

    private void OnDrawGizmosSelected() {
        Vector3 center = transform.position;
        Gizmos.color = Color.yellow;
        Gizmos.DrawWireSphere(center, rangeMax);

        Gizmos.color = Color.red;
        Gizmos.DrawWireSphere(center, travelRadius);

        if (body != null && body.velocity.sqrMagnitude >= 0.0001f) {
            Vector3 end = center + body.velocity * predictionTime;
            Gizmos.DrawLine(center, end);
            Gizmos.DrawWireSphere(end, travelRadius);
        }
    }
}
