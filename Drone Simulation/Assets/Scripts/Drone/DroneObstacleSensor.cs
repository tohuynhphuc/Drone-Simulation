using UnityEngine;

public class DroneObstacleSensor : MonoBehaviour {

    [Header("Detection")]
    [SerializeField] private float rangeMax = 3f;
    [SerializeField] private float travelRadius = 0.5f;
    [SerializeField] private float scanRate = 10f;
    [SerializeField] private LayerMask obstacleMask;

    private ArticulationBody body;
    private float scanTimer;

    private void Start() {
        body = GetComponent<ArticulationBody>();
    }

    private void Update() {
        scanTimer += Time.deltaTime;

        if (scanTimer >= 1f / scanRate) {
            scanTimer = 0f;
            DetectObstacles();
        }
    }

    private void DetectObstacles() {
        Vector3 center = transform.position;
        Collider[] nearby = Physics.OverlapSphere(center, rangeMax, obstacleMask,
            QueryTriggerInteraction.Ignore);

        foreach (Collider obstacle in nearby) {
            Debug.Log("Obstacle detected: " + obstacle.gameObject.name);
        }

        Vector3 velocity = body.velocity;
        if (nearby.Length == 0 || velocity.sqrMagnitude < 0.0001f) {
            return;
        }

        RaycastHit[] hits = Physics.SphereCastAll(center, travelRadius, velocity.normalized,
            rangeMax, obstacleMask, QueryTriggerInteraction.Ignore);

        foreach (RaycastHit hit in hits) {
            if (System.Array.IndexOf(nearby, hit.collider) >= 0) {
                Debug.LogWarning("EMERGENCY BRAKE: " + hit.collider.gameObject.name);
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
            Vector3 end = center + body.velocity.normalized * rangeMax;
            Gizmos.DrawLine(center, end);
            Gizmos.DrawWireSphere(end, travelRadius);
        }
    }
}
