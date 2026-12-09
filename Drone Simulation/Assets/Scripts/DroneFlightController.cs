using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

// <chatgpt>
/// <summary>
/// Converts normalized movement commands into attitude changes and thrust using Unity physics.
/// </summary>
public class DroneFlightController : MonoBehaviour {
    // </chatgpt>

    [SerializeField] private string topicName = "/drone/cmd_vel";

    [Header("Horizontal Movement")]
    [SerializeField] private float maxHorizontalSpeed = 3f;
    [SerializeField] private float tiltStrength = 8f;
    [SerializeField] private float maxTiltAngle = 20f;

    [Header("Rotation")]
    [SerializeField] private float rotationSpeed = 3f;
    [SerializeField] private float maxYawRate = 90f;

    [Header("Vertical Movement")]
    [SerializeField] private float maxVerticalSpeed = 2f;
    [SerializeField] private float verticalStrength = 4f; // inverse of time for velocity change

    [Header("Physics")]
    [SerializeField] private float linearDamping = 0.5f;
    [SerializeField] private float angularDamping = 5f;

    [Header("Cargo")]
    [SerializeField] private DronePickupZone pickupZone;
    [SerializeField] private float cargoGroundClearance = 0.05f;

    [Header("ROS")]
    [SerializeField] private float commandTimeout = 0.5f;

    private ROSConnection ros;
    private ArticulationBody body;
    private TwistMsg command;

    private float totalMass;
    private float targetYaw;
    private float lastCommandTime;

    // <chatgpt>
    /// <summary>
    /// Initializes the root articulation body, mass, damping, heading and optional ROS subscription.
    /// </summary>
    private void Start() {
        // </chatgpt>
        body = GetComponent<ArticulationBody>();
        if (!body.isRoot) {
            Debug.LogError("DroneFlightController must be attached to the root ArticulationBody!");
        }

        calculateTotalMass();

        body.linearDamping = linearDamping;
        body.angularDamping = angularDamping;

        targetYaw = transform.eulerAngles.y;

        if (Manager.Instance.UseROS) {
            ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<TwistMsg>(topicName, ReceiveCommand);
        }

        command = new TwistMsg();
        lastCommandTime = -999f;
    }

    // <chatgpt>
    // Naming suggestion: CalculateTotalMass would follow the other method names.
    // </chatgpt>
    // <chatgpt>
    /// <summary>
    /// Sums the masses of the drone's articulation bodies for thrust calculations.
    /// </summary>
    private void calculateTotalMass() {
        // </chatgpt>
        ArticulationBody[] bodies = transform.root.GetComponentsInChildren<ArticulationBody>();

        totalMass = 0f;
        foreach (ArticulationBody part in bodies) {
            totalMass += part.mass;
        }
    }

    // <chatgpt>
    /// <summary>
    /// Stores the latest normalized movement command and refreshes its timeout.
    /// </summary>
    /// <param name="message">Body-relative FLU movement and yaw commands, not SI velocities.</param>
    public void ReceiveCommand(TwistMsg message) {
        // </chatgpt>
        command = message;
        lastCommandTime = Time.time;
    }

    // <chatgpt>
    /// <summary>
    /// Clamps fresh commands to [-1, 1] and updates the drone's attitude and thrust.
    /// Expired commands request zero speed and zero yaw rate; physics control remains active.
    /// </summary>
    private void FixedUpdate() {
        // </chatgpt>
        float forwardCommand = 0f;
        float sidewaysCommand = 0f;
        float verticalCommand = 0f;
        float yawCommand = 0f;

        if (Time.time - lastCommandTime <= commandTimeout) {
            forwardCommand = Mathf.Clamp((float) command.linear.x, -1f, 1f);
            sidewaysCommand = Mathf.Clamp((float) command.linear.y, -1f, 1f);
            verticalCommand = Mathf.Clamp((float) command.linear.z, -1f, 1f);
            yawCommand = Mathf.Clamp((float) -command.angular.z, -1f, 1f);
        }

        ControlRotation(forwardCommand, sidewaysCommand, yawCommand);
        ControlThrust(verticalCommand);
    }

    // <chatgpt>
    /// <summary>
    /// Uses the local horizontal velocity error to determine the desired pitch and roll.
    /// Integrates the yaw command and interpolates the root toward the desired orientation.
    /// </summary>
    /// <param name="forwardCommand">Normalized forward movement command.</param>
    /// <param name="sidewaysCommand">Normalized leftward movement command.</param>
    /// <param name="yawCommand">Normalized yaw command in Unity rotation convention.</param>
    private void ControlRotation(float forwardCommand, float sidewaysCommand, float yawCommand) {
        // </chatgpt>
        float targetForwardSpeed = forwardCommand * maxHorizontalSpeed;
        float targetLeftSpeed = sidewaysCommand * maxHorizontalSpeed;

        Vector3 localVelocity = transform.InverseTransformDirection(body.velocity);

        float currentForwardSpeed = localVelocity.z;
        float currentLeftSpeed = -localVelocity.x;

        float forwardError = targetForwardSpeed - currentForwardSpeed;
        float leftError = targetLeftSpeed - currentLeftSpeed;

        float targetPitch = Mathf.Clamp(forwardError * tiltStrength, -maxTiltAngle, maxTiltAngle);
        float targetRoll = Mathf.Clamp(leftError * tiltStrength, -maxTiltAngle, maxTiltAngle);

        targetYaw += yawCommand * maxYawRate * Time.fixedDeltaTime;

        Quaternion targetRotation = Quaternion.Euler(targetPitch, targetYaw, targetRoll);
        Quaternion newRotation = Quaternion.Slerp(transform.rotation, targetRotation, rotationSpeed * Time.fixedDeltaTime);

        body.TeleportRoot(transform.position, newRotation);

        /*
         * We are directly controlling attitude, so don't allow
         * leftover angular physics to fight against us.
         */
        body.angularVelocity = Vector3.zero;
    }

    // <chatgpt>
    /// <summary>
    /// Applies thrust to counter gravity and correct the vertical velocity error.
    /// Tilting the drone also gives the thrust a horizontal component.
    /// </summary>
    /// <param name="verticalCommand">Normalized upward movement command.</param>
    private void ControlThrust(float verticalCommand) {
        // </chatgpt>
        float targetVerticalSpeed = verticalCommand * maxVerticalSpeed;

        // <chatgpt>
        // Review: this protection only runs when a downward speed is requested.
        // Existing downward velocity with a zero or upward command is not covered.
        // Test before changing the collision or thrust behavior.
        // </chatgpt>
        if (targetVerticalSpeed < 0f && CargoIsNearGround()) {
            targetVerticalSpeed = 0f;

            Vector3 velocity = body.velocity;

            if (velocity.y < 0f) {
                velocity.y = 0f;
                body.velocity = velocity;
            }
        }

        float verticalError = targetVerticalSpeed - body.velocity.y;
        float weight = totalMass * Physics.gravity.magnitude;

        /*
         * When the drone tilts, transform.up is no longer completely
         * vertical, so increase total thrust to compensate.
         */
        // 1 when they match (upright), 0 when orthogonal (sideway)
        float verticalRatio = Vector3.Dot(transform.up, Vector3.up);
        // <chatgpt>
        // The lower bound avoids an excessively large hover force near a horizontal attitude.
        // It does not enforce a 60-degree tilt limit; pitch and roll are clamped separately.
        // </chatgpt>
        verticalRatio = Mathf.Clamp(verticalRatio, 0.4f, 1f);

        float hoverForce = weight / verticalRatio;
        float verticalCorrection = verticalError * verticalStrength * totalMass;
        float totalThrust = hoverForce + verticalCorrection;
        totalThrust = Mathf.Max(0f, totalThrust);

        /*
         * Thrust always points out the top of the drone.
         *
         * When the drone tilts, this naturally creates horizontal
         * movement.
         */
        body.AddForce(transform.up * totalThrust);
    }

    // <chatgpt>
    /// <summary>
    /// Checks for non-drone colliders overlapping the carried box or within its downward clearance.
    /// The disabled cargo collider is used as a geometric proxy; this is not general obstacle avoidance.
    /// </summary>
    /// <returns>True if an obstacle overlaps the cargo or is detected immediately below it.</returns>
    private bool CargoIsNearGround() {
        // </chatgpt>
        if (pickupZone == null || !pickupZone.IsCarrying) {
            return false;
        }

        BoxCollider proxy = pickupZone.CarriedCollider;

        if (proxy == null) {
            return false;
        }

        Vector3 center = proxy.transform.TransformPoint(proxy.center);

        Vector3 halfExtents = Vector3.Scale(proxy.size * 0.5f, AbsVector(proxy.transform.lossyScale));

        Collider[] overlaps = Physics.OverlapBox(center, halfExtents, proxy.transform.rotation, ~0,
            QueryTriggerInteraction.Ignore);

        foreach (Collider collider in overlaps) {
            if (ShouldIgnoreCargoCollision(collider)) {
                continue;
            }

            return true;
        }

        RaycastHit[] hits = Physics.BoxCastAll(center, halfExtents, Vector3.down, proxy.transform.rotation,
            cargoGroundClearance, ~0, QueryTriggerInteraction.Ignore);

        foreach (RaycastHit hit in hits) {
            if (ShouldIgnoreCargoCollision(hit.collider)) {
                continue;
            }

            return true;
        }

        return false;
    }

    // <chatgpt>
    /// <summary>
    /// Filters missing colliders and colliders belonging to the drone hierarchy.
    /// </summary>
    /// <param name="collider">The collider returned by an overlap or box cast.</param>
    /// <returns>True if the collider should not obstruct cargo movement.</returns>
    private bool ShouldIgnoreCargoCollision(Collider collider) {
        // </chatgpt>
        if (collider == null) {
            return true;
        }

        if (collider.transform.IsChildOf(transform.root)) {
            return true;
        }

        // <chatgpt>
        // Redundant while DronePickupZone parents the carried object to the drone.
        // The preceding root hierarchy check already excludes its colliders.
        // if (pickupZone.CarriedObject != null && collider.transform.IsChildOf(pickupZone.CarriedObject.transform)) {
        //     return true;
        // }
        // </chatgpt>

        return false;
    }

    // <chatgpt>
    /// <summary>
    /// Returns the absolute value of each component, so scaled collider extents remain nonnegative.
    /// </summary>
    /// <param name="value">The vector to convert.</param>
    private Vector3 AbsVector(Vector3 value) {
        // </chatgpt>
        return new Vector3(Mathf.Abs(value.x), Mathf.Abs(value.y), Mathf.Abs(value.z));
    }
}
