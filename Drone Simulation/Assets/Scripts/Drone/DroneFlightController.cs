using RosMessageTypes.Geometry;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using TMPro;

public class DroneFlightController : MonoBehaviour
{

    [Header("Horizontal Movement")]
    [SerializeField] private float maxHorizontalSpeed = 3f;
    [SerializeField] private float tiltStrength = 8f;
    [SerializeField] private float maxTiltAngle = 20f;

    [Header("Horizontal Position Hold")]
    [SerializeField] private float positionHoldGain = 1.5f;
    [SerializeField] private float maxHoldSpeed = 0.5f;
    [SerializeField] private float holdTiltStrength = 12f;
    [SerializeField] private float holdRotationSpeed = 8f;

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

    [Header("Flight Statistics")]
    [SerializeField] private TMP_Text flightStatisticsLabel;
    [SerializeField] private float stopSpeedThreshold = 0.02f;
    [SerializeField] private float stopConfirmationTime = 0.2f;

    private ROSConnection ros;
    private ArticulationBody body;
    private TwistMsg command;

    private float totalMass;
    private float targetYaw;
    private float lastCommandTime;
    private ulong lastCommandStamp;
    private ulong brakeStamp;

    private bool isHoldingPosition;
    private Vector2 holdPosition;

    public bool IsEmergencyBraking { get; private set; }

    private float previousHorizontalSpeed;
    private bool wasCommandActive;
    private bool measuringStop;
    private float stopStartTime;
    private float stopCandidateTime = -1f;
    private float lastStoppingTime = -1f;

    private void Start()
    {
        body = GetComponent<ArticulationBody>();
        if (!body.isRoot)
        {
            Debug.LogError("DroneFlightController must be attached to the root ArticulationBody!");
        }

        CalculateTotalMass();

        body.linearDamping = linearDamping;
        body.angularDamping = angularDamping;

        targetYaw = transform.eulerAngles.y;

        if (Manager.Instance.ModeROS != ROSConfiguration.MANUAL_LOCAL)
        {
            ros = ROSConnection.GetOrCreateInstance();
            ros.Subscribe<TwistStampedMsg>(ROSTopics.CommandVelocity, ReceiveStampedCommand);
            if (Manager.Instance.ModeROS == ROSConfiguration.AUTOMATIC_ROS)
            {
                ros.Subscribe<TwistStampedMsg>(ROSTopics.Resume, ReceiveResume);
            }
        }

        command = new TwistMsg();
        lastCommandTime = -999f;

        previousHorizontalSpeed = GetHorizontalSpeed();
    }

    /// <summary>
    /// Calculate total mass of drone from all drone parts.
    /// </summary>
    private void CalculateTotalMass()
    {
        ArticulationBody[] bodies = transform.root.GetComponentsInChildren<ArticulationBody>();

        totalMass = 0f;
        foreach (ArticulationBody part in bodies)
        {
            totalMass += part.mass;
        }
    }

    /// <summary>
    /// Receives the latest twist command and stores it.<br/>TODO: Should I check latest time before
    /// saving?
    /// </summary>
    /// <param name="message">Twist message</param>
    public void ReceiveCommand(TwistMsg message)
    {
        command = message;
        lastCommandTime = Time.time;
    }

    private ulong CommandStamp(TwistStampedMsg message)
    {
        return (ulong)message.header.stamp.sec * 1000000000UL + message.header.stamp.nanosec;
    }

    private void ReceiveStampedCommand(TwistStampedMsg message)
    {
        ulong stamp = CommandStamp(message);
        if (IsEmergencyBraking || stamp <= lastCommandStamp) return;
        lastCommandStamp = stamp;
        ReceiveCommand(message.twist);
    }

    private void ReceiveResume(TwistStampedMsg message)
    {
        ulong stamp = CommandStamp(message);
        if (!IsEmergencyBraking || stamp <= brakeStamp || stamp <= lastCommandStamp) return;

        // Install the detour command before releasing the brake. Discard older buffered commands.
        lastCommandStamp = stamp;
        ReceiveCommand(message.twist);
        ResumeMovement();
    }

    public void EmergencyBrake()
    {
        IsEmergencyBraking = true;
        brakeStamp = (ulong)System.DateTimeOffset.UtcNow.ToUnixTimeMilliseconds() * 1000000UL;
        command = new TwistMsg();
        lastCommandTime = -999f;
        targetYaw = transform.eulerAngles.y;
    }

    public void ResumeMovement()
    {
        if (!IsEmergencyBraking) return;
        IsEmergencyBraking = false;
        Debug.Log("Emergency brake released.");
    }

    private void FixedUpdate()
    {
        float forwardCommand = 0f;
        float sidewaysCommand = 0f;
        float verticalCommand = 0f;
        float yawCommand = 0f;

        if (!IsEmergencyBraking && Time.time - lastCommandTime <= commandTimeout)
        {
            forwardCommand = Mathf.Clamp((float)command.linear.x, -1f, 1f);
            sidewaysCommand = Mathf.Clamp((float)command.linear.y, -1f, 1f);
            verticalCommand = Mathf.Clamp((float)command.linear.z, -1f, 1f);
            yawCommand = Mathf.Clamp((float)-command.angular.z, -1f, 1f);
        }

        Vector2 horizontalCommand = Vector2.ClampMagnitude(new Vector2(forwardCommand, sidewaysCommand), 1f);
        forwardCommand = horizontalCommand.x;
        sidewaysCommand = horizontalCommand.y;

        UpdateFlightStatistics(forwardCommand, sidewaysCommand, verticalCommand, yawCommand);

        float currentYaw = transform.eulerAngles.y;
        Quaternion yawRotation = Quaternion.Euler(0f, currentYaw, 0f);
        Vector2 targetHorizontalVelocity = GetTargetHorizontalVelocity(horizontalCommand, yawRotation);

        ControlRotation(targetHorizontalVelocity, yawCommand, currentYaw, yawRotation);
        ControlThrust(verticalCommand);
    }

    /// <summary>
    /// Returns the target forward and left velocities in m/s. A zero horizontal command
    /// captures a fixed world-space hold position until movement is requested again.
    /// </summary>
    private Vector2 GetTargetHorizontalVelocity(Vector2 horizontalCommand, Quaternion yawRotation)
    {
        if (horizontalCommand.sqrMagnitude > 0f)
        {
            isHoldingPosition = false;
            return horizontalCommand * maxHorizontalSpeed;
        }

        Vector2 currentPosition = new Vector2(transform.position.x, transform.position.z);
        if (!isHoldingPosition)
        {
            holdPosition = currentPosition;
            isHoldingPosition = true;
        }

        Vector2 positionError = holdPosition - currentPosition;
        Vector2 correction = Vector2.ClampMagnitude(positionError * positionHoldGain, maxHoldSpeed);

        // Convert world XZ velocity into the drone's horizontal forward/left axes.
        Vector3 localCorrection = Quaternion.Inverse(yawRotation) * new Vector3(correction.x, 0f, correction.y);
        return new Vector2(localCorrection.z, -localCorrection.x);
    }

    private void ControlRotation(Vector2 targetHorizontalVelocity, float yawCommand, float currentYaw,
        Quaternion yawRotation)
    {
        // Use only yaw: pitch and roll must not mix vertical speed into horizontal feedback.
        Vector3 localVelocity = Quaternion.Inverse(yawRotation) * body.velocity;
        Vector2 currentHorizontalVelocity = new Vector2(localVelocity.z, -localVelocity.x);
        Vector2 velocityError = targetHorizontalVelocity - currentHorizontalVelocity;

        float effectiveTiltStrength = isHoldingPosition ? holdTiltStrength : tiltStrength;
        float targetPitch = Mathf.Clamp(velocityError.x * effectiveTiltStrength, -maxTiltAngle, maxTiltAngle);
        float targetRoll = Mathf.Clamp(velocityError.y * effectiveTiltStrength, -maxTiltAngle, maxTiltAngle);

        targetYaw += yawCommand * maxYawRate * Time.fixedDeltaTime;

        // Keep the yaw response independent of the faster pitch/roll response during braking.
        float newYaw = Mathf.LerpAngle(currentYaw, targetYaw, rotationSpeed * Time.fixedDeltaTime);
        Quaternion currentTilt = Quaternion.Inverse(yawRotation) * transform.rotation;
        Quaternion targetTilt = Quaternion.Euler(targetPitch, 0f, targetRoll);
        float effectiveRotationSpeed = isHoldingPosition ? holdRotationSpeed : rotationSpeed;
        Quaternion newTilt = Quaternion.Slerp(currentTilt, targetTilt, effectiveRotationSpeed * Time.fixedDeltaTime);
        Quaternion newRotation = Quaternion.Euler(0f, newYaw, 0f) * newTilt;

        body.TeleportRoot(transform.position, newRotation);

        /*
         * We are directly controlling attitude, so don't allow leftover angular physics to fight
         * against us.
         */
        body.angularVelocity = Vector3.zero;
    }

    /// <summary>
    /// Applies thrust to counter gravity and correct the vertical velocity error. Tilting the drone
    /// also gives the thrust a horizontal component.
    /// </summary>
    /// <param name="verticalCommand">Normalized upward movement command.</param>
    private void ControlThrust(float verticalCommand)
    {
        float targetVerticalSpeed = verticalCommand * maxVerticalSpeed;

        if (targetVerticalSpeed < 0f && CargoIsNearGround())
        {
            targetVerticalSpeed = 0f;

            Vector3 velocity = body.velocity;

            if (velocity.y < 0f)
            {
                velocity.y = 0f;
                body.velocity = velocity;
            }
        }

        float verticalError = targetVerticalSpeed - body.velocity.y;
        float weight = totalMass * Physics.gravity.magnitude;

        // When the drone tilts, transform.up is no longer completely vertical, so increase total
        // thrust to compensate.

        // 1 when they match (upright), 0 when orthogonal (sideway)
        float verticalRatio = Vector3.Dot(transform.up, Vector3.up);
        // drone can only tilt by 60deg
        verticalRatio = Mathf.Clamp(verticalRatio, 0.4f, 1f);

        float hoverForce = weight / verticalRatio;
        float verticalCorrection = verticalError * verticalStrength * totalMass;
        float totalThrust = hoverForce + verticalCorrection;
        totalThrust = Mathf.Max(0f, totalThrust);

        /*
         * Thrust always points out the top of the drone. When the drone tilts, this naturally
         * creates horizontal movement.
         */
        body.AddForce(transform.up * totalThrust);
    }

    /// <summary>
    /// Returns the drone's horizontal speed, ignoring vertical movement.
    /// </summary>
    private float GetHorizontalSpeed()
    {
        Vector3 velocity = body.velocity;
        return new Vector2(velocity.x, velocity.z).magnitude;
    }

    /// <summary>
    /// Measures horizontal speed, acceleration and stopping time.
    /// </summary>
    private void UpdateFlightStatistics(float forwardCommand, float sidewaysCommand,
        float verticalCommand, float yawCommand)
    {
        float horizontalSpeed = GetHorizontalSpeed();
        float acceleration = (horizontalSpeed - previousHorizontalSpeed) / Time.fixedDeltaTime;

        previousHorizontalSpeed = horizontalSpeed;

        bool commandActive = forwardCommand != 0f
            || sidewaysCommand != 0f
            || verticalCommand != 0f
            || yawCommand != 0f;

        UpdateStoppingTime(commandActive, horizontalSpeed);

        if (flightStatisticsLabel == null)
        {
            return;
        }

        string stoppingTimeText = measuringStop
            ? $"{Time.fixedTime - stopStartTime:F2} s (measuring)"
            : "-";

        string lastStoppingTimeText = lastStoppingTime >= 0f
            ? $"{lastStoppingTime:F2} s"
            : "-";

        flightStatisticsLabel.text =
            $"Speed: {horizontalSpeed:F2} m/s\n" +
            $"Acceleration: {acceleration:+0.00;-0.00;0.00} m/s²\n" +
            $"Stopping time: {stoppingTimeText}\n" +
            $"Last stopping time: {lastStoppingTimeText}";
    }

    /// <summary>
    /// Measures the time from releasing all movement commands until the drone stops.
    /// </summary>
    private void UpdateStoppingTime(bool commandActive, float horizontalSpeed)
    {
        if (commandActive)
        {
            measuringStop = false;
            stopCandidateTime = -1f;
        }
        else if (wasCommandActive)
        {
            measuringStop = true;
            stopStartTime = Time.fixedTime;
            stopCandidateTime = -1f;
        }

        wasCommandActive = commandActive;

        if (!measuringStop)
        {
            return;
        }

        if (horizontalSpeed > stopSpeedThreshold)
        {
            stopCandidateTime = -1f;
            return;
        }

        if (stopCandidateTime < 0f)
        {
            stopCandidateTime = Time.fixedTime;
        }

        if (Time.fixedTime - stopCandidateTime >= stopConfirmationTime)
        {
            lastStoppingTime = stopCandidateTime - stopStartTime;
            measuringStop = false;
        }
    }

    /// <summary>
    /// Checks for objects overlapping the carried box or within its downward clearance.
    /// </summary>
    /// <returns>True if an obstacle overlaps the cargo or is detected immediately below
    /// it.</returns>
    private bool CargoIsNearGround()
    {
        if (pickupZone == null || !pickupZone.IsCarrying)
            return false;

        BoxCollider proxy = pickupZone.CarriedCollider;

        if (proxy == null)
            return false;

        Vector3 center = proxy.transform.TransformPoint(proxy.center);
        Vector3 halfExtents = Vector3.Scale(proxy.size * 0.5f, AbsVector(proxy.transform.lossyScale));
        Collider[] overlaps = Physics.OverlapBox(center, halfExtents, proxy.transform.rotation, ~0,
            QueryTriggerInteraction.Ignore);

        foreach (Collider collider in overlaps)
        {
            if (ShouldIgnoreCargoCollision(collider))
            {
                continue;
            }
            return true;
        }

        RaycastHit[] hits = Physics.BoxCastAll(center, halfExtents, Vector3.down, proxy.transform.rotation,
            cargoGroundClearance, ~0, QueryTriggerInteraction.Ignore);

        foreach (RaycastHit hit in hits)
        {
            if (ShouldIgnoreCargoCollision(hit.collider))
            {
                continue;
            }

            return true;
        }

        return false;
    }

    /// <summary>
    /// Filters missing colliders and colliders belonging to the drone hierarchy.
    /// </summary>
    /// <param name="collider">The collider returned by an overlap or box cast.</param>
    /// <returns>True if the collider should not obstruct cargo movement.</returns>
    private bool ShouldIgnoreCargoCollision(Collider collider)
    {
        if (collider == null)
        {
            return true;
        }

        if (collider.transform.IsChildOf(transform.root))
        {
            return true;
        }

        return false;
    }

    private Vector3 AbsVector(Vector3 value)
    {
        return new Vector3(Mathf.Abs(value.x), Mathf.Abs(value.y), Mathf.Abs(value.z));
    }
}
