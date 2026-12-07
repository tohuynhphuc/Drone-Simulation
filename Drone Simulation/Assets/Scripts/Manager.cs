using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class Manager : MonoBehaviour
{
    public static Manager Instance
    {
        get;
        private set;
    }

    // ============================================================
    // PACKAGE / DROP ZONE
    // ============================================================

    [Header("Packages")]
    [SerializeField]
    private GameObject packagesParent;

    [SerializeField]
    private GameObject dropZonesParent;

    // ============================================================
    // ROS
    // ============================================================

    [Header("ROS")]
    [SerializeField]
    private bool useROS = true;

    [SerializeField]
    private bool enableAutomaticPackageSorting = false;

    // ============================================================
    // DRONE
    // ============================================================

    [Header("Drone")]
    [SerializeField]
    private Transform drone;

    [SerializeField]
    private MoveToPointPublisher moveToPointPublisher;

    [SerializeField]
    private DronePickupZone pickupZone;

    // ============================================================
    // A*
    // ============================================================

    [Header("A* Navigation")]
    [SerializeField]
    private AStarGoalPublisher aStarGoalPublisher;

    [SerializeField]
    private PathDoneSubscriber pathDoneSubscriber;

    // ============================================================
    // SETTINGS
    // ============================================================

    [Header("Navigation Settings")]

    [SerializeField]
    public float pickupHoverHeight = 0.4f;

    [SerializeField]
    private float cruiseAltitude = 2.0f;

    [SerializeField]
    private float arrivalDistance = 0.35f;

    [SerializeField]
    private float verticalArrivalDistance = 0.15f;

    [SerializeField]
    private float altitudeArrivalDistance = 0.10f;

    [SerializeField]
    private float settleTime = 0.5f;

    [SerializeField]
    private float navigationTimeout = 60f;

    [SerializeField]
    private float dropReleaseHeight = 0.20f;

    private bool stageFailed = false;
    private bool deliverySucceeded = false;

    public bool UseROS
    {
        get
        {
            return useROS;
        }

        set
        {
            useROS = value;
        }
    }

    // ============================================================
    // INITIALIZATION
    // ============================================================

    private void Awake()
    {
        if (
            Instance != null &&
            Instance != this
        )
        {
            Destroy(
                gameObject
            );

            return;
        }

        Instance =
            this;

        DontDestroyOnLoad(
            gameObject
        );

        if (aStarGoalPublisher == null)
        {
            aStarGoalPublisher =
                GetComponent<AStarGoalPublisher>();
        }

        if (pathDoneSubscriber == null)
        {
            pathDoneSubscriber =
                GetComponent<PathDoneSubscriber>();
        }
    }

    private void Start()
    {
        if (
            useROS &&
            enableAutomaticPackageSorting
        )
        {
            StartCoroutine(
                DeliveryTest()
            );
        }
    }

    // ============================================================
    // MULTI-PACKAGE DELIVERY TEST
    // ============================================================

    private IEnumerator DeliveryTest()
    {
        if (!ValidateReferences())
        {
            yield break;
        }

        moveToPointPublisher.ClearTarget();

        PackageSpawner spawner =
            packagesParent.GetComponent<PackageSpawner>();

        if (spawner == null)
        {
            Debug.LogError("PackageSpawner not found.");
            yield break;
        }

        Debug.Log("Waiting for packages...");

        yield return new WaitUntil(
            () => packagesParent.transform.childCount >= spawner.numberOfSpawns
        );

        // Snapshot the packages before pickup detaches them from packagesParent.
        List<Transform> pendingPackages = new List<Transform>();

        foreach (Transform child in packagesParent.transform)
        {
            if (
                child != null &&
                child.GetComponent<Pickupable>() != null
            )
            {
                pendingPackages.Add(child);
            }
        }

        if (pendingPackages.Count == 0)
        {
            Debug.LogError("No packages spawned.");
            yield break;
        }

        Debug.Log(
            "Starting delivery queue: " +
            pendingPackages.Count +
            " packages."
        );

        int deliveredCount = 0;

        for (int i = 0; i < pendingPackages.Count; i++)
        {
            Transform targetPackage = pendingPackages[i];

            if (targetPackage == null)
            {
                Debug.LogWarning(
                    "Skipping a package that no longer exists."
                );

                continue;
            }

            Debug.Log(
                "===== DELIVERY " +
                (i + 1) +
                "/" +
                pendingPackages.Count +
                " ====="
            );

            Debug.Log(
                "Selected package: " +
                targetPackage.name
            );

            deliverySucceeded = false;

            yield return StartCoroutine(
                PickupAndDeliverWithAStar(targetPackage)
            );

            moveToPointPublisher.ClearTarget();

            if (!deliverySucceeded)
            {
                Debug.LogError(
                    "Delivery failed for " +
                    targetPackage.name +
                    ". Stopping queue."
                );

                yield break;
            }

            deliveredCount++;

            Debug.Log(
                "Delivery completed: " +
                deliveredCount +
                "/" +
                pendingPackages.Count
            );

            // Brief pause between deliveries.
            yield return new WaitForSeconds(1f);
        }

        Debug.Log("=================================");
        Debug.Log("ALL A* DELIVERIES FINISHED");
        Debug.Log("Successfully delivered: " + deliveredCount);
        Debug.Log("=================================");
    }

    // ============================================================
    // FULL MISSION
    // ============================================================

    private IEnumerator PickupAndDeliverWithAStar(
        Transform targetPackage)
    {
        deliverySucceeded = false;

        if (targetPackage == null)
        {
            yield break;
        }

        Pickupable targetPickupable =
            targetPackage.GetComponent<Pickupable>();

        if (targetPickupable == null)
        {
            Debug.LogError(
                "Selected package has no Pickupable."
            );

            yield break;
        }

        // ========================================================
        // 1. A* TO PACKAGE
        // ========================================================

        Debug.Log(
            "===== A* NAVIGATING TO PACKAGE ====="
        );

        Vector3 packageCruiseTarget =
            new Vector3(
                targetPackage.position.x,
                cruiseAltitude,
                targetPackage.position.z
            );

        yield return StartCoroutine(
            NavigateWithAStar(
                packageCruiseTarget,
                "package"
            )
        );

        if (stageFailed)
        {
            yield break;
        }

        Debug.Log(
            "A* reached position above package."
        );

        // ========================================================
        // 2. PRECISION PICKUP APPROACH
        // ========================================================

        Debug.Log(
            "Moving pickup zone directly over package."
        );

        float startTime =
            Time.time;

        float lastGoalUpdate =
            -1f;

        // Keep correcting position until the actual target
        // enters the actual PickupZone trigger.

        while (
            !pickupZone.IsObjectInRange(
                targetPickupable
            )
        )
        {
            if (targetPackage == null)
            {
                moveToPointPublisher.ClearTarget();

                Debug.LogError(
                    "Target package disappeared."
                );

                yield break;
            }

            // Recalculate because pickup-zone offset can change
            // slightly when the drone rotates.

            if (
                lastGoalUpdate < 0f ||
                Time.time - lastGoalUpdate >= 0.25f
            )
            {
                Vector3 pickupPosition =
                    GetDronePositionForPickup(
                        targetPackage.position
                    );

                Debug.Log(
                    "Drone pickup target: " +
                    pickupPosition
                );

                // IMPORTANT:
                // persistent goal, not one-shot PublishGoal().
                moveToPointPublisher.SetFixedGoal(
                    pickupPosition
                );

                lastGoalUpdate =
                    Time.time;
            }

            if (
                Time.time - startTime >
                navigationTimeout
            )
            {
                moveToPointPublisher.ClearTarget();

                Debug.LogError(
                    "Pickup approach timed out. " +
                    "Target package never entered pickup zone."
                );

                yield break;
            }

            yield return null;
        }

        // Stop direct commands immediately.
        moveToPointPublisher.ClearTarget();

        Debug.Log(
            "TARGET PACKAGE IS INSIDE PICKUP ZONE."
        );

        yield return new WaitForSeconds(
            0.15f
        );

        // ========================================================
        // 3. PICKUP
        // ========================================================

        bool pickedUp =
            pickupZone.Pickup(
                targetPickupable
            );

        if (
            !pickedUp ||
            pickupZone.CarriedObject == null
        )
        {
            Debug.LogError(
                "Pickup failed even though target " +
                "entered PickupZone."
            );

            yield break;
        }

        Pickupable carriedPackage =
            pickupZone.CarriedObject;

        GameObject actualPackage =
            carriedPackage.gameObject;

        Debug.Log(
            "===== PICKUP SUCCESS ====="
        );

        Debug.Log(
            "Picked up: " +
            actualPackage.name +
            " type=" +
            carriedPackage.packageType
        );

        yield return new WaitForSeconds(
            0.20f
        );

        // ========================================================
        // 4. FIND DROP ZONE
        // ========================================================

        DropZone dropZone =
            FindDropZone(
                carriedPackage.packageType
            );

        if (dropZone == null)
        {
            Debug.LogError(
                "No matching drop zone for " +
                carriedPackage.packageType
            );

            pickupZone.Drop();

            yield break;
        }

        Debug.Log(
            "Matching drop zone: " +
            dropZone.name
        );

        // ========================================================
        // 5. RISE TO CRUISE ALTITUDE
        // ========================================================

        yield return StartCoroutine(
            RiseToCruiseAltitude(
                "after pickup"
            )
        );

        if (stageFailed)
        {
            yield break;
        }

        // ========================================================
        // 6. A* TO DROP ZONE
        // ========================================================

        Vector3 dropCruiseTarget =
            new Vector3(
                dropZone.transform.position.x,
                cruiseAltitude,
                dropZone.transform.position.z
            );

        Debug.Log(
            "===== A* NAVIGATING TO DROP ZONE ====="
        );

        yield return StartCoroutine(
            NavigateWithAStar(
                dropCruiseTarget,
                "drop zone"
            )
        );

        if (stageFailed)
        {
            yield break;
        }

        Debug.Log(
            "A* reached position above drop zone."
        );

        // ========================================================
        // 7. PRECISION DROP APPROACH
        // ========================================================

        Vector3 desiredPackagePosition =
            dropZone.transform.position +
            Vector3.up * dropReleaseHeight;

        Vector3 dropDronePosition =
            GetDronePositionForPickup(
                desiredPackagePosition
            );

        Debug.Log(
            "Descending to drop zone."
        );

        yield return StartCoroutine(
            MoveDirectTo(
                dropDronePosition,
                "drop position"
            )
        );

        if (stageFailed)
        {
            yield break;
        }

        yield return new WaitForSeconds(
            settleTime
        );

        // ========================================================
        // 8. DROP
        // ========================================================

        Debug.Log(
            "Dropping package..."
        );

        pickupZone.Drop();

        Debug.Log(
            "===== DELIVERY SUCCESS ====="
        );

        Debug.Log(
            actualPackage.name +
            " delivered to " +
            dropZone.name
        );

        yield return new WaitForSeconds(
            settleTime
        );

        // ========================================================
        // 9. RISE AFTER DROP
        // ========================================================

        yield return StartCoroutine(
            RiseToCruiseAltitude(
                "after drop"
            )
        );

        if (stageFailed)
        {
            yield break;
        }

        moveToPointPublisher.ClearTarget();

        Debug.Log(
            "Drone ready at cruise altitude."
        );

        // The mission is only marked successful after
        // the drone has completed its post-drop rise.
        deliverySucceeded = true;
    }

    // ============================================================
    // A* NAVIGATION
    // ============================================================

    private IEnumerator NavigateWithAStar(
        Vector3 targetPosition,
        string targetName)
    {
        stageFailed =
            false;

        // Prevent Unity direct controller from fighting
        // path_follower.
        moveToPointPublisher.ClearTarget();

        pathDoneSubscriber.ResetPathDone();

        Debug.Log(
            "Sending A* goal to " +
            targetName +
            ": " +
            targetPosition
        );

        aStarGoalPublisher.PublishGoal(
            targetPosition
        );

        float startTime =
            Time.time;

        while (
            !pathDoneSubscriber.PathDone
        )
        {
            if (
                Time.time - startTime >
                navigationTimeout
            )
            {
                Debug.LogError(
                    "A* navigation to " +
                    targetName +
                    " timed out."
                );

                stageFailed =
                    true;

                yield break;
            }

            yield return null;
        }

        Debug.Log(
            "A* path to " +
            targetName +
            " completed."
        );
    }

    // ============================================================
    // VERTICAL RISE
    // ============================================================

    private IEnumerator RiseToCruiseAltitude(
        string stageName)
    {
        stageFailed =
            false;

        moveToPointPublisher.ClearTarget();

        Vector3 risePosition =
            new Vector3(
                drone.position.x,
                cruiseAltitude,
                drone.position.z
            );

        Debug.Log(
            "Rising to cruise altitude " +
            stageName +
            "..."
        );

        // Persistent direct goal.
        moveToPointPublisher.SetFixedGoal(
            risePosition
        );

        float startTime =
            Time.time;

        // For a rise, altitude is what matters.
        while (
            Mathf.Abs(
                drone.position.y -
                cruiseAltitude
            ) > altitudeArrivalDistance
        )
        {
            if (
                Time.time - startTime >
                navigationTimeout
            )
            {
                moveToPointPublisher.ClearTarget();

                Debug.LogError(
                    "Rise timed out. " +
                    "Current altitude=" +
                    drone.position.y
                );

                stageFailed =
                    true;

                yield break;
            }

            yield return null;
        }

        // IMPORTANT:
        // stop persistent publishing immediately after arrival.
        moveToPointPublisher.ClearTarget();

        Debug.Log(
            "Cruise altitude reached: " +
            drone.position.y
        );

        yield return new WaitForSeconds(
            settleTime
        );
    }

    // ============================================================
    // DIRECT PRECISION MOVEMENT
    // ============================================================

    private IEnumerator MoveDirectTo(
        Vector3 targetPosition,
        string stageName)
    {
        stageFailed =
            false;

        moveToPointPublisher.ClearTarget();

        // Keep publishing until actual arrival.
        moveToPointPublisher.SetFixedGoal(
            targetPosition
        );

        float startTime =
            Time.time;

        while (
            !IsDroneAtPosition(
                targetPosition
            )
        )
        {
            if (
                Time.time - startTime >
                navigationTimeout
            )
            {
                moveToPointPublisher.ClearTarget();

                Debug.LogError(
                    "Direct movement to " +
                    stageName +
                    " timed out."
                );

                stageFailed =
                    true;

                yield break;
            }

            yield return null;
        }

        // Stop persistent command immediately.
        moveToPointPublisher.ClearTarget();

        Debug.Log(
            "Reached " +
            stageName +
            "."
        );
    }

    // ============================================================
    // POSITION CHECK
    // ============================================================

    private bool IsDroneAtPosition(
        Vector3 targetPosition)
    {
        Vector2 droneHorizontal =
            new Vector2(
                drone.position.x,
                drone.position.z
            );

        Vector2 targetHorizontal =
            new Vector2(
                targetPosition.x,
                targetPosition.z
            );

        float horizontalDistance =
            Vector2.Distance(
                droneHorizontal,
                targetHorizontal
            );

        float verticalDistance =
            Mathf.Abs(
                drone.position.y -
                targetPosition.y
            );

        return
            horizontalDistance <= arrivalDistance &&
            verticalDistance <= verticalArrivalDistance;
    }

    // ============================================================
    // PICKUP-ZONE ALIGNMENT
    // ============================================================

    private Vector3 GetDronePositionForPickup(
        Vector3 desiredPickupZonePosition)
    {
        Vector3 pickupZoneOffset =
            pickupZone.transform.position -
            drone.position;

        return
            desiredPickupZonePosition -
            pickupZoneOffset;
    }

    // ============================================================
    // DROP ZONE LOOKUP
    // ============================================================

    private DropZone FindDropZone(
        PackageType packageType)
    {
        foreach (
            Transform child in dropZonesParent.transform
        )
        {
            DropZone dropZone =
                child.GetComponent<DropZone>();

            if (
                dropZone != null &&
                dropZone.packageType == packageType
            )
            {
                return dropZone;
            }
        }

        return null;
    }

    // ============================================================
    // VALIDATION
    // ============================================================

    private bool ValidateReferences()
    {
        if (packagesParent == null)
        {
            Debug.LogError(
                "Packages Parent is not assigned."
            );

            return false;
        }

        if (dropZonesParent == null)
        {
            Debug.LogError(
                "Drop Zones Parent is not assigned."
            );

            return false;
        }

        if (drone == null)
        {
            Debug.LogError(
                "Drone is not assigned."
            );

            return false;
        }

        if (moveToPointPublisher == null)
        {
            Debug.LogError(
                "Move To Point Publisher is not assigned."
            );

            return false;
        }

        if (pickupZone == null)
        {
            Debug.LogError(
                "Pickup Zone is not assigned."
            );

            return false;
        }

        if (aStarGoalPublisher == null)
        {
            Debug.LogError(
                "A Star Goal Publisher is missing."
            );

            return false;
        }

        if (pathDoneSubscriber == null)
        {
            Debug.LogError(
                "Path Done Subscriber is missing."
            );

            return false;
        }

        return true;
    }
}
