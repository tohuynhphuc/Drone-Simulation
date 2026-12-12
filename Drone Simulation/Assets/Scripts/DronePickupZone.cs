using System.Collections.Generic;
using UnityEngine;

public class DronePickupZone : MonoBehaviour {

    [SerializeField] private BoxCollider pickupZone;
    [SerializeField] private ArticulationBody droneBody;

    private KeyCode pickupKey = KeyCode.F;

    private readonly HashSet<Pickupable> objectsInPickupZone = new HashSet<Pickupable>();

    private Pickupable carriedObject;
    private BoxCollider carriedCollider;

    public bool IsCarrying {
        get { return carriedObject != null; }
    }

    public Pickupable CarriedObject {
        get { return carriedObject; }
    }

    public BoxCollider CarriedCollider {
        get { return carriedCollider; }
    }

    private void Update() {
        if (Manager.Instance.ModeROS == ROSConfiguration.AUTOMATIC_ROS) return;
        if (Input.GetKeyDown(pickupKey)) {
            if (carriedObject == null) {
                Pickup();
            } else {
                Drop();
            }
        }
    }

    public bool IsObjectInRange(Pickupable target) {
        return objectsInPickupZone.Contains(target);
    }

    /// <summary>
    /// Finds the nearest pickupable object and picks it up.
    /// </summary>
    /// <returns>True if the object is picked up, false if nothing is able to be picked up.
    /// </returns>
    public bool Pickup() {
        Pickupable closestObject = null;
        float closestDistance = float.MaxValue;

        foreach (Pickupable candidate in objectsInPickupZone) {
            if (candidate == null) {
                continue;
            }

            float distance = Vector3.Distance(transform.position, candidate.transform.position);

            if (distance < closestDistance) {
                closestDistance = distance;
                closestObject = candidate;
            }
        }

        return Pickup(closestObject);
    }

    /// <summary>
    /// Picks up a pickupable object.
    /// </summary>
    /// <param name="target">The pickupable object</param>
    /// <returns>True if the object is picked up; False if the target is not a pickupable object or
    /// null, the drone is already carrying something, or the target is too far.</returns>
    public bool Pickup(Pickupable target) {
        if (target == null) {
            Debug.LogWarning("Pickup target is null.");
            return false;
        }

        if (carriedObject != null) {
            Debug.LogWarning("Drone is already carrying a package.");
            return false;
        }

        if (!objectsInPickupZone.Contains(target)) {
            Debug.LogWarning("Target package is not inside pickup zone: " + target.name);
            return false;
        }

        carriedObject = target;
        objectsInPickupZone.Remove(target);
        Rigidbody objectBody = carriedObject.GetComponent<Rigidbody>();
        carriedCollider = carriedObject.GetComponent<BoxCollider>();

        objectBody.velocity = Vector3.zero;
        objectBody.angularVelocity = Vector3.zero;
        objectBody.useGravity = false;
        objectBody.isKinematic = true;

        carriedCollider.enabled = false;
        carriedObject.transform.SetParent(transform);
        carriedObject.transform.localPosition = Vector3.zero;
        carriedObject.transform.localRotation = Quaternion.identity;

        Debug.Log("Picked up: " + carriedObject.name);
        return true;
    }

    /// <summary>
    /// If the drone is holding an object, drops it.
    /// </summary>
    public void Drop() {
        if (carriedObject == null) {
            return;
        }

        Rigidbody objectBody = carriedObject.GetComponent<Rigidbody>();
        carriedObject.transform.SetParent(null);

        carriedCollider.enabled = true;
        objectBody.isKinematic = false;
        objectBody.useGravity = true;
        objectBody.velocity = droneBody.velocity;

        Debug.Log("Dropped: " + carriedObject.name);

        carriedObject = null;
        carriedCollider = null;
    }

    /// <summary>
    /// Called when an object enters the pickup zone. If the other object is a pickupable object,
    /// add it to the list of pickupable objects.
    /// </summary>
    /// <param name="other">The other object</param>
    private void OnTriggerEnter(Collider other) {
        Pickupable pickupObject = other.GetComponentInParent<Pickupable>();

        if (pickupObject == null) return;
        if (carriedObject == pickupObject) return;

        objectsInPickupZone.Add(pickupObject);
    }

    /// <summary>
    /// Called when an object leaves the pickup zone. If the other object is a pickupable object,
    /// remove it from the list of pickupable objects.
    /// </summary>
    /// <param name="other">The other object</param>
    private void OnTriggerExit(Collider other) {
        Pickupable pickupObject = other.GetComponentInParent<Pickupable>();
        objectsInPickupZone.Remove(pickupObject);
    }

}
