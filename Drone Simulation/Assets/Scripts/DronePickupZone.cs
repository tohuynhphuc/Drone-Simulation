using System.Collections.Generic;
using UnityEngine;

public class DronePickupZone : MonoBehaviour
{
    [SerializeField] private BoxCollider pickupZone;
    [SerializeField] private ArticulationBody droneBody;

    private KeyCode pickupKey = KeyCode.F;

    private readonly HashSet<Pickupable> nearbyObjects =
        new HashSet<Pickupable>();

    private Pickupable carriedObject;
    private BoxCollider carriedCollider;


    public bool IsCarrying
    {
        get { return carriedObject != null; }
    }


    public Pickupable CarriedObject
    {
        get { return carriedObject; }
    }


    public BoxCollider CarriedCollider
    {
        get { return carriedCollider; }
    }


    private void Update()
    {
        if (Input.GetKeyDown(pickupKey))
        {
            if (carriedObject == null)
            {
                Pickup();
            }
            else
            {
                Drop();
            }
        }
    }


    // ------------------------------------------------------------
    // Check whether a SPECIFIC package is inside pickup trigger
    // ------------------------------------------------------------

    public bool IsObjectInRange(Pickupable target)
    {
        if (target == null)
        {
            return false;
        }

        return nearbyObjects.Contains(target);
    }


    // ------------------------------------------------------------
    // Manual pickup:
    // choose closest available package
    // ------------------------------------------------------------

    public bool Pickup()
    {
        if (carriedObject != null)
        {
            return false;
        }

        Pickupable closestObject = null;
        float closestDistance = float.MaxValue;

        foreach (Pickupable candidate in nearbyObjects)
        {
            if (candidate == null)
            {
                continue;
            }

            float distance =
                Vector3.Distance(
                    transform.position,
                    candidate.transform.position
                );

            if (distance < closestDistance)
            {
                closestDistance = distance;
                closestObject = candidate;
            }
        }

        if (closestObject == null)
        {
            Debug.Log(
                "No object close enough to pick up."
            );

            return false;
        }

        return Pickup(closestObject);
    }


    // ------------------------------------------------------------
    // Automatic pickup:
    // Manager specifies EXACT package
    // ------------------------------------------------------------

    public bool Pickup(Pickupable target)
    {
        if (target == null)
        {
            Debug.LogWarning(
                "Pickup target is null."
            );

            return false;
        }


        if (carriedObject != null)
        {
            Debug.LogWarning(
                "Drone is already carrying a package."
            );

            return false;
        }


        if (!nearbyObjects.Contains(target))
        {
            Debug.LogWarning(
                "Target package is not inside pickup zone: "
                + target.name
            );

            return false;
        }


        carriedObject = target;

        nearbyObjects.Remove(target);


        Rigidbody objectBody =
            carriedObject.GetComponent<Rigidbody>();

        carriedCollider =
            carriedObject.GetComponent<BoxCollider>();


        if (objectBody != null)
        {
            objectBody.velocity =
                Vector3.zero;

            objectBody.angularVelocity =
                Vector3.zero;

            objectBody.useGravity =
                false;

            objectBody.isKinematic =
                true;
        }


        if (carriedCollider != null)
        {
            carriedCollider.enabled =
                false;
        }


        carriedObject.transform.SetParent(
            transform
        );

        carriedObject.transform.localPosition =
            Vector3.zero;

        carriedObject.transform.localRotation =
            Quaternion.identity;


        Debug.Log(
            "Picked up: "
            + carriedObject.name
        );


        return true;
    }


    // ------------------------------------------------------------
    // DROP
    // ------------------------------------------------------------

    public void Drop()
    {
        if (carriedObject == null)
        {
            return;
        }


        Rigidbody objectBody =
            carriedObject.GetComponent<Rigidbody>();


        carriedObject.transform.SetParent(
            null
        );


        if (carriedCollider != null)
        {
            carriedCollider.enabled =
                true;
        }


        if (objectBody != null)
        {
            objectBody.isKinematic =
                false;

            objectBody.useGravity =
                true;


            if (droneBody != null)
            {
                objectBody.velocity =
                    droneBody.velocity;
            }
        }


        Debug.Log(
            "Dropped: "
            + carriedObject.name
        );


        carriedObject =
            null;

        carriedCollider =
            null;
    }


    // ------------------------------------------------------------
    // TRIGGER
    // ------------------------------------------------------------

    private void OnTriggerEnter(Collider other)
    {
        Pickupable pickupObject =
            other.GetComponentInParent<Pickupable>();


        if (pickupObject == null)
        {
            return;
        }


        if (carriedObject == pickupObject)
        {
            return;
        }


        nearbyObjects.Add(
            pickupObject
        );


        Debug.Log(
            "Object ENTERED pickup range: "
            + pickupObject.name
        );
    }


    private void OnTriggerExit(Collider other)
    {
        Pickupable pickupObject =
            other.GetComponentInParent<Pickupable>();


        if (pickupObject == null)
        {
            return;
        }


        nearbyObjects.Remove(
            pickupObject
        );


        Debug.Log(
            "Object LEFT pickup range: "
            + pickupObject.name
        );
    }
}
