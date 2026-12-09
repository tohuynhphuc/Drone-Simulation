using System.Collections;
using System.Collections.Generic;
using UnityEngine;

public class DropZone : MonoBehaviour {

    [SerializeField] public PackageType packageType;
    [SerializeField] private MeshRenderer meshRenderer;

    private void Start() {
        SetColor();
    }

    private void OnTriggerEnter(Collider other) {
        Pickupable box = other.GetComponent<Pickupable>();

        if (box == null) {
            return;
        }

        if (box.GetPackageType() == packageType) {
            Debug.Log("Correct box!");
        } else {
            Debug.Log("Wrong zone!");
        }
    }

    public void SetPackagingType(PackageType newPackageType) {
        packageType = newPackageType;
        SetColor();
    }

    private void SetColor() {
        Color color = Pickupable.GetColorFromPackageType(packageType);
        meshRenderer.material.color = new Color(color.r, color.g, color.b, 0.2f);
    }

    public PackageType GetPackageType() {
        return packageType;
    }
}
