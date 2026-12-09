using System.Collections;
using UnityEngine;

public class PackageSpawner : MonoBehaviour {

    [Header("Spawn Area")]
    [SerializeField] private float halfWidth = 5f;
    [SerializeField] private float halfLength = 5f;
    [SerializeField] private float halfHeight = 1f;

    [Header("Spawn Settings")]
    [SerializeField] public int numberOfSpawns = 40;
    [SerializeField] private Pickupable packagePrefab;

    private readonly PackageType[] allowedPackageTypes = {
        PackageType.RED, PackageType.GREEN, PackageType.BLUE, PackageType.PINK
    };

    private void Start() {
        StartCoroutine(SpawnPackages());
    }

    private IEnumerator SpawnPackages() {
        Vector3 originalPosition = transform.position;

        for (int i = 0; i < numberOfSpawns; i++) {
            GameObject package = Instantiate(packagePrefab.gameObject);
            package.transform.SetParent(transform);

            Vector3 randomOffset = new Vector3((Random.value * 2f - 1f) * halfWidth,
                    (Random.value * 2f - 1f) * halfHeight, (Random.value * 2f - 1f) * halfLength);
            package.transform.position = originalPosition + randomOffset;

            PackageType randomType = allowedPackageTypes[Random.Range(0, allowedPackageTypes.Length)];
            package.GetComponent<Pickupable>().SetPackagingType(randomType);

            yield return new WaitForSeconds(0.2f);
        }
    }
}
