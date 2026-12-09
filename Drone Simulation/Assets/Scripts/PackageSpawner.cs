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
    /// <summary>
    /// Delay time between each package spawn.
    /// </summary>
    [SerializeField] private float delayTime = 0.2f;

    /// <summary>
    /// Only these types of packages are allowed to spawn, due to some drop zones being out of reach
    /// for the current implementation.
    /// </summary>
    private readonly PackageType[] allowedPackageTypes = {
        PackageType.RED, PackageType.GREEN, PackageType.BLUE, PackageType.PINK
    };

    private void Start() {
        StartCoroutine(SpawnPackages());
    }

    /// <summary>
    /// The coroutine for spawning packages one by one.
    /// </summary>
    /// <returns></returns>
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

            yield return new WaitForSeconds(delayTime);
        }
    }
}
