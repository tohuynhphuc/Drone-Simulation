using System.Collections;
using System.Collections.Generic;
using UnityEngine;


[RequireComponent(typeof(LineRenderer))]
public class DroneTrajectory : MonoBehaviour
{

    [SerializeField] private LineRenderer lineRenderer;
    [SerializeField] private float lineWidth = 0.08f;
    [SerializeField] private float timeBetweenSnapshots = 0.5f;
    [SerializeField] private Transform drone;

    private float timer = 0f;

    private void Start()
    {
        ConfigureLineRenderer();
    }

    private void ConfigureLineRenderer()
    {
        lineRenderer.startWidth = lineWidth;
        lineRenderer.endWidth = lineWidth;
        lineRenderer.positionCount = 0;
    }

    private void Update()
    {
        timer += Time.deltaTime;
        if (timer > timeBetweenSnapshots)
        {
            timer = 0;
            int count = lineRenderer.positionCount;
            lineRenderer.positionCount = count + 1;
            Vector3 pos = drone.position;
            lineRenderer.SetPosition(count, pos);
        }
    }
}
