using UnityEngine;

public class WarehouseMapGenerator : MonoBehaviour {

    [Header("Map")]
    public Vector2 mapSize = new Vector2(100f, 100f);
    public float cellSize = 0.5f;

    [Header("Flight")]
    public float flightAltitude = 2.0f;
    public float scanHeight = 0.5f;

    [Header("Safety")]
    public float safetyMargin = 0.5f;

    [Header("Detection")]
    public LayerMask obstacleMask;

    [Header("Debug")]
    public bool drawMapOutline = true;
    public bool drawFreeCells = true;
    public bool drawOccupiedCells = true;

    private bool[,] occupiedGrid;
    private int gridWidth;
    private int gridHeight;

    public bool[,] OccupiedGrid => occupiedGrid;
    public int GridWidth => gridWidth;
    public int GridHeight => gridHeight;

    public Vector3 MapOrigin => transform.position - new Vector3(mapSize.x / 2f, 0f, mapSize.y / 2f);

    private void Start() {
        GenerateMap();
    }

    /// <summary>
    /// Generates the raw occupancy grid. ROS applies navigation clearance.
    /// </summary>
    [ContextMenu("Generate Map")]
    public void GenerateMap() {
        gridWidth = Mathf.CeilToInt(mapSize.x / cellSize);
        gridHeight = Mathf.CeilToInt(mapSize.y / cellSize);

        occupiedGrid = new bool[gridWidth, gridHeight];

        ScanObstacles();
        // InflateObstacles(); // Inflation is handled by the ROS planner.

        Debug.Log($"Map generated: {gridWidth} x {gridHeight}, " +
            $"occupied cells: {CountOccupiedCells()}");
    }

    /// <summary>
    /// Scans each grid cell for obstacles at the configured flight altitude.
    /// </summary>
    private void ScanObstacles() {
        Vector3 halfExtents = new Vector3(cellSize * 0.45f, scanHeight / 2f, cellSize * 0.45f);

        for (int x = 0; x < gridWidth; x++) {
            for (int z = 0; z < gridHeight; z++) {
                occupiedGrid[x, z] = Physics.CheckBox(
                    GridToWorld(x, z), halfExtents, Quaternion.identity,
                    obstacleMask, QueryTriggerInteraction.Ignore);
            }
        }
    }

    private int CountOccupiedCells() {
        int occupiedCount = 0;

        foreach (bool occupied in occupiedGrid) {
            if (occupied) occupiedCount++;
        }

        return occupiedCount;
    }

    /// <summary>
    /// Expands all original occupied cells by the configured safety margin.
    /// </summary>
    private void InflateObstacles() {
        if (safetyMargin <= 0f) return;

        int safetyMarginRadiusInCells = Mathf.CeilToInt(safetyMargin / cellSize);
        bool[,] original = (bool[,])occupiedGrid.Clone();

        for (int x = 0; x < gridWidth; x++) {
            for (int z = 0; z < gridHeight; z++) {
                if (original[x, z]) {
                    InflateObstacle(x, z, safetyMarginRadiusInCells);
                }
            }
        }
    }

    /// <summary>
    /// Marks cells within a circular safety region around an obstacle as occupied.
    /// </summary>
    private void InflateObstacle(int x, int z, int safetyRadius) {
        for (int dx = -safetyRadius; dx <= safetyRadius; dx++) {
            for (int dz = -safetyRadius; dz <= safetyRadius; dz++) {
                // Skip cells outside of safety radius
                if (dx * dx + dz * dz > safetyRadius * safetyRadius)
                    continue;

                int nx = x + dx;
                int nz = z + dz;

                if (IsInsideGrid(nx, nz)) {
                    occupiedGrid[nx, nz] = true;
                }
            }
        }
    }

    private bool IsInsideGrid(int x, int z) {
        return x >= 0 && x < gridWidth && z >= 0 && z < gridHeight;
    }

    /// <summary>
    /// Converts grid coordinates to the world position of the cell center at the configured flight
    /// altitude.
    /// </summary>
    public Vector3 GridToWorld(int x, int z) {
        Vector3 origin = MapOrigin;

        return new Vector3(
            origin.x + (x + 0.5f) * cellSize,
            transform.position.y + flightAltitude,
            origin.z + (z + 0.5f) * cellSize);
    }

    /// <summary>
    /// Converts a world position to grid coordinates.
    /// </summary>
    /// <returns>True if the resulting coordinates are inside the grid.</returns>
    public bool WorldToGrid(Vector3 worldPosition, out int x, out int z) {
        Vector3 origin = MapOrigin;

        x = Mathf.FloorToInt((worldPosition.x - origin.x) / cellSize);
        z = Mathf.FloorToInt((worldPosition.z - origin.z) / cellSize);

        return IsInsideGrid(x, z);
    }

    /// <summary>
    /// Checks whether a cell is occupied. Invalid coordinates and an uninitialized grid are treated
    /// as occupied.
    /// </summary>
    public bool IsOccupied(int x, int z) {
        if (occupiedGrid == null || !IsInsideGrid(x, z)) {
            return true;
        }

        return occupiedGrid[x, z];
    }

    private void OnDrawGizmos() {
        if (drawMapOutline) DrawMapOutline();
        if (occupiedGrid != null) DrawGridCells();
    }

    private void DrawMapOutline() {
        Gizmos.color = Color.yellow;

        Vector3 center = new Vector3(
            transform.position.x,
            transform.position.y + flightAltitude,
            transform.position.z);

        Gizmos.DrawWireCube(center,
            new Vector3(mapSize.x, scanHeight, mapSize.y));
    }

    private void DrawGridCells() {
        Vector3 size = new Vector3(cellSize * 0.9f, 0.05f, cellSize * 0.9f);

        for (int x = 0; x < gridWidth; x++) {
            for (int z = 0; z < gridHeight; z++) {
                bool occupied = occupiedGrid[x, z];

                if (occupied && !drawOccupiedCells) continue;
                if (!occupied && !drawFreeCells) continue;

                Gizmos.color = occupied ? new Color(1f, 0f, 0f, 0.6f) : new Color(0f, 1f, 0f, 0.12f);
                Gizmos.DrawCube(GridToWorld(x, z), size);
            }
        }
    }

}
