using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using UnityEngine.UI;
using UnityEngine.InputSystem;

// Algorithm code is mine, some unity related code was generated with an LLM.

public class PathFinding : MonoBehaviour
{
    public enum HeuristicType { Manhattan, Euclidean }

    [Header("Grid")]
    public float CellSize = 1f;
    public int MinSize = 5;
    public int MaxSize = 30;

    [Header("Heuristic")]
    [Tooltip("Manhattan is the tight heuristic for 4-connected grids: A* beelines to the target. Euclidean underestimates on this grid and explores much more.")]
    public HeuristicType Heuristic = HeuristicType.Manhattan;

    [Header("Animation")]
    public float StepInterval = 0.1f; // delay between each A* step

    [Header("Colors")]
    public Color EmptyColor = new Color(0.82f, 0.84f, 0.86f);
    public Color WallColor = new Color(0.22f, 0.22f, 0.25f);
    public Color StartColor = new Color(0.35f, 0.78f, 0.40f);
    public Color EndColor = new Color(0.30f, 0.50f, 0.90f);
    public Color PathColor = new Color(1.00f, 0.62f, 0.15f);
    public Color VisitedColor = new Color(0.45f, 0.62f, 0.78f); // explored cells
    public Color OpenNearColor = new Color(0.96f, 0.72f, 0.30f); // open cells near the target
    public Color OpenFarColor = new Color(0.93f, 0.86f, 0.62f);  // open cells far from the target
    public Color HoverColor = new Color(0.68f, 0.78f, 0.95f);
    public Color TextColor = new Color(0.15f, 0.18f, 0.22f);

    // Runtime grid size (changeable during runtime via the sliders)
    private int width = 12;
    private int height = 12;
    private int builtWidth = -1;
    private int builtHeight = -1;

    // Offsets to the 4 neighbours (no diagonals)
    private static readonly int[] DirX = { 1, -1, 0, 0 };
    private static readonly int[] DirY = { 0, 0, 1, -1 };

    private Node[,] grid;
    private GameObject[,] tiles;
    private Text[,] texts;

    // World-space canvas holding the cost text of every node
    private GameObject canvasGo;

    private int startX, startY, endX, endY;

    // Visuals (created once, shared by all tiles)
    private Texture2D whiteTex;
    private Sprite whiteSprite;
    private Material spriteMaterial;
    private Font textFont;

    // Pathfinding / animation state
    private bool searching;
    private float searchTimer;
    private List<Node> searchOpen = new List<Node>();

    private bool pathRun;
    private bool pathFound;
    private List<Vector2Int> path = new List<Vector2Int>();
    private HashSet<Vector2Int> pathSet;
    private int pathLength;   // G cost of the found path (number of steps)

    private Vector2Int hovered = new Vector2Int(-1, -1);
    private Vector2Int lastDragCell = new Vector2Int(-1, -1);

    void Start()
    {
        BuildGrid();
    }

    void Update()
    {
        if (width != builtWidth || height != builtHeight)
            BuildGrid();
        
        if (Keyboard.current != null && Keyboard.current.spaceKey.wasPressedThisFrame)
            FindPath();
        
        if (searching)
        {
            searchTimer += Time.deltaTime;
            while (searching && searchTimer >= StepInterval)
            {
                searchTimer -= StepInterval;
                SearchStep();
            }
        }
        
        if (Event.current != null && Event.current.type == EventType.Used)
            return;

        HandleMouse();
    }

    void OnGUI()
    {
        GUILayout.BeginArea(new Rect(12, 12, 380, 230));
        GUILayout.Label("A* Pathfinding", GUI.skin.box, GUILayout.Height(28));

        GUILayout.Label($"Grid size: {width} x {height}");
        width = Mathf.RoundToInt(GUILayout.HorizontalSlider(width, MinSize, MaxSize));
        height = Mathf.RoundToInt(GUILayout.HorizontalSlider(height, MinSize, MaxSize));

        if (searching)
            GUILayout.Label("Searching…", GUILayout.Height(34));
        else if (GUILayout.Button("FIND PATH  (Space)", GUILayout.Height(34)))
            FindPath();

        string status;
        if (searching)
            status = "Searching…";
        else if (!pathRun)
            status = "";
        else if (pathFound)
            status = $"Path found! Total cost (F = G + H) = {pathLength}";
        else
            status = "No path found!";
        GUILayout.Label(status);

        GUILayout.Label("Left click / drag on the grid: toggle walls.");
        GUILayout.Label("Node costs: top = G (from start), bottom = H (to target).");
        GUILayout.EndArea();
    }

    void BuildGrid()
    {
        // Destroy old tiles
        if (tiles != null && builtWidth > 0)
        {
            for (int x = 0; x < builtWidth; x++)
            {
                for (int y = 0; y < builtHeight; y++)
                {
                    if (tiles[x, y] != null)
                        Destroy(tiles[x, y]);
                }
            }
        }

        // Carry over walls that are still inside the new bounds
        Node[,] oldGrid = grid;
        int oldWidth = builtWidth;
        int oldHeight = builtHeight;

        // Start in the bottom-left corner, target in the top-right corner
        startX = 0;
        startY = 0;
        endX = width - 1;
        endY = height - 1;

        grid = new Node[width, height];
        for (int x = 0; x < width; x++)
        {
            for (int y = 0; y < height; y++)
            {
                grid[x, y] = new Node { Coord = new Vector2Int(x, y) };
            }
        }

        if (oldGrid != null && oldWidth > 0)
        {
            for (int x = 0; x < Mathf.Min(width, oldWidth); x++)
            {
                for (int y = 0; y < Mathf.Min(height, oldHeight); y++)
                {
                    grid[x, y].Blocked = oldGrid[x, y].Blocked;
                }
            }
        }

        // Start and target can never be walls
        grid[startX, startY].Blocked = false;
        grid[endX, endY].Blocked = false;

        // Stop any running search and clear all visuals/costs
        ResetSearchState();

        // Fit the camera first: text positions depend on the on-screen cell size
        FitCamera();

        // Create the canvas for the per-node cost text
        CreateCanvas();

        // Create the tile visuals
        tiles = new GameObject[width, height];
        texts = new Text[width, height];
        for (int x = 0; x < width; x++)
        {
            for (int y = 0; y < height; y++)
            {
                float worldX = (x - (width - 1) / 2f) * CellSize;
                float worldY = (y - (height - 1) / 2f) * CellSize;

                GameObject tile = new GameObject($"Cell ({x},{y})");
                tile.transform.parent = transform;
                tile.transform.localPosition = new Vector3(worldX, worldY, 0f);
                tile.transform.localScale = Vector3.one * CellSize * 0.96f;

                SpriteRenderer renderer = tile.AddComponent<SpriteRenderer>();
                renderer.sprite = GetWhiteSprite();
                renderer.material = GetSpriteMaterial();
                renderer.color = EmptyColor;

                tiles[x, y] = tile;

                // Cost text, positioned at the cell's on-screen position
                Vector2 cellScreen = ScreenPosOfCell(worldX, worldY);

                GameObject textGO = new GameObject($"Cell ({x},{y}) text", typeof(RectTransform));
                textGO.transform.parent = canvasGo.transform;
                RectTransform rect = textGO.GetComponent<RectTransform>();
                rect.pivot = new Vector2(0.5f, 0.5f);
                rect.anchorMin = new Vector2(0.5f, 0.5f);
                rect.anchorMax = new Vector2(0.5f, 0.5f);
                rect.anchoredPosition = new Vector2(
                    cellScreen.x - Screen.width / 2f,
                    cellScreen.y - Screen.height / 2f);

                // On-screen size of one grid cell in pixels
                float cellPx = GetCellPixels();
                rect.sizeDelta = new Vector2(cellPx * 0.95f, cellPx * 0.85f);

                Text text = textGO.AddComponent<Text>();
                text.font = GetTextFont();
                text.alignment = TextAnchor.MiddleCenter;
                text.color = TextColor;
                text.fontSize = Mathf.Max(8, Mathf.RoundToInt(cellPx * 0.20f));
                text.text = "";

                texts[x, y] = text;
            }
        }

        builtWidth = width;
        builtHeight = height;

        UpdateTiles();
    }

    // Screen-space canvas (overlay) in which the per-node cost text is drawn
    void CreateCanvas()
    {
        if (canvasGo != null)
            Destroy(canvasGo);

        canvasGo = new GameObject("CostCanvas", typeof(RectTransform));
        canvasGo.transform.parent = transform;

        Canvas canvas = canvasGo.AddComponent<Canvas>();
        canvas.renderMode = RenderMode.ScreenSpaceOverlay;

        RectTransform rect = canvasGo.GetComponent<RectTransform>();
        rect.pivot = new Vector2(0.5f, 0.5f);
        rect.anchorMin = new Vector2(0.5f, 0.5f);
        rect.anchorMax = new Vector2(0.5f, 0.5f);
        rect.anchoredPosition = Vector2.zero;
        rect.sizeDelta = new Vector2(Screen.width, Screen.height);
    }

    // Size of one grid cell in screen pixels
    float GetCellPixels()
    {
        Camera cam = Camera.main;
        if (cam == null)
            return 16f;
        return CellSize / (2f * cam.orthographicSize) * Screen.height;
    }

    // Position of a cell in screen pixels (y up, origin bottom-left)
    Vector2 ScreenPosOfCell(float worldX, float worldY)
    {
        Camera cam = Camera.main;
        if (cam == null)
            return Vector2.zero;

        Vector3 screen = cam.WorldToScreenPoint(new Vector3(worldX, worldY, 0f));
        return new Vector2(screen.x, screen.y);
    }

    void FitCamera()
    {
        Camera cam = Camera.main;
        if (cam == null)
            return;

        float aspect = Screen.width > 0 ? Screen.width / (float)Screen.height : 16f / 9f;
        float halfWidth = width * CellSize * 0.5f + 1f;
        float halfHeight = height * CellSize * 0.5f + 1f;

        float neededSize = Mathf.Max(halfHeight, halfWidth / aspect);
        if (!cam.orthographic)
            cam.orthographic = true;
        cam.orthographicSize = neededSize;
    }

    Sprite GetWhiteSprite()
    {
        if (whiteSprite == null)
        {
            whiteTex = new Texture2D(1, 1);
            whiteTex.SetPixel(0, 0, Color.white);
            whiteTex.Apply();
            whiteTex.filterMode = FilterMode.Point;
            whiteTex.wrapMode = TextureWrapMode.Clamp;
            whiteSprite = Sprite.Create(whiteTex, new Rect(0, 0, 1, 1), new Vector2(0.5f, 0.5f), 1f);
        }
        return whiteSprite;
    }

    Material GetSpriteMaterial()
    {
        if (spriteMaterial == null)
        {
            Shader shader = Shader.Find("Universal Render Pipeline/2D/Sprite-Unlit-Default")
                            ?? Shader.Find("Sprites/Default");
            if (shader != null)
                spriteMaterial = new Material(shader);
            else
                Debug.LogWarning("No sprite shader found; tiles will not render.");
        }
        return spriteMaterial;
    }

    Font GetTextFont()
    {
        if (textFont == null)
        {
            textFont = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            if (textFont == null)
                Debug.LogWarning("Could not load the built-in font; node costs will not render.");
        }
        return textFont;
    }

    void UpdateTiles()
    {
        if (grid == null || tiles == null || texts == null)
            return;

        // Range of F over the open (not-yet-explored) cells, for the color ramp
        float minF = float.MaxValue, maxF = float.MinValue;
        for (int x = 0; x < width; x++)
        {
            for (int y = 0; y < height; y++)
            {
                var node = grid[x, y];
                if (node.Visited && !node.Closed)
                {
                    if (node.FCost < minF) minF = node.FCost;
                    if (node.FCost > maxF) maxF = node.FCost;
                }
            }
        }
        float range = Mathf.Max(0.001f, maxF - minF);

        for (int x = 0; x < width; x++)
        {
            for (int y = 0; y < height; y++)
            {
                Node node = grid[x, y];
                bool isStart = x == startX && y == startY;
                bool isEnd = x == endX && y == endY;
                bool inPath = pathFound && pathSet != null && pathSet.Contains(new Vector2Int(x, y));

                Color c = EmptyColor;
                if (node.Blocked)
                    c = WallColor;
                else if (isStart)
                    c = StartColor;
                else if (isEnd)
                    c = EndColor;
                else if (inPath)
                    c = PathColor;
                else if (node.Closed)
                    c = VisitedColor;
                else if (node.Visited)
                    // Frontier cells are colored by their total cost F = G + H, so the
                    // A* direction (toward the target) is visible
                    c = Color.Lerp(OpenNearColor, OpenFarColor, Mathf.Clamp01((node.FCost - minF) / range));

                if (!isStart && !isEnd && !node.Blocked && !inPath && hovered.x == x && hovered.y == y)
                    c = HoverColor;

                tiles[x, y].GetComponent<SpriteRenderer>().color = c;

                // Both costs written separately: G (from start) on top, H (to target) below.
                // Invariant culture keeps the decimal separator a "." on every machine.
                string text = node.Visited
                    ? node.GCost.ToString("0", CultureInfo.InvariantCulture) + "\n"
                      + node.HCost.ToString("0.0", CultureInfo.InvariantCulture)
                    : "";
                if (texts[x, y].text != text)
                    texts[x, y].text = text;
            }
        }
    }

    Vector3 GetMouseScreenWorld()
    {
        Vector2 mousePos = Mouse.current.position.ReadValue();
        Vector3 screenPos = new Vector3(mousePos.x, mousePos.y, 0f);
        return Camera.main.ScreenToWorldPoint(screenPos);
    }

    void HandleMouse()
    {
        if (grid == null || Camera.main == null || Mouse.current == null)
            return;

        Mouse mouse = Mouse.current;
        Vector3 world = GetMouseScreenWorld();
        int i = Mathf.RoundToInt(world.x / CellSize + (width - 1) / 2f);
        int j = Mathf.RoundToInt(world.y / CellSize + (height - 1) / 2f);
        bool inside = i >= 0 && i < width && j >= 0 && j < height;

        Vector2Int newHovered = inside ? new Vector2Int(i, j) : new Vector2Int(-1, -1);

        if (inside && mouse.leftButton.wasPressedThisFrame)
        {
            ToggleWall(i, j);
            lastDragCell = newHovered;
        }
        else if (inside && mouse.leftButton.isPressed && newHovered != lastDragCell)
        {
            ToggleWall(i, j);
            lastDragCell = newHovered;
        }
        else if (!mouse.leftButton.isPressed)
        {
            lastDragCell = new Vector2Int(-1, -1);
        }

        if (newHovered != hovered)
        {
            hovered = newHovered;
            UpdateTiles();
        }
    }

    void ToggleWall(int x, int y)
    {
        if (x == startX && y == startY)
            return;
        if (x == endX && y == endY)
            return;

        grid[x, y].Blocked = !grid[x, y].Blocked;

        // Wall edits invalidate the result; it must be recomputed manually
        ResetSearchState();
        UpdateTiles();
    }

    // Reset all pathfinding state (node costs, path, searching flag) and clear the texts
    void ResetSearchState()
    {
        searching = false;
        searchTimer = 0f;
        searchOpen.Clear();

        pathRun = false;
        pathFound = false;
        path = new List<Vector2Int>();
        pathSet = null;
        pathLength = 0;

        hovered = new Vector2Int(-1, -1);
        lastDragCell = new Vector2Int(-1, -1);

        if (grid != null)
        {
            for (int x = 0; x < width; x++)
            {
                for (int y = 0; y < height; y++)
                {
                    Node n = grid[x, y];
                    n.GCost = float.PositiveInfinity;
                    n.HCost = HeuristicCost(n.Coord);
                    n.FCost = n.HCost;
                    n.PrevCoord = new Vector2Int(-1, -1);
                    n.Closed = false;
                    n.Visited = false;
                }
            }
        }
    }
    
    int DiagonalBalance(Vector2Int coord)
    {
        int dx = Mathf.Abs(coord.x - endX);
        int dy = Mathf.Abs(coord.y - endY);
        return Mathf.Abs(dx - dy);
    }

    float HeuristicCost(Vector2Int coord)
    {
        float dx = Mathf.Abs(coord.x - endX);
        float dy = Mathf.Abs(coord.y - endY);

        if (Heuristic == HeuristicType.Euclidean)
            return Mathf.Sqrt(dx * dx + dy * dy);
        return dx + dy;
    }

    void FindPath()
    {
        if (grid == null || searching)
            return;

        ResetSearchState();

        pathRun = true;

        // Set start node cost to zero and put it into the open list
        Node start = grid[startX, startY];
        start.GCost = 0f;
        start.HCost = HeuristicCost(start.Coord);
        start.FCost = start.HCost;
        start.Visited = true;
        searchOpen = new List<Node> { start };

        searching = true;
        searchTimer = 0f;

        UpdateTiles();
    }

    void SearchStep()
    {
        if (searchOpen.Count == 0)
        {
            searching = false;
            pathFound = false;
            Debug.Log("A*: no path found");
            UpdateTiles();
            return;
        }

        // Pick the node with the lowest total cost (F = G + H).
        // Tie-breaks: lower H (closer to the target) first, then better
        // diagonal balance. Both keep A* optimal (admissible heuristic) but
        // make the search goal-directed and the path staircase-shaped.
        Node current = searchOpen[0];
        for (int k = 1; k < searchOpen.Count; k++)
        {
            Node n = searchOpen[k];
            if (n.FCost < current.FCost
                || (n.FCost == current.FCost && n.HCost < current.HCost)
                || (n.FCost == current.FCost && n.HCost == current.HCost
                    && DiagonalBalance(n.Coord) < DiagonalBalance(current.Coord)))
                current = n;
        }

        // Target reached: finish the animation and draw the path
        if (current.Coord == grid[endX, endY].Coord)
        {
            searching = false;
            pathFound = true;
            path = ReconstructPath(current);
            pathSet = new HashSet<Vector2Int>(path);
            pathLength = path.Count - 1;   // G cost = number of steps

            Debug.Log($"A*: path found, F (G + H) at the target = {pathLength}");
            UpdateTiles();
            return;
        }

        // Expand the node: remove it from the open list and mark it as explored
        searchOpen.Remove(current);
        current.Closed = true;

        // Go through all the 4 neighbours (no diagonals)
        for (int k = 0; k < 4; k++)
        {
            int nx = current.Coord.x + DirX[k];
            int ny = current.Coord.y + DirY[k];
            if (nx < 0 || nx >= width || ny < 0 || ny >= height)
                continue;

            Node neighbor = grid[nx, ny];
            if (neighbor.Blocked || neighbor.Closed)
                continue;

            // Compute cost from the start (G) + distance to the neighbour
            float tentative = current.GCost + 1f;
            if (tentative < neighbor.GCost)
            {
                neighbor.GCost = tentative;
                neighbor.HCost = HeuristicCost(neighbor.Coord);
                neighbor.FCost = neighbor.GCost + neighbor.HCost;
                neighbor.PrevCoord = current.Coord;
                neighbor.Visited = true;

                if (!searchOpen.Contains(neighbor))
                    searchOpen.Add(neighbor);
            }
        }

        UpdateTiles();
    }

    List<Vector2Int> ReconstructPath(Node endNode)
    {
        List<Vector2Int> p = new List<Vector2Int>();
        Vector2Int cur = endNode.Coord;

        while (cur.x != startX || cur.y != startY)
        {
            p.Add(cur);

            Node node = grid[cur.x, cur.y];
            if (node.PrevCoord.x < 0)
                break; // safety against cycles
            cur = node.PrevCoord;
        }

        p.Add(new Vector2Int(startX, startY));
        p.Reverse();
        return p;
    }
}
