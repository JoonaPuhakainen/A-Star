using UnityEngine;

public class Node
{
    public Vector2Int Coord;
    public bool Blocked;

    public float GCost;    // Dijkstra cost from the start cell
    public float HCost;    // heuristic cost to the target cell (euclidean distance)
    public float FCost;    // total cost = G + H

    public Vector2Int PrevCoord;
    public bool Closed;
    public bool Visited;

    public Node()
    {
        Coord = new Vector2Int(-1, -1);
        Blocked = false;
        GCost = 0f;
        HCost = 0f;
        FCost = 0f;
        PrevCoord = new Vector2Int(-1, -1);
        Closed = false;
        Visited = false;
    }
}
