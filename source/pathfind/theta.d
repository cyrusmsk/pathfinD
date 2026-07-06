module pathfind.theta;

import pathfind.types;
import pathfind.heap;
import pathfind.grid;
import pathfind.pathbuf;
import core.stdc.stdlib : malloc, free;

struct ThetaStar {
    private Grid* _grid;
    private Heap!int _open;
    private PathBuffer _path;
    private Point _start, _goal;
    private int _startId, _goalId;
    private HeuristicType _ht;
    private float _cost;
    private bool _found;

    version (D_BetterC) {
        float* _g;
        int* _parent;

        static ThetaStar make(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            ThetaStar t;
            t._grid = grid;
            t._start = start;
            t._goal = goal;
            t._startId = grid.idx(start);
            t._goalId = grid.idx(goal);
            t._ht = ht;
            t._found = false;
            t._cost = float.infinity;
            auto n = grid.width * grid.height;
            t._open = Heap!int.make(n);
            t._g = cast(float*)malloc(n * float.sizeof);
            t._parent = cast(int*)malloc(n * int.sizeof);
            return t;
        }

        void dispose() {
            _open.dispose();
            free(_g);
            free(_parent);
        }
    } else {
        float[] _g;
        int[] _parent;

        this(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            _grid = grid;
            _start = start;
            _goal = goal;
            _startId = grid.idx(start);
            _goalId = grid.idx(goal);
            _ht = ht;
            _found = false;
            _cost = float.infinity;
            auto n = grid.width * grid.height;
            _g = new float[](n); _g[] = float.infinity;
            _parent = new int[](n); _parent[] = -1;
        }
    }

    // Bresenham line-of-sight check
    static bool hasLOS(Grid* grid, int fromId, int toId) {
        auto a = grid.point(fromId);
        auto b = grid.point(toId);
        if (a.x == b.x && a.y == b.y) return true;

        int x = a.x, y = a.y;
        int dx = b.x - a.x;
        int dy = b.y - a.y;
        int sx = dx > 0 ? 1 : -1;
        int sy = dy > 0 ? 1 : -1;
        dx = dx > 0 ? dx : -dx;
        dy = dy > 0 ? dy : -dy;
        int err = dx - dy;

        while (true) {
            int e2 = 2 * err;
            if (e2 > -dy) {
                err -= dy;
                x += sx;
            }
            if (e2 < dx) {
                err += dx;
                y += sy;
            }
            if (x == b.x && y == b.y) break;
            int nid = grid.idx(Point(x, y));
            if (grid.isObstacle(nid)) return false;
        }
        return !grid.isObstacle(toId);
    }

    bool compute() {
        _found = false;
        _cost = float.infinity;
        _path.clear();

        auto n = _grid.width * _grid.height;
        version (D_BetterC) {
            foreach (i; 0 .. n) { _g[i] = float.infinity; _parent[i] = -1; }
            _open.clear();
        } else {
            _g[] = float.infinity; _parent[] = -1;
            _open.clear();
        }

        _g[_startId] = 0;
        _parent[_startId] = _startId;
        auto hS = heuristic(_start, _goal, _ht);
        _open.push(_startId, Key(hS, 0));

        int[4] buf;
        while (!_open.empty()) {
            auto u = _open.pop();
            auto gU = _g[u];

            if (u == _goalId) {
                _found = true;
                _cost = gU;
                buildThetaPath();
                return true;
            }

            auto nn = _grid.getNeighbors(u, buf);
            foreach (i; 0 .. nn) {
                auto v = buf[i];
                int par = _parent[u];

                // Path 1: standard A* step through u
                float g1 = gU + _grid.cost(u, v);

                // Path 2: shortcut from parent[u] to v (if LOS)
                float g2 = float.infinity;
                if (par >= 0 && par != u && hasLOS(_grid, par, v)) {
                    g2 = _g[par] + dist(_grid.point(par), _grid.point(v));
                }

                float t = g1 < g2 ? g1 : g2;
                if (t < _g[v]) {
                    _g[v] = t;
                    _parent[v] = (g2 < g1 && g2 < float.infinity) ? par : u;
                    float f = t + heuristic(_grid.point(v), _goal, _ht);
                    if (_open.contains(v))
                        _open.update(v, Key(f, t));
                    else
                        _open.push(v, Key(f, t));
                }
            }
        }

        return false;
    }

private:
    void buildThetaPath() {
        _path.clear();
        int at = _goalId;
        int[65536] temp;
        int tlen = 0;
        while (at != _startId && at >= 0) {
            temp[tlen++] = at;
            at = _parent[at];
        }
        temp[tlen++] = _startId;
        for (int i = tlen - 1; i >= 0; i--)
            _path.add(_grid.point(temp[i]));
    }

public:
    bool pathFound() const { return _found; }
    float cost() const { return _cost; }
    int pathLength() const { return _path.length(); }
    Point pathPoint(int i) const { return _path.at(i); }
    Point start() const { return _start; }
    Point goal() const { return _goal; }
}
