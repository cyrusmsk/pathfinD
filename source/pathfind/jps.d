module pathfind.jps;

import pathfind.types;
import pathfind.heap;
import pathfind.grid;
import pathfind.pathbuf;
import core.stdc.stdlib : malloc, free;

struct JPS {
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

        static JPS make(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            JPS j;
            j._grid = grid;
            j._start = start;
            j._goal = goal;
            j._startId = grid.idx(start);
            j._goalId = grid.idx(goal);
            j._ht = ht;
            j._found = false;
            j._cost = float.infinity;
            auto n = grid.width * grid.height;
            j._open = Heap!int.make(n);
            j._g = cast(float*)malloc(n * float.sizeof);
            j._parent = cast(int*)malloc(n * int.sizeof);
            return j;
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
        auto hS = heuristic(_start, _goal, _ht);
        _open.push(_startId, Key(hS, 0));

        while (!_open.empty()) {
            auto u = _open.pop();
            auto gU = _g[u];

            if (u == _goalId) {
                _found = true;
                _cost = gU;
                version (D_BetterC) {
                    _path.build(_grid, _startId, _goalId, _parent);
                } else {
                    _path.build(_grid, _startId, _goalId, _parent);
                }
                return true;
            }

            // Jump in each cardinal direction
            jumpDir(u, 1, 0);   // right
            jumpDir(u, -1, 0);  // left
            jumpDir(u, 0, 1);   // down
            jumpDir(u, 0, -1);  // up
        }

        return false;
    }

private:
    void jumpDir(int fromId, int dx, int dy) {
        auto fp = _grid.point(fromId);
        int nx = fp.x + dx;
        int ny = fp.y + dy;
        int step = 1;
        int lastValid = -1;
        int lastStep = 0;

        while (nx >= 0 && nx < _grid.width && ny >= 0 && ny < _grid.height) {
            int nid = _grid.idx(Point(nx, ny));
            if (_grid.isObstacle(nid)) break;

            lastValid = nid;
            lastStep = step;

            if (nid == _goalId) {
                tryAddJump(fromId, nid, step);
                return;
            }

            // Check forced neighbors
            bool forced = false;
            if (dx != 0) { // horizontal: check row above/below
                if (ny > 0 && _grid.isObstacle(_grid.idx(Point(nx, ny - 1))) &&
                    !_grid.isObstacle(_grid.idx(Point(nx - dx, ny - 1))))
                    forced = true;
                if (!forced && ny + 1 < _grid.height &&
                    _grid.isObstacle(_grid.idx(Point(nx, ny + 1))) &&
                    !_grid.isObstacle(_grid.idx(Point(nx - dx, ny + 1))))
                    forced = true;
            } else { // vertical: check column left/right
                if (nx > 0 && _grid.isObstacle(_grid.idx(Point(nx - 1, ny))) &&
                    !_grid.isObstacle(_grid.idx(Point(nx - 1, ny - dy))))
                    forced = true;
                if (!forced && nx + 1 < _grid.width &&
                    _grid.isObstacle(_grid.idx(Point(nx + 1, ny))) &&
                    !_grid.isObstacle(_grid.idx(Point(nx + 1, ny - dy))))
                    forced = true;
            }

            if (forced) {
                tryAddJump(fromId, nid, step);
                // Continue jumping past this point to find more jump points
                nx += dx;
                ny += dy;
                step++;
                continue;
            }

            nx += dx;
            ny += dy;
            step++;
        }

        // Add the last valid cell before obstacle/boundary as a jump point
        if (lastValid >= 0) {
            tryAddJump(fromId, lastValid, lastStep);
        }
    }

    void tryAddJump(int fromId, int toId, int dist) {
        float t = _g[fromId] + dist;
        if (t < _g[toId]) {
            _g[toId] = t;
            _parent[toId] = fromId;
            float f = t + heuristic(_grid.point(toId), _goal, _ht);
            if (_open.contains(toId))
                _open.update(toId, Key(f, t));
            else
                _open.push(toId, Key(f, t));
        }
    }

public:
    bool pathFound() const { return _found; }
    float cost() const { return _cost; }
    int pathLength() const { return _path.length(); }
    Point pathPoint(int i) const { return _path.at(i); }
    Point start() const { return _start; }
    Point goal() const { return _goal; }
}
