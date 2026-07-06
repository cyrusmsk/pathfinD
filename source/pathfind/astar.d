module pathfind.astar;

import pathfind.types;
import pathfind.heap;
import pathfind.grid;
import pathfind.pathbuf;
import core.stdc.stdlib : malloc, free;

struct AStar {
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

        static AStar make(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            AStar a;
            a._grid = grid;
            a._start = start;
            a._goal = goal;
            a._startId = grid.idx(start);
            a._goalId = grid.idx(goal);
            a._ht = ht;
            a._found = false;
            a._cost = float.infinity;
            auto n = grid.width * grid.height;
            a._open = Heap!int.make(n);
            a._g = cast(float*)malloc(n * float.sizeof);
            a._parent = cast(int*)malloc(n * int.sizeof);
            return a;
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
            _g = new float[](n);
            _g[] = float.infinity;
            _parent = new int[](n);
            _parent[] = -1;
        }
    }

    void setHeuristic(HeuristicType ht) { _ht = ht; }

    bool compute() {
        _found = false;
        _cost = float.infinity;
        _path.clear();

        auto n = _grid.width * _grid.height;
        version (D_BetterC) {
            foreach (i; 0 .. n) { _g[i] = float.infinity; _parent[i] = -1; }
            _open.clear();
        } else {
            _g[] = float.infinity;
            _parent[] = -1;
            _open.clear();
        }

        _g[_startId] = 0;
        auto hStart = heuristic(_start, _goal, _ht);
        _open.push(_startId, Key(hStart, 0));

        int[4] buf;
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

            auto nn = _grid.getNeighbors(u, buf);
            foreach (i; 0 .. nn) {
                auto v = buf[i];
                auto t = gU + _grid.cost(u, v);
                if (t < _g[v]) {
                    _g[v] = t;
                    _parent[v] = u;
                    auto f = t + heuristic(_grid.point(v), _goal, _ht);
                    if (_open.contains(v))
                        _open.update(v, Key(f, t));
                    else
                        _open.push(v, Key(f, t));
                }
            }
        }

        return false;
    }

    bool pathFound() const { return _found; }
    float cost() const { return _cost; }
    int pathLength() const { return _path.length(); }
    Point pathPoint(int i) const { return _path.at(i); }
    Point start() const { return _start; }
    Point goal() const { return _goal; }
}
