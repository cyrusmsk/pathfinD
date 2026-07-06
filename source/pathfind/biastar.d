module pathfind.biastar;

import pathfind.types;
import pathfind.heap;
import pathfind.grid;
import pathfind.pathbuf;
import core.stdc.stdlib : malloc, free;

struct BiAStar {
    private Grid* _grid;
    private Heap!int _openF, _openB;
    private PathBuffer _path;
    private Point _start, _goal;
    private int _startId, _goalId;
    private HeuristicType _ht;
    private float _cost;
    private bool _found;

    version (D_BetterC) {
        float* _gF, _gB;
        int* _parentF, _parentB;
        bool* _closedF, _closedB;

        static BiAStar make(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            BiAStar a;
            a._grid = grid;
            a._start = start;
            a._goal = goal;
            a._startId = grid.idx(start);
            a._goalId = grid.idx(goal);
            a._ht = ht;
            a._found = false;
            a._cost = float.infinity;
            auto n = grid.width * grid.height;
            auto mem = malloc(n * (2 * float.sizeof + 2 * int.sizeof + 2 * bool.sizeof));
            a._gF = cast(float*)mem;
            a._gB = cast(float*)(mem + n * float.sizeof);
            a._parentF = cast(int*)(mem + n * (2 * float.sizeof));
            a._parentB = cast(int*)(mem + n * (2 * float.sizeof + 1 * int.sizeof));
            a._closedF = cast(bool*)(mem + n * (2 * float.sizeof + 2 * int.sizeof));
            a._closedB = cast(bool*)(mem + n * (2 * float.sizeof + 2 * int.sizeof + 1 * bool.sizeof));
            a._openF = Heap!int.make(n);
            a._openB = Heap!int.make(n);
            return a;
        }

        void dispose() {
            _openF.dispose();
            _openB.dispose();
            free(_gF);
        }
    } else {
        float[] _gF, _gB;
        int[] _parentF, _parentB;
        bool[] _closedF, _closedB;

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
            _gF = new float[](n);   _gF[] = float.infinity;
            _gB = new float[](n);   _gB[] = float.infinity;
            _parentF = new int[](n); _parentF[] = -1;
            _parentB = new int[](n); _parentB[] = -1;
            _closedF = new bool[](n); _closedF[] = false;
            _closedB = new bool[](n); _closedB[] = false;
        }
    }

    bool compute() {
        _found = false;
        _cost = float.infinity;
        _path.clear();

        auto n = _grid.width * _grid.height;
        version (D_BetterC) {
            foreach (i; 0 .. n) { _gF[i] = float.infinity; _gB[i] = float.infinity; _parentF[i] = -1; _parentB[i] = -1; _closedF[i] = false; _closedB[i] = false; }
            _openF.clear();
            _openB.clear();
        } else {
            _gF[] = float.infinity; _gB[] = float.infinity;
            _parentF[] = -1; _parentB[] = -1;
            _closedF[] = false; _closedB[] = false;
            _openF.clear();
            _openB.clear();
        }

        _gF[_startId] = 0;
        _gB[_goalId] = 0;
        auto hS = heuristic(_start, _goal, _ht);
        _openF.push(_startId, Key(hS, 0));
        _openB.push(_goalId, Key(hS, 0));

        int bestMeeting = -1;
        float bestCost = float.infinity;
        int[4] buf;

        while (!_openF.empty() && !_openB.empty()) {
            {
                auto u = _openF.pop();
                _closedF[u] = true;

                if (_closedB[u]) {
                    auto total = _gF[u] + _gB[u];
                    if (total < bestCost) {
                        bestCost = total;
                        bestMeeting = u;
                    }
                }
                if (bestMeeting >= 0) break;

                auto gU = _gF[u];
                auto nn = _grid.getNeighbors(u, buf);
                foreach (i; 0 .. nn) {
                    auto v = buf[i];
                    auto t = gU + _grid.cost(u, v);
                    if (t < _gF[v]) {
                        _gF[v] = t;
                        _parentF[v] = u;
                        auto f = t + heuristic(_grid.point(v), _goal, _ht);
                        if (_openF.contains(v))
                            _openF.update(v, Key(f, t));
                        else
                            _openF.push(v, Key(f, t));
                    }
                }
            }

            {
                auto u = _openB.pop();
                _closedB[u] = true;

                if (_closedF[u]) {
                    auto total = _gF[u] + _gB[u];
                    if (total < bestCost) {
                        bestCost = total;
                        bestMeeting = u;
                    }
                }
                if (bestMeeting >= 0) break;

                auto gU = _gB[u];
                auto nn = _grid.getNeighbors(u, buf);
                foreach (i; 0 .. nn) {
                    auto v = buf[i];
                    auto t = gU + _grid.cost(u, v);
                    if (t < _gB[v]) {
                        _gB[v] = t;
                        _parentB[v] = u;
                        auto f = t + heuristic(_grid.point(v), _start, _ht);
                        if (_openB.contains(v))
                            _openB.update(v, Key(f, t));
                        else
                            _openB.push(v, Key(f, t));
                    }
                }
            }
        }

        if (bestMeeting >= 0) {
            _found = true;
            _cost = bestCost;
            buildPath(bestMeeting);
            return true;
        }

        return false;
    }

private:
    void buildPath(int meeting) {
        _path.clear();
        int[65536] temp;
        int tlen = 0;

        int at = meeting;
        while (at != _startId && at >= 0) {
            temp[tlen++] = at;
            at = _parentF[at];
        }
        temp[tlen++] = _startId;

        for (int i = tlen - 1; i >= 0; i--)
            _path.add(_grid.point(temp[i]));

        at = _parentB[meeting];
        while (at != _goalId && at >= 0) {
            _path.add(_grid.point(at));
            at = _parentB[at];
        }
        if (_path.at(_path.length() - 1).x != _goal.x || _path.at(_path.length() - 1).y != _goal.y)
            _path.add(_grid.point(_goalId));
    }

public:
    bool pathFound() const { return _found; }
    float cost() const { return _cost; }
    int pathLength() const { return _path.length(); }
    Point pathPoint(int i) const { return _path.at(i); }
    Point start() const { return _start; }
    Point goal() const { return _goal; }
}
