module pathfind.dstarlite;

import pathfind.types;
import pathfind.heap;
import pathfind.grid;

struct DStarLite {
    private Grid* _grid;
    private Heap!int _queue;
    private Point _start;
    private Point _goal;
    private int _startId;
    private int _goalId;
    private float _km;
    private HeuristicType _ht;

    version (D_BetterC) {
        static DStarLite make(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            DStarLite d;
            d._grid = grid;
            d._start = start;
            d._goal = goal;
            d._startId = grid.idx(start);
            d._goalId = grid.idx(goal);
            d._km = 0;
            d._ht = ht;
            d._queue = Heap!int.make(grid.width * grid.height);
            d._grid.setRHS(d._goalId, 0);
            d._queue.push(d._goalId, d.calculateKey(d._goalId));
            return d;
        }

        void dispose() {
            _queue.dispose();
        }
    } else {
        this(Grid* grid, Point start, Point goal, HeuristicType ht = HeuristicType.Manhattan) {
            _grid = grid;
            _start = start;
            _goal = goal;
            _startId = grid.idx(start);
            _goalId = grid.idx(goal);
            _km = 0;
            _ht = ht;
            _grid.setRHS(_goalId, 0);
            _queue.push(_goalId, calculateKey(_goalId));
        }
    }

    Key calculateKey(int id) const {
        auto h = heuristic(_grid.point(id), _start, _ht);
        auto mg = _grid.g(id);
        auto mr = _grid.rhs(id);
        auto m = mg < mr ? mg : mr;
        return Key(m + h + _km, m);
    }

    void updateVertex(int u) {
        if (_grid.g(u) != _grid.rhs(u)) {
            if (_queue.contains(u))
                _queue.update(u, calculateKey(u));
            else
                _queue.push(u, calculateKey(u));
        } else if (_queue.contains(u)) {
            _queue.remove(u);
        }
    }

    void computeShortestPath() {
        int[4] buf;
        while (!_queue.empty()) {
            auto kStart = calculateKey(_startId);
            auto top = _queue.topKey();
            if (!(top < kStart) && _grid.rhs(_startId) == _grid.g(_startId))
                break;

            auto u = _queue.pop();
            auto gOld = _grid.g(u);
            if (gOld > _grid.rhs(u)) {
                _grid.setG(u, _grid.rhs(u));
                auto nn = _grid.getNeighbors(u, buf);
                foreach (i; 0 .. nn) {
                    auto s = buf[i];
                    auto newRhs = _grid.cost(s, u) + _grid.g(u);
                    if (newRhs < _grid.rhs(s))
                        _grid.setRHS(s, newRhs);
                    updateVertex(s);
                }
            } else {
                _grid.setG(u, float.infinity);
                auto nn = _grid.getNeighbors(u, buf);
                foreach (i; 0 .. nn) {
                    auto s = buf[i];
                    if (_grid.rhs(s) == _grid.cost(s, u) + gOld) {
                        if (s != _goalId) {
                            int[4] sbuf;
                            int sn = _grid.getNeighbors(s, sbuf);
                            float newRhs = float.infinity;
                            foreach (j; 0 .. sn) {
                                auto sp = sbuf[j];
                                auto val = _grid.cost(s, sp) + _grid.g(sp);
                                if (val < newRhs) newRhs = val;
                            }
                            _grid.setRHS(s, newRhs);
                        }
                        updateVertex(s);
                    }
                }
            }
        }
    }

    int getNext() const {
        int[4] buf;
        auto nn = _grid.getNeighbors(_startId, buf);
        float bestVal = float.infinity;
        int best = -1;
        foreach (i; 0 .. nn) {
            auto s = buf[i];
            auto val = _grid.cost(_startId, s) + _grid.g(s);
            if (val < bestVal) {
                bestVal = val;
                best = s;
            }
        }
        return best;
    }

    void moveTo(int newStartId) {
        _km += heuristic(_grid.point(_startId), _grid.point(newStartId), _ht);
        _startId = newStartId;
        _start = _grid.point(newStartId);
    }

    void setObstacle(Point p) {
        auto node = _grid.idx(p);
        auto pos = _grid.point(node);

        int[4] nbrs;
        int nn = 0;
        if (pos.x > 0)          nbrs[nn++] = _grid.idx(Point(pos.x - 1, pos.y));
        if (pos.x + 1 < _grid.width)  nbrs[nn++] = _grid.idx(Point(pos.x + 1, pos.y));
        if (pos.y > 0)          nbrs[nn++] = _grid.idx(Point(pos.x, pos.y - 1));
        if (pos.y + 1 < _grid.height) nbrs[nn++] = _grid.idx(Point(pos.x, pos.y + 1));

        _grid.setObstacle(node, true);

        foreach (i; 0 .. nn) {
            auto u = nbrs[i];
            if (_grid.isObstacle(u)) continue;
            if (_grid.rhs(u) == 1.0f + _grid.g(node)) {
                if (u != _goalId) {
                    int[4] sbuf;
                    int sn = _grid.getNeighbors(u, sbuf);
                    float newRhs = float.infinity;
                    foreach (j; 0 .. sn) {
                        auto sp = sbuf[j];
                        auto val = _grid.cost(u, sp) + _grid.g(sp);
                        if (val < newRhs) newRhs = val;
                    }
                    _grid.setRHS(u, newRhs);
                }
                updateVertex(u);
            }
        }
    }

    void clearObstacle(Point p) {
        auto node = _grid.idx(p);
        auto pos = _grid.point(node);

        int[4] nbrs;
        int nn = 0;
        if (pos.x > 0)          nbrs[nn++] = _grid.idx(Point(pos.x - 1, pos.y));
        if (pos.x + 1 < _grid.width)  nbrs[nn++] = _grid.idx(Point(pos.x + 1, pos.y));
        if (pos.y > 0)          nbrs[nn++] = _grid.idx(Point(pos.x, pos.y - 1));
        if (pos.y + 1 < _grid.height) nbrs[nn++] = _grid.idx(Point(pos.x, pos.y + 1));

        _grid.setObstacle(node, false);

        foreach (i; 0 .. nn) {
            auto u = nbrs[i];
            if (_grid.isObstacle(u)) continue;
            auto newRhs = _grid.cost(u, node) + _grid.g(node);
            if (newRhs < _grid.rhs(u)) {
                _grid.setRHS(u, newRhs);
                updateVertex(u);
            }
        }

        updateVertex(node);
    }

    Point start() const { return _start; }
    Point goal() const { return _goal; }
    int startId() const { return _startId; }
    int goalId() const { return _goalId; }
    float km() const { return _km; }

    ref const(Grid) grid() const { return *_grid; }
}
