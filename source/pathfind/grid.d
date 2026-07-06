module pathfind.grid;

import pathfind.types;

version (D_BetterC) {
    import core.stdc.stdlib : malloc, free;

    struct Grid {
        private int _width, _height;
        private float* _g;
        private float* _rhs;
        private bool* _obstacle;
        private int _count;

        @disable this(this);

        static Grid make(int width, int height) {
            Grid g;
            g._width = width;
            g._height = height;
            g._count = width * height;
            g._g = cast(float*)malloc(g._count * float.sizeof);
            g._rhs = cast(float*)malloc(g._count * float.sizeof);
            g._obstacle = cast(bool*)malloc(g._count * bool.sizeof);
            g.reset();
            return g;
        }

        void dispose() {
            free(_g);
            free(_rhs);
            free(_obstacle);
        }

        void reset() {
            foreach (i; 0 .. _count) {
                _g[i] = float.infinity;
                _rhs[i] = float.infinity;
                _obstacle[i] = false;
            }
        }

        int idx(Point p) const { return p.y * _width + p.x; }
        Point point(int id) const { return Point(id % _width, id / _width); }

        float g(int id) const { return _g[id]; }
        float rhs(int id) const { return _rhs[id]; }
        void setG(int id, float v) { _g[id] = v; }
        void setRHS(int id, float v) { _rhs[id] = v; }

        bool isObstacle(int id) const { return _obstacle[id]; }
        void setObstacle(int id, bool v) { _obstacle[id] = v; }

        float cost(int from, int to) const {
            return _obstacle[to] ? float.infinity : 1.0f;
        }

        int width() const { return _width; }
        int height() const { return _height; }

        int getNeighbors(int id, ref int[4] buf) const {
            auto p = point(id);
            int n;
            if (p.x > 0)          { auto nb = idx(Point(p.x - 1, p.y)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.x + 1 < _width)  { auto nb = idx(Point(p.x + 1, p.y)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.y > 0)          { auto nb = idx(Point(p.x, p.y - 1)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.y + 1 < _height) { auto nb = idx(Point(p.x, p.y + 1)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            return n;
        }
    }
} else {
    struct Grid {
        private int _width, _height;
        private float[] _g;
        private float[] _rhs;
        private bool[] _obstacle;

        this(int width, int height) {
            _width = width;
            _height = height;
            auto n = width * height;
            _g = new float[](n);
            _rhs = new float[](n);
            _obstacle = new bool[](n);
            reset();
        }

        void reset() {
            _g[] = float.infinity;
            _rhs[] = float.infinity;
            _obstacle[] = false;
        }

        int idx(Point p) const { return p.y * _width + p.x; }
        Point point(int id) const { return Point(id % _width, id / _width); }

        float g(int id) const { return _g[id]; }
        float rhs(int id) const { return _rhs[id]; }
        void setG(int id, float v) { _g[id] = v; }
        void setRHS(int id, float v) { _rhs[id] = v; }

        bool isObstacle(int id) const { return _obstacle[id]; }
        void setObstacle(int id, bool v) { _obstacle[id] = v; }

        float cost(int from, int to) const {
            return _obstacle[to] ? float.infinity : 1.0f;
        }

        int width() const { return _width; }
        int height() const { return _height; }

        int getNeighbors(int id, ref int[4] buf) const {
            auto p = point(id);
            int n;
            if (p.x > 0)          { auto nb = idx(Point(p.x - 1, p.y)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.x + 1 < _width)  { auto nb = idx(Point(p.x + 1, p.y)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.y > 0)          { auto nb = idx(Point(p.x, p.y - 1)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            if (p.y + 1 < _height) { auto nb = idx(Point(p.x, p.y + 1)); if (!_obstacle[nb]) { buf[n++] = nb; } }
            return n;
        }
    }
}
