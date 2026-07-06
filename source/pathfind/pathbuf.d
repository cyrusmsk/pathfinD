module pathfind.pathbuf;

import pathfind.types;
import pathfind.grid;

version (D_BetterC) {
    struct PathBuffer {
        private Point[65536] _data;
        private int _len;

        void add(Point p) { _data[_len++] = p; }
        Point at(int i) const { return _data[i]; }
        int length() const { return _len; }
        bool empty() const { return _len == 0; }
        void clear() { _len = 0; }

        void build(Grid* grid, int startId, int goalId, int* parent) {
            _len = 0;
            int at = goalId;
            while (at != startId && at >= 0) {
                _data[_len++] = grid.point(at);
                at = parent[at];
            }
            _data[_len++] = grid.point(startId);
            foreach (i; 0 .. _len / 2) {
                auto tmp = _data[i];
                _data[i] = _data[_len - 1 - i];
                _data[_len - 1 - i] = tmp;
            }
        }
    }
} else {
    struct PathBuffer {
        private Point[] _data;

        void add(Point p) { _data ~= p; }
        Point at(int i) const { return _data[i]; }
        int length() const { return cast(int)_data.length; }
        bool empty() const { return _data.length == 0; }
        void clear() { _data.length = 0; }

        void build(Grid* grid, int startId, int goalId, int[] parent) {
            _data.length = 0;
            int at = goalId;
            while (at != startId && at >= 0) {
                _data ~= grid.point(at);
                at = parent[at];
            }
            _data ~= grid.point(startId);
            foreach (i; 0 .. _data.length / 2) {
                auto tmp = _data[i];
                _data[i] = _data[_data.length - 1 - i];
                _data[_data.length - 1 - i] = tmp;
            }
        }
    }
}
