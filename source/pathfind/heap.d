module pathfind.heap;

import pathfind.types;

version (D_BetterC) {
    import core.stdc.stdlib : malloc, free;
    import core.stdc.string : memset;

    struct Heap(T) {
        private struct Entry {
            T node;
            Key key;
        }

        private Entry* _entries;
        private size_t* _pos;
        private size_t _capacity;
        private size_t _len;

        @disable this(this);

        static Heap make(size_t capacity) {
            Heap h;
            h._capacity = capacity;
            h._len = 0;
            h._entries = cast(Entry*)malloc(capacity * Entry.sizeof);
            h._pos = cast(size_t*)malloc(capacity * size_t.sizeof);
            memset(h._pos, 0, capacity * size_t.sizeof);
            return h;
        }

        void dispose() {
            free(_entries);
            free(_pos);
            _entries = null;
            _pos = null;
            _capacity = 0;
            _len = 0;
        }

        void clear() {
            if (_len > 0) {
                memset(_pos, 0, _capacity * size_t.sizeof);
                _len = 0;
            }
        }

        void push(T node, Key key) {
            auto idx = _len++;
            _entries[idx] = Entry(node, key);
            _pos[node] = idx + 1;
            siftUp(idx);
        }

        T pop() {
            auto result = _entries[0].node;
            _pos[result] = 0;
            auto last = --_len;
            if (last > 0) {
                _entries[0] = _entries[last];
                _pos[_entries[0].node] = 1;
                siftDown(0);
            }
            return result;
        }

        Key topKey() const {
            return _entries[0].key;
        }

        bool empty() const {
            return _len == 0;
        }

        size_t length() const {
            return _len;
        }

        bool contains(T node) const {
            return node < _capacity && _pos[node] > 0;
        }

        void update(T node, Key key) {
            auto idx = _pos[node] - 1;
            _entries[idx].key = key;
            siftUp(idx);
            siftDown(idx);
        }

        void remove(T node) {
            auto idx = _pos[node] - 1;
            _pos[node] = 0;
            auto last = --_len;
            if (idx < last) {
                _entries[idx] = _entries[last];
                _pos[_entries[idx].node] = idx + 1;
                siftUp(idx);
                siftDown(idx);
            }
        }

    private:
        void siftUp(size_t idx) {
            while (idx > 0) {
                auto parent = (idx - 1) / 2;
                if (_entries[idx].key >= _entries[parent].key) break;
                swap(idx, parent);
                idx = parent;
            }
        }

        void siftDown(size_t idx) {
            while (true) {
                auto smallest = idx;
                auto left = 2 * idx + 1;
                auto right = 2 * idx + 2;
                if (left < _len && _entries[left].key < _entries[smallest].key)
                    smallest = left;
                if (right < _len && _entries[right].key < _entries[smallest].key)
                    smallest = right;
                if (smallest == idx) break;
                swap(idx, smallest);
                idx = smallest;
            }
        }

        void swap(size_t i, size_t j) {
            auto tmp = _entries[i];
            _entries[i] = _entries[j];
            _entries[j] = tmp;
            _pos[_entries[i].node] = i + 1;
            _pos[_entries[j].node] = j + 1;
        }
    }
} else {
    struct Heap(T) {
        private struct Entry {
            T node;
            Key key;
        }

        private Entry[] _entries;
        private size_t[T] _pos;

        void clear() {
            foreach (k, v; _pos)
                _pos[k] = 0;
            _entries.length = 0;
        }

        void push(T node, Key key) {
            auto idx = _entries.length;
            _entries ~= Entry(node, key);
            _pos[node] = idx + 1;
            siftUp(idx);
        }

        T pop() {
            auto result = _entries[0].node;
            _pos[result] = 0;
            auto last = _entries.length - 1;
            if (last > 0) {
                _entries[0] = _entries[last];
                _pos[_entries[0].node] = 1;
            }
            _entries.length = last;
            if (last > 0) siftDown(0);
            return result;
        }

        Key topKey() const {
            return _entries[0].key;
        }

        bool empty() const {
            return _entries.length == 0;
        }

        size_t length() const {
            return _entries.length;
        }

        bool contains(T node) const {
            auto p = node in _pos;
            return p !is null && *p > 0;
        }

        void update(T node, Key key) {
            if (auto p = node in _pos) {
                auto idx = *p - 1;
                _entries[idx].key = key;
                siftUp(idx);
                siftDown(idx);
            }
        }

        void remove(T node) {
            if (auto p = node in _pos) {
                auto idx = *p - 1;
                _pos[node] = 0;
                auto last = _entries.length - 1;
                if (idx < last) {
                    _entries[idx] = _entries[last];
                    _pos[_entries[idx].node] = idx + 1;
                    siftUp(idx);
                    siftDown(idx);
                }
                _entries.length = last;
            }
        }

    private:
        void siftUp(size_t idx) {
            while (idx > 0) {
                auto parent = (idx - 1) / 2;
                if (_entries[idx].key >= _entries[parent].key) break;
                swapEntries(idx, parent);
                idx = parent;
            }
        }

        void siftDown(size_t idx) {
            while (true) {
                auto smallest = idx;
                auto left = 2 * idx + 1;
                auto right = 2 * idx + 2;
                if (left < _entries.length && _entries[left].key < _entries[smallest].key)
                    smallest = left;
                if (right < _entries.length && _entries[right].key < _entries[smallest].key)
                    smallest = right;
                if (smallest == idx) break;
                swapEntries(idx, smallest);
                idx = smallest;
            }
        }

        void swapEntries(size_t i, size_t j) {
            auto tmp = _entries[i];
            _entries[i] = _entries[j];
            _entries[j] = tmp;
            _pos[_entries[i].node] = i + 1;
            _pos[_entries[j].node] = j + 1;
        }
    }
}
