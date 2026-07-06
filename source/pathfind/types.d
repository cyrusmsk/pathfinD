module pathfind.types;

version (D_BetterC) {
    import core.stdc.math : sqrtf;
    float sqrtImpl(float x) { return sqrtf(x); }
} else {
    import std.math : sqrt;
    float sqrtImpl(float x) { return sqrt(x); }
}

struct Point {
    int x;
    int y;
}

struct Key {
    float k1;
    float k2;

    int opCmp(const Key other) const {
        if (k1 < other.k1) return -1;
        if (k1 > other.k1) return 1;
        if (k2 < other.k2) return -1;
        if (k2 > other.k2) return 1;
        return 0;
    }

    bool opEquals(const Key other) const {
        return k1 == other.k1 && k2 == other.k2;
    }
}

enum HeuristicType {
    Manhattan,
    Euclidean,
    Octile,
    Chebyshev
}

float manhattan(Point a, Point b) {
    int dx = a.x - b.x;
    int dy = a.y - b.y;
    return (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
}

float euclidean(Point a, Point b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return sqrtImpl(dx * dx + dy * dy);
}

float octile(Point a, Point b) {
    int dx = a.x - b.x;
    int dy = a.y - b.y;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    float dmax = dx > dy ? dx : dy;
    float dmin = dx < dy ? dx : dy;
    return 1.41421356237f * dmin + (dmax - dmin);
}

float chebyshev(Point a, Point b) {
    int dx = a.x - b.x;
    int dy = a.y - b.y;
    if (dx < 0) dx = -dx;
    if (dy < 0) dy = -dy;
    return dx > dy ? dx : dy;
}

float dist(Point a, Point b) {
    float dx = a.x - b.x;
    float dy = a.y - b.y;
    return sqrtImpl(dx * dx + dy * dy);
}

float heuristic(Point a, Point b, HeuristicType type) {
    final switch (type) {
        case HeuristicType.Manhattan:  return manhattan(a, b);
        case HeuristicType.Euclidean:  return euclidean(a, b);
        case HeuristicType.Octile:     return octile(a, b);
        case HeuristicType.Chebyshev:  return chebyshev(a, b);
    }
}
