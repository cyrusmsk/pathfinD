import parin;
import pathfind.types : Point;
import pathfind.grid : Grid;
import pathfind.dstarlite : DStarLite;
import pathfind.astar : AStar;
import pathfind.biastar : BiAStar;
import pathfind.jps : JPS;
import pathfind.theta : ThetaStar;

enum CELL = 32;
enum GAP = 2;
enum GW = 10;
enum GH = 10;
enum GX = 160;
enum GY = 64;
enum STEP = CELL + GAP;

int algoIdx;
Grid* grid;
Point startPt = Point(0, 0);
Point goalPt = Point(9, 9);
Point[256] pathBuf;
int pathLen;
bool pathOk;

__gshared IStr[5] algoNames = ["D* Lite", "A*", "BiA*", "JPS", "Theta*"];
__gshared IStr[5] algoDesc = [
    "incremental replanning (dynamic obstacles)",
    "classic shortest path",
    "bidirectional search (faster on open grids)",
    "jump-point pruning (open corridors)",
    "any-angle smoothing (line-of-sight shortcuts)"
];

void ready() {
    lockResolution(640, 480);
    setWindowTitle("Pathfind Visualization");
    grid = new Grid(GW, GH);
    algoIdx = 1;
    runAlgo();
}

Vec2 cellPos(int x, int y) {
    return Vec2(GX + x * STEP, GY + y * STEP);
}

bool toCell(Vec2 sp, ref int x, ref int y) {
    x = cast(int)(sp.x - GX) / STEP;
    y = cast(int)(sp.y - GY) / STEP;
    return x >= 0 && x < GW && y >= 0 && y < GH;
}

void runAlgo() {
    pathOk = false;
    pathLen = 0;

    final switch (algoIdx) {
        case 0: {
            // Reset D* Lite grid state (g/rhs arrays carry across calls)
            foreach (i; 0 .. GW * GH) { grid.setG(i, float.infinity); grid.setRHS(i, float.infinity); }
            auto a = DStarLite(grid, startPt, goalPt);
            a.computeShortestPath();
            auto pos = a.startId();
            auto gid = a.goalId();
            int cnt;
            pathLen = 0;
            while (pos != gid && cnt < 300) {
                auto nxt = a.getNext();
                if (nxt < 0) break;
                pathBuf[pathLen++] = grid.point(pos);
                a.moveTo(nxt);
                a.computeShortestPath();
                pos = nxt;
                cnt++;
            }
            if (pos == gid) {
                pathBuf[pathLen++] = grid.point(gid);
                pathOk = true;
            }
            break;
        }
        case 1: {
            auto a = AStar(grid, startPt, goalPt);
            if (a.compute()) { pathOk = true; pathLen = a.pathLength(); foreach (i; 0 .. pathLen) pathBuf[i] = a.pathPoint(i); }
            break;
        }
        case 2: {
            auto a = BiAStar(grid, startPt, goalPt);
            if (a.compute()) { pathOk = true; pathLen = a.pathLength(); foreach (i; 0 .. pathLen) pathBuf[i] = a.pathPoint(i); }
            break;
        }
        case 3: {
            auto a = JPS(grid, startPt, goalPt);
            if (a.compute()) { pathOk = true; pathLen = a.pathLength(); foreach (i; 0 .. pathLen) pathBuf[i] = a.pathPoint(i); }
            break;
        }
        case 4: {
            auto a = ThetaStar(grid, startPt, goalPt);
            if (a.compute()) { pathOk = true; pathLen = a.pathLength(); foreach (i; 0 .. pathLen) pathBuf[i] = a.pathPoint(i); }
            break;
        }
    }
}

bool isOnPath(int x, int y) {
    foreach (i; 0 .. pathLen) {
        if (pathBuf[i].x == x && pathBuf[i].y == y) return true;
    }
    return false;
}

Rgba rgb(ubyte r, ubyte g, ubyte b) { return Rgba(r, g, b); }

bool update(float dt) {
    if (isPressed(Keyboard.n1)) { algoIdx = 0; runAlgo(); }
    if (isPressed(Keyboard.n2)) { algoIdx = 1; runAlgo(); }
    if (isPressed(Keyboard.n3)) { algoIdx = 2; runAlgo(); }
    if (isPressed(Keyboard.n4)) { algoIdx = 3; runAlgo(); }
    if (isPressed(Keyboard.n5)) { algoIdx = 4; runAlgo(); }
    if (isPressed(Keyboard.space)) runAlgo();
    if (isPressed(Keyboard.c)) { grid.reset(); runAlgo(); }
    if (isPressed(Keyboard.r)) { grid.reset(); pathLen = 0; pathOk = false; }

    int cx, cy;
    bool inGrid = toCell(mouse(), cx, cy);
    int hoverId = inGrid ? grid.idx(Point(cx, cy)) : -1;

    if (isPressed(Mouse.left) && inGrid) {
        bool isStart = cx == startPt.x && cy == startPt.y;
        bool isGoal = cx == goalPt.x && cy == goalPt.y;
        if (!isStart && !isGoal) {
            grid.setObstacle(hoverId, !grid.isObstacle(hoverId));
            runAlgo();
        }
    }

    if (isPressed(Mouse.right) && inGrid && hoverId >= 0 && !grid.isObstacle(hoverId)) {
        startPt = Point(cx, cy);
        runAlgo();
    }

    if (isPressed(Keyboard.g) && inGrid && hoverId >= 0 && !grid.isObstacle(hoverId)) {
        goalPt = Point(cx, cy);
        runAlgo();
    }

    setWindowBackgroundColor(Rgba(20, 20, 30));

    drawText(fmt("[1-5]: {}  Spc=run  C=clr  R=rst", algoNames[algoIdx]), Vec2(8), DrawOptions(white));
    drawText(algoDesc[algoIdx], Vec2(8, 14), DrawOptions(Rgba(200, 200, 100)));
    if (pathOk) {
        drawText(fmt("Path: {} steps", pathLen), Vec2(8, 30), DrawOptions(green));
    } else {
        drawText("No path found", Vec2(8, 30), DrawOptions(Rgba(255, 100, 100)));
    }
    drawText("LMB=toggle  RMB=start  G=goal", Vec2(8, 48), DrawOptions(Rgba(180, 180, 180)));

    foreach (y; 0 .. GH) {
        foreach (x; 0 .. GW) {
            auto pos = cellPos(x, y);
            int id = grid.idx(Point(x, y));
            Rgba col;

            if (grid.isObstacle(id)) {
                col = rgb(80, 70, 70);
            } else if (x == startPt.x && y == startPt.y) {
                col = rgb(60, 200, 60);
            } else if (x == goalPt.x && y == goalPt.y) {
                col = rgb(220, 50, 50);
            } else if (isOnPath(x, y)) {
                col = rgb(50, 120, 220);
            } else {
                col = rgb(180, 180, 190);
            }

            if (id == hoverId) {
                auto br = cast(ubyte)min(col.r + 30, 255);
                auto bg = cast(ubyte)min(col.g + 30, 255);
                auto bb = cast(ubyte)min(col.b + 30, 255);
                col = Rgba(br, bg, bb);
            }

            drawRect(Rect(pos, CELL, CELL), col);
        }
    }

    // Draw path as lines connecting waypoints (supports JPS jumps & Theta* any-angle)
    if (pathOk && pathLen > 1) {
        foreach (i; 0 .. pathLen - 1) {
            auto p1 = cellPos(pathBuf[i].x, pathBuf[i].y);
            auto p2 = cellPos(pathBuf[i + 1].x, pathBuf[i + 1].y);
            auto c1 = Vec2(p1.x + CELL / 2, p1.y + CELL / 2);
            auto c2 = Vec2(p2.x + CELL / 2, p2.y + CELL / 2);
            drawLine(Line(c1, c2), Rgba(50, 160, 255), 4);
        }
    }

    return false;
}

mixin runGame!(ready, update, null);
