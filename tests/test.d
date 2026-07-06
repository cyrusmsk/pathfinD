version (D_BetterC) {
    import core.stdc.stdio : printf;
} else {
    import std.stdio : writeln, writefln;
}

import pathfind;

int runTests() {
    int passed = 0;
    int failed = 0;
    int total = 0;

    void check(string name, bool condition) {
        total++;
        version (D_BetterC) {
            if (condition) {
                printf("  PASS: %s\n", name.ptr);
                passed++;
            } else {
                printf("  FAIL: %s\n", name.ptr);
                failed++;
            }
        } else {
            if (condition) {
                writeln("  PASS: ", name);
                passed++;
            } else {
                writeln("  FAIL: ", name);
                failed++;
            }
        }
    }

    void heading(string name) {
        version (D_BetterC) {
            printf("%s\n", name.ptr);
        } else {
            writeln(name);
        }
    }

    heading("=== Test 1: Open grid - find direct path ===");
    version (D_BetterC) {
        auto grid = Grid.make(10, 10);
        auto dst = DStarLite.make(&grid, Point(0, 0), Point(9, 9));
    } else {
        auto grid = new Grid(10, 10);
        auto dst = DStarLite(grid, Point(0, 0), Point(9, 9));
    }

    dst.computeShortestPath();
    int pos = dst.startId();
    int goal = dst.goalId();
    int steps = 0;

    while (pos != goal && steps < 100) {
        auto next = dst.getNext();
        check("next step exists", next >= 0);
        if (next < 0) break;
        dst.moveTo(next);
        dst.computeShortestPath();
        pos = next;
        steps++;
    }
    check("reached goal", pos == goal);

    version (D_BetterC) {
        grid.dispose();
        dst.dispose();
    }

    heading("");
    heading("=== Test 2: Grid with obstacle wall (partial) ===");
    version (D_BetterC) {
        auto grid2 = Grid.make(10, 10);
        auto dst2 = DStarLite.make(&grid2, Point(0, 0), Point(9, 9));
    } else {
        auto grid2 = new Grid(10, 10);
        auto dst2 = DStarLite(grid2, Point(0, 0), Point(9, 9));
    }

    foreach (y; 3 .. 8)
        grid2.setObstacle(grid2.idx(Point(5, y)), true);
    dst2.computeShortestPath();

    pos = dst2.startId();
    goal = dst2.goalId();
    steps = 0;
    while (pos != goal && steps < 200) {
        auto next = dst2.getNext();
        check("next step around wall", next >= 0);
        if (next < 0) break;
        dst2.moveTo(next);
        dst2.computeShortestPath();
        pos = next;
        steps++;
    }
    check("reached goal around wall", pos == goal);

    version (D_BetterC) {
        grid2.dispose();
        dst2.dispose();
    }

    heading("");
    heading("=== Test 3: No path ===");
    version (D_BetterC) {
        auto grid3 = Grid.make(5, 5);
    } else {
        auto grid3 = new Grid(5, 5);
    }

    foreach (x; 0 .. 5)
        grid3.setObstacle(grid3.idx(Point(x, 2)), true);

    version (D_BetterC) {
        auto dst3 = DStarLite.make(&grid3, Point(0, 0), Point(4, 4));
    } else {
        auto dst3 = DStarLite(grid3, Point(0, 0), Point(4, 4));
    }
    dst3.computeShortestPath();
    auto next = dst3.getNext();
    check("no path returns -1", next == -1);

    version (D_BetterC) {
        grid3.dispose();
        dst3.dispose();
    }

    heading("");
    heading("=== Test 4: Start == Goal ===");
    version (D_BetterC) {
        auto grid4 = Grid.make(5, 5);
        auto dst4 = DStarLite.make(&grid4, Point(2, 2), Point(2, 2));
    } else {
        auto grid4 = new Grid(5, 5);
        auto dst4 = DStarLite(grid4, Point(2, 2), Point(2, 2));
    }
    dst4.computeShortestPath();
    auto n = dst4.getNext();
    check("start==goal, no move needed", n == -1);
    check("g at goal is 0", grid4.g(dst4.goalId()) == 0);
    check("rhs at goal is 0", grid4.rhs(dst4.goalId()) == 0);

    version (D_BetterC) {
        grid4.dispose();
        dst4.dispose();
    }

    heading("");
    heading("=== Test 5: Replan after new obstacle ===");
    version (D_BetterC) {
        auto grid5 = Grid.make(10, 10);
        auto dst5 = DStarLite.make(&grid5, Point(0, 0), Point(9, 0));
    } else {
        auto grid5 = new Grid(10, 10);
        auto dst5 = DStarLite(grid5, Point(0, 0), Point(9, 0));
    }
    dst5.computeShortestPath();
    pos = dst5.startId();
    goal = dst5.goalId();
    steps = 0;
    while (pos != goal && steps < 100) {
        auto nxt = dst5.getNext();
        if (nxt < 0) break;
        dst5.moveTo(nxt);
        dst5.computeShortestPath();
        pos = nxt;
        steps++;
    }
    check("reached goal in open grid", pos == goal);

    heading("");
    heading("=== Test 6: Obstacle cleared ===");
    version (D_BetterC) {
        auto grid6 = Grid.make(5, 5);
        auto dst6 = DStarLite.make(&grid6, Point(0, 0), Point(4, 4));
    } else {
        auto grid6 = new Grid(5, 5);
        auto dst6 = DStarLite(grid6, Point(0, 0), Point(4, 4));
    }

    grid6.setObstacle(grid6.idx(Point(2, 2)), true);
    dst6.computeShortestPath();
    pos = dst6.startId();
    goal = dst6.goalId();
    steps = 0;
    while (pos != goal && steps < 50) {
        auto nxt = dst6.getNext();
        if (nxt < 0) break;
        dst6.moveTo(nxt);
        dst6.computeShortestPath();
        pos = nxt;
        steps++;
    }
    check("reached goal with obstacle", pos == goal);

    // Clear obstacle mid-path and replan
    grid6.setObstacle(grid6.idx(Point(2, 2)), false);
    dst6.clearObstacle(Point(2, 2));
    dst6.computeShortestPath();

    pos = dst6.startId();
    while (pos != goal && steps < 50) {
        auto nxt = dst6.getNext();
        if (nxt < 0) break;
        dst6.moveTo(nxt);
        dst6.computeShortestPath();
        pos = nxt;
        steps++;
    }
    check("reached goal after clearing obstacle", pos == goal);

    version (D_BetterC) {
        grid6.dispose();
        dst6.dispose();
    }

    // === New algorithm tests ===

    heading("");
    heading("=== A* Test 1: Open grid ===");
    version (D_BetterC) {
        auto ag = Grid.make(10, 10);
        auto ast = AStar.make(&ag, Point(0, 0), Point(9, 9));
    } else {
        auto ag = new Grid(10, 10);
        auto ast = AStar(ag, Point(0, 0), Point(9, 9));
    }
    check("A* path found", ast.compute());
    check("A* path has points", ast.pathLength() >= 2);
    check("A* first point is start", ast.pathPoint(0).x == 0 && ast.pathPoint(0).y == 0);
    check("A* last point is goal", ast.pathPoint(ast.pathLength() - 1).x == 9 && ast.pathPoint(ast.pathLength() - 1).y == 9);
    version (D_BetterC) { ag.dispose(); ast.dispose(); }

    heading("");
    heading("=== A* Test 2: With obstacles ===");
    version (D_BetterC) {
        auto ag2 = Grid.make(10, 10);
    } else {
        auto ag2 = new Grid(10, 10);
    }
    foreach (y; 3 .. 8)
        ag2.setObstacle(ag2.idx(Point(5, y)), true);
    version (D_BetterC) {
        auto ast2 = AStar.make(&ag2, Point(0, 0), Point(9, 9));
    } else {
        auto ast2 = AStar(ag2, Point(0, 0), Point(9, 9));
    }
    check("A* obstacle path found", ast2.compute());
    check("A* obstacle path length > 18", ast2.pathLength() > 18);
    version (D_BetterC) { ag2.dispose(); ast2.dispose(); }

    heading("");
    heading("=== A* Test 3: No path ===");
    version (D_BetterC) {
        auto ag3 = Grid.make(5, 5);
    } else {
        auto ag3 = new Grid(5, 5);
    }
    foreach (x; 0 .. 5)
        ag3.setObstacle(ag3.idx(Point(x, 2)), true);
    version (D_BetterC) {
        auto ast3 = AStar.make(&ag3, Point(0, 0), Point(4, 4));
    } else {
        auto ast3 = AStar(ag3, Point(0, 0), Point(4, 4));
    }
    check("A* no path returns false", !ast3.compute());
    version (D_BetterC) { ag3.dispose(); ast3.dispose(); }

    heading("");
    heading("=== A* Test 4: Euclidean heuristic ===");
    version (D_BetterC) {
        auto ag4 = Grid.make(10, 10);
        auto ast4 = AStar.make(&ag4, Point(0, 0), Point(9, 9), HeuristicType.Euclidean);
    } else {
        auto ag4 = new Grid(10, 10);
        auto ast4 = AStar(ag4, Point(0, 0), Point(9, 9), HeuristicType.Euclidean);
    }
    check("A* Euclidean path found", ast4.compute());
    version (D_BetterC) { ag4.dispose(); ast4.dispose(); }

    heading("");
    heading("=== BiA* Test 1: Open grid ===");
    version (D_BetterC) {
        auto bg = Grid.make(10, 10);
        auto bi = BiAStar.make(&bg, Point(0, 0), Point(9, 9));
    } else {
        auto bg = new Grid(10, 10);
        auto bi = BiAStar(bg, Point(0, 0), Point(9, 9));
    }
    check("BiA* path found", bi.compute());
    check("BiA* first point is start", bi.pathPoint(0).x == 0 && bi.pathPoint(0).y == 0);
    check("BiA* last point is goal", bi.pathPoint(bi.pathLength() - 1).x == 9 && bi.pathPoint(bi.pathLength() - 1).y == 9);
    version (D_BetterC) { bg.dispose(); bi.dispose(); }

    heading("");
    heading("=== BiA* Test 2: With obstacles ===");
    version (D_BetterC) {
        auto bg2 = Grid.make(10, 10);
    } else {
        auto bg2 = new Grid(10, 10);
    }
    foreach (y; 3 .. 8)
        bg2.setObstacle(bg2.idx(Point(5, y)), true);
    version (D_BetterC) {
        auto bi2 = BiAStar.make(&bg2, Point(0, 0), Point(9, 9));
    } else {
        auto bi2 = BiAStar(bg2, Point(0, 0), Point(9, 9));
    }
    check("BiA* obstacle path found", bi2.compute());
    version (D_BetterC) { bg2.dispose(); bi2.dispose(); }

    heading("");
    heading("=== BiA* Test 3: No path ===");
    version (D_BetterC) {
        auto bg3 = Grid.make(5, 5);
    } else {
        auto bg3 = new Grid(5, 5);
    }
    foreach (x; 0 .. 5)
        bg3.setObstacle(bg3.idx(Point(x, 2)), true);
    version (D_BetterC) {
        auto bi3 = BiAStar.make(&bg3, Point(0, 0), Point(4, 4));
    } else {
        auto bi3 = BiAStar(bg3, Point(0, 0), Point(4, 4));
    }
    check("BiA* no path returns false", !bi3.compute());
    version (D_BetterC) { bg3.dispose(); bi3.dispose(); }

    heading("");
    heading("=== JPS Test 1: Open grid ===");
    version (D_BetterC) {
        auto jg = Grid.make(10, 10);
        auto jps = JPS.make(&jg, Point(0, 0), Point(9, 9));
    } else {
        auto jg = new Grid(10, 10);
        auto jps = JPS(jg, Point(0, 0), Point(9, 9));
    }
    check("JPS path found", jps.compute());
    check("JPS first point is start", jps.pathPoint(0).x == 0 && jps.pathPoint(0).y == 0);
    check("JPS last point is goal", jps.pathPoint(jps.pathLength() - 1).x == 9 && jps.pathPoint(jps.pathLength() - 1).y == 9);
    version (D_BetterC) { jg.dispose(); jps.dispose(); }

    heading("");
    heading("=== JPS Test 2: With obstacles ===");
    version (D_BetterC) {
        auto jg2 = Grid.make(10, 10);
    } else {
        auto jg2 = new Grid(10, 10);
    }
    foreach (y; 3 .. 8)
        jg2.setObstacle(jg2.idx(Point(5, y)), true);
    version (D_BetterC) {
        auto jps2 = JPS.make(&jg2, Point(0, 0), Point(9, 9));
    } else {
        auto jps2 = JPS(jg2, Point(0, 0), Point(9, 9));
    }
    check("JPS obstacle path found", jps2.compute());
    version (D_BetterC) { jg2.dispose(); jps2.dispose(); }

    heading("");
    heading("=== JPS Test 3: No path ===");
    version (D_BetterC) {
        auto jg3 = Grid.make(5, 5);
    } else {
        auto jg3 = new Grid(5, 5);
    }
    foreach (x; 0 .. 5)
        jg3.setObstacle(jg3.idx(Point(x, 2)), true);
    version (D_BetterC) {
        auto jps3 = JPS.make(&jg3, Point(0, 0), Point(4, 4));
    } else {
        auto jps3 = JPS(jg3, Point(0, 0), Point(4, 4));
    }
    check("JPS no path returns false", !jps3.compute());
    version (D_BetterC) { jg3.dispose(); jps3.dispose(); }

    heading("");
    heading("=== Theta* Test 1: Open grid ===");
    version (D_BetterC) {
        auto tg = Grid.make(10, 10);
        auto th = ThetaStar.make(&tg, Point(0, 0), Point(9, 9));
    } else {
        auto tg = new Grid(10, 10);
        auto th = ThetaStar(tg, Point(0, 0), Point(9, 9));
    }
    check("Theta* path found", th.compute());
    check("Theta* first point is start", th.pathPoint(0).x == 0 && th.pathPoint(0).y == 0);
    check("Theta* last point is goal", th.pathPoint(th.pathLength() - 1).x == 9 && th.pathPoint(th.pathLength() - 1).y == 9);
    version (D_BetterC) { tg.dispose(); th.dispose(); }

    heading("");
    heading("=== Theta* Test 2: With obstacles ===");
    version (D_BetterC) {
        auto tg2 = Grid.make(10, 10);
    } else {
        auto tg2 = new Grid(10, 10);
    }
    foreach (y; 3 .. 8)
        tg2.setObstacle(tg2.idx(Point(5, y)), true);
    version (D_BetterC) {
        auto th2 = ThetaStar.make(&tg2, Point(0, 0), Point(9, 9));
    } else {
        auto th2 = ThetaStar(tg2, Point(0, 0), Point(9, 9));
    }
    check("Theta* obstacle path found", th2.compute());
    version (D_BetterC) { tg2.dispose(); th2.dispose(); }

    heading("");
    heading("=== Theta* Test 3: No path ===");
    version (D_BetterC) {
        auto tg3 = Grid.make(5, 5);
    } else {
        auto tg3 = new Grid(5, 5);
    }
    foreach (x; 0 .. 5)
        tg3.setObstacle(tg3.idx(Point(x, 2)), true);
    version (D_BetterC) {
        auto th3 = ThetaStar.make(&tg3, Point(0, 0), Point(4, 4));
    } else {
        auto th3 = ThetaStar(tg3, Point(0, 0), Point(4, 4));
    }
    check("Theta* no path returns false", !th3.compute());
    version (D_BetterC) { tg3.dispose(); th3.dispose(); }

    heading("");
    heading("=== Path consistency across algorithms ===");
    // A*, BiA*, JPS should all produce same-length paths in open grid with Manhattan heuristic
    version (D_BetterC) {
        auto cg = Grid.make(10, 10);
        auto ca = AStar.make(&cg, Point(0, 0), Point(9, 9));
        auto cb = BiAStar.make(&cg, Point(0, 0), Point(9, 9));
        auto cj = JPS.make(&cg, Point(0, 0), Point(9, 9));
        auto ct = ThetaStar.make(&cg, Point(0, 0), Point(9, 9));
    } else {
        auto cg = new Grid(10, 10);
        auto ca = AStar(cg, Point(0, 0), Point(9, 9));
        auto cb = BiAStar(cg, Point(0, 0), Point(9, 9));
        auto cj = JPS(cg, Point(0, 0), Point(9, 9));
        auto ct = ThetaStar(cg, Point(0, 0), Point(9, 9));
    }
    ca.compute();
    cb.compute();
    cj.compute();
    ct.compute();
    check("A* path length 19", ca.pathLength() == 19);
    check("BiA* path length 19", cb.pathLength() == 19);
    check("JPS path length <= 19", cj.pathLength() <= 19);
    check("Theta* path length >= 2", ct.pathLength() >= 2);
    version (D_BetterC) { cg.dispose(); ca.dispose(); cb.dispose(); cj.dispose(); ct.dispose(); }

    // Print summary
    version (D_BetterC) {
        printf("\nResults: %d tests, %d passed, %d failed\n", total, passed, failed);
    } else {
        writefln("\nResults: %s tests, %s passed, %s failed", total, passed, failed);
    }

    return failed;
}

version (D_BetterC) {
    extern(C) int main() {
        return runTests();
    }
} else {
    import std.conv : to;
    int main() {
        return runTests();
    }
}
