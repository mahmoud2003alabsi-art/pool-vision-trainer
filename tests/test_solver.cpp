// test_solver.cpp — unit tests for the geometry core and the shot solver.
// Plain asserts, no framework. Exits 0 on success.
#include "pool/solver.hpp"

#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

using namespace pool;

namespace {

int g_checks = 0;

void expectNear(double got, double want, double tol, const char* what) {
    ++g_checks;
    if (std::fabs(got - want) > tol) {
        std::fprintf(stderr, "FAIL %s: got %.4f want %.4f (tol %.4f)\n", what,
                     got, want, tol);
        std::exit(1);
    }
}

void expectTrue(bool cond, const char* what) {
    ++g_checks;
    if (!cond) {
        std::fprintf(stderr, "FAIL %s\n", what);
        std::exit(1);
    }
}

TableSpec stdTable() {
    TableSpec t;
    t.w = 900; t.h = 450; t.ballR = 12; t.pocketR = 22;
    t.pockets = {
        {{0, 0}}, {{450, 0}}, {{900, 0}},
        {{0, 450}}, {{450, 450}}, {{900, 450}},
    };
    return t;
}

}  // namespace

int main() {
    // ---------------- geometry primitives ----------------
    // Reflect across x-axis (y = 0).
    Vec2 r1 = reflectPoint({3, 4}, {0, 0}, {1, 0});
    expectNear(r1.x, 3, 1e-9, "reflect x-axis: x");
    expectNear(r1.y, -4, 1e-9, "reflect x-axis: y");
    // Reflect across vertical line x = 5.
    Vec2 r2 = reflectPoint({2, 3}, {5, 0}, {0, 1});
    expectNear(r2.x, 8, 1e-9, "reflect x=5: x");
    expectNear(r2.y, 3, 1e-9, "reflect x=5: y");

    // Segment-point distance: closest point inside vs clamped.
    expectNear(segPointDist({0, 0}, {10, 0}, {5, 3}), 3, 1e-9, "seg dist interior");
    expectNear(segPointDist({0, 0}, {10, 0}, {-4, 0}), 4, 1e-9, "seg dist clamped");

    // Segment vs circle.
    expectTrue(segHitsCircle({0, 0}, {10, 0}, {5, 2}, 3), "seg circle hit");
    expectTrue(!segHitsCircle({0, 0}, {10, 0}, {5, 5}, 3), "seg circle miss");

    // Segment vs infinite line crossing.
    Vec2 hit;
    expectTrue(segLineHit({0, 100}, {100, -100}, {0, 0}, {1, 0}, hit),
               "seg line hit exists");
    expectNear(hit.y, 0, 1e-9, "seg line hit y");
    expectNear(hit.x, 50, 1e-9, "seg line hit x");

    // 30-degree cut: cue aims along +x, object placed so line of centers
    // is 30 degrees off the aim direction.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(3);
        balls[0].kind = "cue";  balls[0].pos = {200, 300};   // cue
        balls[1].kind = "solid";                                 // object
        balls[2].kind = "stripe"; balls[2].pos = {700, 100};     // bystander

        double R = t.ballR;
        // Aim direction (1,0). Ghost at 50 px ahead of the cue.
        Vec2 ghost{250, 300};
        Vec2 dir{std::cos(30 * kPi / 180), std::sin(30 * kPi / 180)};
        balls[1].pos = ghost + dir * (2 * R);  // object center
        // Pocket along dir.
        t.pockets[5].pos = balls[1].pos + dir * 150;

        Solver solver(t, balls, 0);
        Shot s = solver.solveDirect(1, 5);
        expectTrue(s.feasible, "direct 30deg feasible");
        expectNear(s.cutDeg, 30.0, 0.5, "direct cut angle");
        expectNear(s.ghost.x, 250, 1e-6, "ghost x");
        expectNear(s.ghost.y, 300, 1e-6, "ghost y");
        expectTrue(s.confidence > 0 && s.confidence <= 1, "confidence range");
        // Tangent direction is perpendicular to the line of centers.
        double dot = s.tangentDir.norm().dot(dir);
        expectNear(std::fabs(dot), 0.0, 1e-6, "tangent perpendicular");
    }

    // Obstruction: a ball sitting on the cue->ghost path must be detected.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(3);
        balls[0].kind = "cue";    balls[0].pos = {100, 225};
        balls[1].kind = "solid";  balls[1].pos = {500, 225};
        balls[2].kind = "stripe"; balls[2].pos = {300, 228};  // blocks the path
        t.pockets[2].pos = {900, 225};

        Solver solver(t, balls, 0);
        Shot s = solver.solveDirect(1, 2);
        expectTrue(!s.feasible, "blocked direct rejected");
        expectTrue(s.note.find("blocked") != std::string::npos,
                   "blocked note mentions blocking");
    }

    // Ghost ball: straight full-ball shot straight down into a side pocket.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {300, 30};   // above the object
        balls[1].kind = "solid"; balls[1].pos = {300, 100};
        t.pockets[4].pos = {300, 450};  // bottom side pocket, straight below
        Solver solver(t, balls, 0);
        Shot s = solver.solveDirect(1, 4);
        expectTrue(s.feasible, "straight shot feasible");
        expectNear(s.ghost.x, 300, 1e-9, "straight ghost x");
        expectNear(s.ghost.y, 100 - 2 * 12, 1e-9, "straight ghost y");
        expectNear(s.cutDeg, 0.0, 1e-6, "straight cut 0");
    }

    // KICK 1 rail: reflect across the top rail (y = 0).
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {100, 100};
        balls[1].kind = "solid"; balls[1].pos = {300, 300};

        Solver solver(t, balls, 0);
        Shot s = solver.solveKick(1, {0});
        expectTrue(s.feasible, "kick 1 rail feasible");
        expectTrue(s.cuePath.size() == 3, "kick path C -> rail -> ghost");
        Vec2 bounce = s.cuePath[1];
        expectNear(bounce.y, 0, 1e-9, "kick bounce on top rail");
        expectNear(bounce.x, 150, 1e-9, "kick bounce x (mirror math)");
        // Regression: the path must stop at the contact point, 2R short of
        // the object center — never at the center itself.
        expectNear(s.cuePath.back().dist({300, 300}), 2 * 12, 1e-6,
                   "kick ends 2R from object");
        expectNear(s.ghost.dist(s.cuePath.back()), 0.0, 1e-9,
                   "kick ghost == path end");
        expectTrue(s.confidence > 0 && s.confidence <= 1, "kick confidence range");
    }

    // BANK 1 rail: object departs straight up, bounces on the top rail and
    // comes straight back down into a side pocket below it.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {500, 220};
        balls[1].kind = "solid"; balls[1].pos = {300, 100};
        t.pockets[4].pos = {300, 450};  // fold (300,450) across y=0 -> (300,-450)
        Solver solver(t, balls, 0);
        Shot s = solver.solveBank(1, 4, {0});
        expectTrue(s.feasible, "bank straight-up feasible");
        expectNear(s.ghost.x, 300, 1e-9, "bank ghost x");
        // Ghost lies 2R below the object (departure direction points up).
        expectNear(s.ghost.y, 100 + 2 * 12, 1e-9, "bank ghost y (2R below)");
        expectTrue(s.objPath.size() >= 3, "bank object path has bounce");
        expectNear(s.objPath[1].y, 0, 1e-9, "bank bounce on top rail");
    }

    // 2-rail kick consistency: bounce points land on the requested rails in
    // order and the final segment stops at the ghost contact point, 2R short
    // of the object ball.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {120, 340};
        balls[1].kind = "solid"; balls[1].pos = {700, 120};

        Solver solver(t, balls, 0);
        Shot s = solver.solveKick(1, {3, 0});  // left rail then top rail
        if (s.feasible) {
            expectTrue(s.cuePath.size() == 4, "kick 2-rail path length");
            expectNear(s.cuePath[1].x, 0, 1e-9, "2-rail bounce1 on left rail");
            expectNear(s.cuePath[2].y, 0, 1e-9, "2-rail bounce2 on top rail");
            expectNear(s.cuePath.back().dist({700, 120}), 2 * 12, 1e-6,
                       "2-rail kick ends 2R from object");
        }
        // Feasibility itself depends on whether bounce points fall within
        // rail extents; the solver must never return a path with a bounce
        // outside a rail extent.
        for (size_t i = 0; i < s.cuePath.size(); ++i) {
            const Vec2& p = s.cuePath[i];
            expectTrue(p.x >= -1e-6 && p.x <= t.w + 1e-6 && p.y >= -1e-6 &&
                           p.y <= t.h + 1e-6,
                       "kick path stays in field");
        }
    }

    // allShots: scene with a clean direct shot must include it ranked first;
    // every returned shot is feasible with confidence in (0, 1].
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(4);
        balls[0].kind = "cue";   balls[0].pos = {380, 120};
        balls[1].kind = "solid"; balls[1].pos = {520, 180};   // red 3
        balls[2].kind = "stripe"; balls[2].pos = {620, 350};  // 12
        balls[3].kind = "black"; balls[3].pos = {700, 380};   // 8

        Solver solver(t, balls, 0, SolverOptions{2, 80.0, 0.98});
        std::vector<Shot> shots = solver.allShots();
        expectTrue(!shots.empty(), "allShots non-empty");
        for (const auto& s : shots) {
            expectTrue(s.feasible, "allShots feasible only");
            expectTrue(s.confidence > 0 && s.confidence <= 1, "conf range");
        }
        // The curated geometry must yield the direct red->corner shot.
        bool hasDirect = false;
        for (const auto& s : shots)
            if (s.typeName == "direct" && s.objectIdx == 1) hasDirect = true;
        expectTrue(hasDirect, "direct shot for ball 1 exists");
        // Sorted by confidence, descending.
        for (size_t i = 0; i + 1 < shots.size(); ++i)
            expectTrue(shots[i].confidence >= shots[i + 1].confidence,
                       "shots sorted desc");
    }

    // max-rails 0: the solver must generate direct shots only — no bank or
    // kick paths with rail bounces.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(3);
        balls[0].kind = "cue";    balls[0].pos = {380, 120};
        balls[1].kind = "solid";  balls[1].pos = {520, 180};
        balls[2].kind = "stripe"; balls[2].pos = {620, 350};

        Solver solver(t, balls, 0, SolverOptions{0, 80.0, 0.98});
        std::vector<Shot> shots = solver.allShots();
        expectTrue(!shots.empty(), "max-rails 0 non-empty");
        for (const auto& s : shots)
            expectTrue(s.typeName == "direct", "max-rails 0 yields direct only");
    }

    // Cut-too-thin rejection: object almost behind the cue's back.
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {100, 225};
        balls[1].kind = "solid"; balls[1].pos = {400, 225};
        // Pocket almost directly left of the object -> cut ~180 deg.
        t.pockets[3].pos = {150, 225};
        Solver solver(t, balls, 0);
        Shot s = solver.solveDirect(1, 3);
        expectTrue(!s.feasible, "impossible cut rejected");
    }

    // ---------------- input guards ----------------
    // Every public solver entry point takes indices that ultimately come from
    // the detector or from a CLI flag. They used to be subscripted unchecked:
    // a bad object index read past the end of the ball list and
    // solveKick(obj, {}) dereferenced hits.back() on an EMPTY vector (SEGV).
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].id = 0; balls[0].kind = "cue";   balls[0].pos = {380, 120};
        balls[1].id = 3; balls[1].kind = "solid"; balls[1].pos = {520, 180};
        Solver solver(t, balls, 0);

        // Out-of-range / negative object index.
        for (int bad : {-1, 2, 5, 1000}) {
            Shot s = solver.solveDirect(bad, 0);
            expectTrue(!s.feasible, "direct: bad object index rejected");
            Shot b = solver.solveBank(bad, 0, {1});
            expectTrue(!b.feasible, "bank: bad object index rejected");
            Shot k = solver.solveKick(bad, {1});
            expectTrue(!k.feasible, "kick: bad object index rejected");
        }
        // Out-of-range / negative pocket index.
        for (int bad : {-1, 6, 99}) {
            Shot s = solver.solveDirect(1, bad);
            expectTrue(!s.feasible, "direct: bad pocket index rejected");
            Shot b = solver.solveBank(1, bad, {1});
            expectTrue(!b.feasible, "bank: bad pocket index rejected");
        }
        // Object == cue is not a shot.
        expectTrue(!solver.solveDirect(0, 0).feasible, "direct: cue as object");
        expectTrue(!solver.solveBank(0, 0, {1}).feasible, "bank: cue as object");
        expectTrue(!solver.solveKick(0, {1}).feasible, "kick: cue as object");
        // Bad rail indices (only 0..3 exist).
        for (const std::vector<int>& rails :
             {std::vector<int>{-1}, std::vector<int>{4}, std::vector<int>{0, 9},
              std::vector<int>{7, 2}}) {
            expectTrue(!solver.solveBank(1, 0, rails).feasible,
                       "bank: bad rail index rejected");
            expectTrue(!solver.solveKick(1, rails).feasible,
                       "kick: bad rail index rejected");
        }
        // THE regression: an empty rail list. Used to segfault.
        Shot k0 = solver.solveKick(1, {});
        expectTrue(!k0.feasible, "kick with no rails rejected");
        expectTrue(k0.note == "kick needs a rail", "kick empty-rail note");
        // Empty rails for a bank shot: legal (it degenerates to a straight
        // path), but it must not crash either.
        solver.solveBank(1, 0, {});
        // A valid kick still works after all the guards.
        expectTrue(solver.solveKick(1, {1}).typeName == "kick", "kick type");
    }

    // No cue ball / cue index out of range: allShots() and every solver must
    // degrade to "nothing feasible" instead of reading balls_[-1].
    {
        TableSpec t = stdTable();
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {380, 120};
        balls[1].kind = "solid"; balls[1].pos = {520, 180};

        Solver none(t, balls, -1);
        expectTrue(none.allShots().empty(), "cueIdx -1 yields no shots");
        expectTrue(!none.solveDirect(1, 0).feasible, "cueIdx -1 direct");
        expectTrue(!none.solveKick(1, {1}).feasible, "cueIdx -1 kick");

        Solver oob(t, balls, 7);
        expectTrue(oob.allShots().empty(), "cueIdx out of range yields nothing");
        expectTrue(!oob.solveDirect(1, 0).feasible, "cueIdx out of range direct");
        expectTrue(!oob.solveBank(1, 0, {1}).feasible, "cueIdx out of range bank");
        expectTrue(!oob.solveKick(1, {1}).feasible, "cueIdx out of range kick");

        // Empty ball list at all.
        Solver empty(t, {}, 0);
        expectTrue(empty.allShots().empty(), "no balls yields no shots");
        expectTrue(!empty.solveDirect(0, 0).feasible, "no balls direct");
        expectTrue(!empty.solveKick(0, {0}).feasible, "no balls kick");

        // A table with no pockets (a malformed TableSpec from a bad --table).
        // Kicks do not need a pocket, so they may survive; potting shots must
        // not be invented out of a pocket that does not exist.
        TableSpec noPk = stdTable();
        noPk.pockets.clear();
        Solver np(noPk, balls, 0);
        for (const auto& s : np.allShots())
            expectTrue(s.typeName == "kick",
                       "pocketless table yields kicks only");
        expectTrue(!np.solveDirect(1, 0).feasible, "pocketless table direct");
        expectTrue(!np.solveBank(1, 0, {1}).feasible, "pocketless table bank");
    }

    // ---------------- TableSpec::make ----------------
    // --table WxH must move the pockets with the field: the old code resized
    // w/h only and left all six pockets at the 900x450 positions, so every
    // solver path aimed at a pocket that no longer existed.
    {
        TableSpec a = TableSpec::make(900, 450);
        TableSpec ref = TableSpec::standard();
        expectNear(a.w, ref.w, 1e-9, "make(900,450).w");
        expectNear(a.h, ref.h, 1e-9, "make(900,450).h");
        expectTrue(a.pockets.size() == 6, "make keeps six pockets");
        for (size_t i = 0; i < a.pockets.size(); ++i) {
            expectNear(a.pockets[i].pos.x, ref.pockets[i].pos.x, 1e-9,
                       "make(900,450) pocket x");
            expectNear(a.pockets[i].pos.y, ref.pockets[i].pos.y, 1e-9,
                       "make(900,450) pocket y");
        }

        TableSpec big = TableSpec::make(1000, 500);
        expectNear(big.w, 1000.0, 1e-9, "make(1000,500).w");
        expectNear(big.h, 500.0, 1e-9, "make(1000,500).h");
        // TL, TC, TR, BL, BC, BR — every anchor follows the new field.
        expectNear(big.pockets[0].pos.x, 0.0, 1e-9, "TL x");
        expectNear(big.pockets[0].pos.y, 0.0, 1e-9, "TL y");
        expectNear(big.pockets[1].pos.x, 500.0, 1e-9, "TC x");
        expectNear(big.pockets[2].pos.x, 1000.0, 1e-9, "TR x");
        expectNear(big.pockets[3].pos.y, 500.0, 1e-9, "BL y");
        expectNear(big.pockets[4].pos.x, 500.0, 1e-9, "BC x");
        expectNear(big.pockets[4].pos.y, 500.0, 1e-9, "BC y");
        expectNear(big.pockets[5].pos.x, 1000.0, 1e-9, "BR x");
        // Radii stay standard: the logical field is a projection target.
        expectNear(big.ballR, ref.ballR, 1e-9, "ballR unchanged");
        expectNear(big.pocketR, ref.pocketR, 1e-9, "pocketR unchanged");

        // Degenerate and hostile sizes fall back to the standard field
        // instead of stacking all six pockets on one point.
        const std::vector<std::pair<double, double>> bad = {
            {0, 0}, {-900, -450}, {1, 1}, {1000, 0}, {0, 1000},
            {std::nan(""), std::nan("")}, {std::nan(""), 450}};
        for (const auto& wh : bad) {
            TableSpec d = TableSpec::make(wh.first, wh.second);
            expectNear(d.w, ref.w, 1e-9, "degenerate make keeps standard w");
            expectNear(d.h, ref.h, 1e-9, "degenerate make keeps standard h");
            expectTrue(d.pockets.size() == 6, "degenerate make keeps pockets");
        }

        // A solver on the resized table still finds its pockets.
        std::vector<Ball> balls(2);
        balls[0].kind = "cue";   balls[0].pos = {500, 250};
        balls[1].kind = "solid"; balls[1].pos = {500, 400};
        Solver s(big, balls, 0);
        Shot shot = s.solveDirect(1, 4);  // bottom-center at (500, 500)
        expectTrue(shot.feasible, "resized table: direct pot into BC pocket");
    }

    // 9. firstBallOnRay: which ball a direction (the game's guideline, a manual
    //    --dir) is actually aimed at. The auto-power search needs this target;
    //    without it minPotPower() reported the lowest power that pots ANY ball
    //    along the line.
    {
        auto ball = [](int id, double x, double y, double r) {
            Ball b;
            b.id = id;
            b.pos = {x, y};
            b.r = r;
            return b;
        };
        std::vector<Ball> bs = {ball(0, 100, 100, 12),   // cue
                                ball(3, 300, 100, 12),   // straight ahead (+x)
                                ball(9, 100, 300, 12)};  // straight below (+y)
        expectTrue(firstBallOnRay(bs, bs[0].pos, {1, 0}, 0) == 1,
                   "ray along +x finds the ball ahead");
        expectTrue(firstBallOnRay(bs, bs[0].pos, {0, 1}, 0) == 2,
                   "ray along +y finds the other ball");
        expectTrue(firstBallOnRay(bs, bs[0].pos, {-1, 0}, 0) == -1,
                   "nothing behind the origin");
        expectTrue(firstBallOnRay(bs, bs[0].pos, {0.7071, -0.7071}, 0) == -1,
                   "a ray between the two balls hits neither");

        // The mover's radius counts: 12 + 12 = 24, so a ray passing 20 units
        // above the target still contacts it, and one passing 30 above does not.
        expectTrue(firstBallOnRay(bs, bs[0].pos, {1, 0.1}, 0) == 1,
                   "grazing ray inside the combined radius still contacts");
        expectTrue(firstBallOnRay(bs, {100, 60}, {1, 0}, 0) == -1,
                   "ray 40 above the target line misses (combined radius 24)");

        // Nearest ball wins when two sit on the same ray.
        std::vector<Ball> row = {ball(0, 0, 0, 12), ball(7, 400, 0, 12),
                                 ball(11, 200, 0, 12)};
        expectTrue(firstBallOnRay(row, row[0].pos, {1, 0}, 0) == 2,
                   "the nearer of two collinear balls wins");

        // skipIdx also supplies the mover radius: with no skip the test is
        // against each ball's own radius only.
        expectTrue(firstBallOnRay(bs, bs[0].pos, {1, 0}) == 0,
                   "without a skip index the cue ball itself is a candidate");

        // A frozen ball (the origin is already inside it) is the nearest hit.
        std::vector<Ball> frozen = {ball(0, 100, 100, 12), ball(5, 108, 100, 12)};
        expectTrue(firstBallOnRay(frozen, frozen[0].pos, {1, 0}, 0) == 1,
                   "an overlapping ball is returned, not skipped");

        // Hostile input must not crash or divide by zero.
        expectTrue(firstBallOnRay({}, {0, 0}, {1, 0}, -1) == -1,
                   "empty ball list");
        expectTrue(firstBallOnRay(bs, bs[0].pos, {0, 0}, 0) >= 0,
                   "zero direction falls back to +x instead of dividing by 0");
        expectTrue(firstBallOnRay(bs, bs[0].pos, {1, 0}, 99) == 0,
                   "an out-of-range skip index excludes nothing");
        std::vector<Ball> zero = {ball(0, 0, 0, 0), ball(1, 100, 0, 0)};
        expectTrue(firstBallOnRay(zero, zero[0].pos, {1, 0}, 0) == -1,
                   "zero radii cannot contact anything");
    }

    std::printf("ALL TESTS PASSED (%d checks)\n", g_checks);
    return 0;
}
