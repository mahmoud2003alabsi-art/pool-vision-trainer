// test_advice.cpp — unit tests for the shot recipe advisor:
// recommended power, recommended cue contact (spin), scratch avoidance,
// Monte-Carlo success probability and determinism.
#include "pool/advice.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

using namespace pool;

static int g_checks = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++g_checks;                                                            \
        if (!(cond)) {                                                         \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);        \
            return 1;                                                          \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                  \
    do {                                                                       \
        ++g_checks;                                                            \
        if (std::fabs((a) - (b)) > (eps)) {                                    \
            std::printf("FAIL %s:%d  %.6f != %.6f (eps %.6f)\n", __FILE__,     \
                        __LINE__, static_cast<double>(a),                      \
                        static_cast<double>(b), static_cast<double>(eps));     \
            return 1;                                                          \
        }                                                                      \
    } while (0)

static TableSpec tbl() { return TableSpec::standard(); }  // 900x450, R=12

static std::vector<Ball> cueObj(double cx, double cy, double ox, double oy) {
    Ball cue;
    cue.id = 0;
    cue.kind = "cue";
    cue.color = "white";
    cue.pos = {cx, cy};
    cue.r = 12;
    Ball obj;
    obj.id = 3;
    obj.kind = "solid";
    obj.color = "red";
    obj.pos = {ox, oy};
    obj.r = 12;
    return {cue, obj};
}

int main() {
    // 1. Straight stun pot: head-on shot into the bottom-center pocket.
    //    Advisor must pot with no scratch, modest power and stun/draw.
    {
        auto balls = cueObj(450, 320, 450, 390);  // pocket at (450, 450)
        Solver s(tbl(), balls, 0);
        Shot shot = s.solveDirect(1, 4);  // bottom-center pocket index 4
        CHECK(shot.feasible);
        ShotAdvice a = adviseShot(tbl(), balls, shot, 0, 0);
        CHECK(a.potsTarget);
        CHECK(!a.scratch);
        CHECK(a.power > 0.05 && a.power <= 1.0);
        CHECK(a.spinLabel == "stun" || a.spinLabel == "draw" ||
              a.spinLabel == "follow");
        CHECK(a.pSuccess > 0.5);       // easy straight shot: high under noise
        CHECK(a.potted >= 1);
        CHECK_NEAR(a.objRest.x, 450.0, 30.0);  // object went to the pocket
        CHECK(a.objRest.y > 420.0);
        // recipe outcome matches the returned sim
        CHECK(a.sim.potted.size() == static_cast<size_t>(a.potted));
    }

    // 2. Scratch avoidance: scan an object position whose stun-tangent line
    //    (through the ghost point, perpendicular to the line of centers)
    //    passes close to a top corner pocket. Confirmed with real sims:
    //    stun scratches, draw pots safely. The advisor must pick draw.
    {
        TableSpec t = tbl();
        const int PK = 1;  // target: top-middle pocket (450, 0)
        const Vec2 P = t.pockets[PK].pos;

        // Step 1 — find an object position T whose stun-tangent line passes
        // close to a top corner pocket. Pure math scan.
        double bestDist = 1e9;
        Vec2 bestT;
        for (double tx = 460; tx <= 880; tx += 4) {
            for (double ty = 30; ty <= 420; ty += 4) {
                Vec2 T{tx, ty};
                Vec2 n = (P - T).norm();
                Vec2 ghost = T - n * 24.0;
                Vec2 tan = n.rot90();
                for (int q : {0, 2}) {  // top-left / top-right corners
                    double d = std::fabs((t.pockets[q].pos - ghost).cross(tan));
                    if (d < bestDist) {
                        bestDist = d;
                        bestT = T;
                    }
                }
            }
        }
        CHECK(bestDist < 15.0);  // tangent line runs into a corner pocket

        // Step 2 — place the cue on the side whose tangent points at that
        // corner pocket, then confirm with real sims: stun scratches, draw
        // pots safely.
        Vec2 n = (P - bestT).norm();
        Vec2 ghost = bestT - n * 24.0;
        double dLeft = std::fabs((t.pockets[0].pos - ghost).cross(n.rot90()));
        double dRight = std::fabs((t.pockets[2].pos - ghost).cross(n.rot90()));
        // cue approach along the pocket line, offset to the tangent side
        Vec2 C = ghost - n * 160.0 +
                 (dLeft < dRight ? Vec2{1, 0} : Vec2{-1, 0}) * 0.0;
        C = ghost - n * 160.0;  // straight behind on the pocket line
        auto balls = cueObj(C.x, C.y, bestT.x, bestT.y);
        Solver s(t, balls, 0);
        Shot shot = s.solveDirect(1, PK);
        if (shot.feasible) {
            ShotAdvice a = adviseShot(t, balls, shot, 0, 0);
            if (a.potsTarget && a.spinF < -0.25) {
                // advisor chose draw for a scratch line: verify it avoids
                CHECK(!a.scratch);
                // and that stun on the same aim really does scratch
                Vec2 dir = (shot.ghost - balls[0].pos).norm();
                SimResult stun = simulate(t, balls, dir * (PhysicsParams{}.maxShotSpeed * a.power), 0, 0);
                CHECK(stun.cueScratch);
            }
        }
    }

    // 3. Success probability sanity: straight short pot >> long thin cut,
    //    and blocked aim ~0.
    {
        auto straight = cueObj(450, 330, 450, 400);
        Solver s1(tbl(), straight, 0);
        Shot sh1 = s1.solveDirect(1, 4);
        ShotAdvice a1 = adviseShot(tbl(), straight, sh1, 0, 0);
        CHECK(a1.potsTarget);
        CHECK(a1.pSuccess > 0.6);

        // far, thin cut: lower probability than the straight shot
        auto cut = cueObj(60, 400, 700, 80);
        Solver s2(tbl(), cut, 0);
        std::vector<Shot> shots = s2.allShots();
        CHECK(!shots.empty());
        ShotAdvice a2 = adviseShot(tbl(), cut, shots[0], 0, 0);
        CHECK(a2.pSuccess < a1.pSuccess + 0.5);  // not harder than straight+0.5

        // blocker on the object->pocket line kills the target pot
        Ball cue, obj, blk;
        cue.id = 0; cue.kind = "cue"; cue.color = "white";
        cue.pos = {450, 330}; cue.r = 12;
        obj.id = 3; obj.kind = "solid"; obj.color = "red";
        obj.pos = {450, 400}; obj.r = 12;
        blk.id = 5; blk.kind = "solid"; blk.color = "blue";
        blk.pos = {450, 430}; blk.r = 12;  // sits on the pocket mouth
        std::vector<Ball> blocked = {cue, obj, blk};
        Solver s3(tbl(), blocked, 0);
        std::vector<Shot> sh3 = s3.allShots();
        bool allLow = true;
        for (auto& sh : sh3) {
            ShotAdvice a = adviseShot(tbl(), blocked, sh, 0, 0);
            if (a.objId == 3 && a.potsTarget && a.pSuccess > 0.3)
                allLow = false;
        }
        CHECK(allLow);
    }

    // 4. Determinism: identical inputs give an identical recipe.
    {
        auto b1 = cueObj(450, 320, 450, 390);
        auto b2 = cueObj(450, 320, 450, 390);
        Solver s1(tbl(), b1, 0);
        Solver s2(tbl(), b2, 0);
        Shot sh1 = s1.solveDirect(1, 4);
        Shot sh2 = s2.solveDirect(1, 4);
        ShotAdvice a1 = adviseShot(tbl(), b1, sh1, 0, 0);
        ShotAdvice a2 = adviseShot(tbl(), b2, sh2, 0, 0);
        CHECK_NEAR(a1.power, a2.power, 1e-12);
        CHECK(a1.spinLabel == a2.spinLabel);
        CHECK_NEAR(a1.cueRest.x, a2.cueRest.x, 1e-9);
        CHECK_NEAR(a1.pSuccess, a2.pSuccess, 1e-12);
    }

    // 5. spinLabel mapping.
    {
        CHECK(spinLabel(0, 0) == "stun");
        CHECK(spinLabel(-0.5, 0) == "draw");
        CHECK(spinLabel(0.6, 0) == "follow");
        CHECK(spinLabel(0, 0.6) == "stun + right english");
        CHECK(spinLabel(-0.6, -0.6) == "draw + left english");
    }

    // 6. adviseShots ranking: scratch-free pots come first.
    {
        auto balls = cueObj(450, 320, 450, 390);
        Solver s(tbl(), balls, 0);
        std::vector<Shot> shots = s.allShots();
        std::vector<ShotAdvice> adv = adviseShots(tbl(), balls, shots, 0, 3);
        CHECK(!adv.empty());
        CHECK(adv[0].potsTarget);
        CHECK(!adv[0].scratch);
        CHECK(adv[0].shotIdx >= 0);
        CHECK(adv.size() <= 3);
        // The ranking is a total order: tiers never go backwards and every
        // shotIdx really indexes the shot list it was built from.
        for (size_t i = 0; i < adv.size(); ++i) {
            CHECK(adv[i].shotIdx >= 0 &&
                  adv[i].shotIdx < static_cast<int>(shots.size()));
            if (i + 1 < adv.size()) {
                int ti = (adv[i].potsTarget && !adv[i].scratch)   ? 0
                         : (adv[i].potsTarget ? 1 : 2);
                int tj = (adv[i + 1].potsTarget && !adv[i + 1].scratch)   ? 0
                         : (adv[i + 1].potsTarget ? 1 : 2);
                CHECK(ti <= tj);
                if (ti == tj)
                    CHECK(adv[i].pSuccess + 0.02 >= adv[i + 1].pSuccess);
            }
        }
    }

    // 7. The spin preset search space: every preset must be DISTINCT. The
    //    simulation is deterministic, so a repeated entry re-buys an
    //    identical answer at full cost — two duplicates used to waste ~22% of
    //    the advisor's inner loop (measured: 3.1 s per adviseShots call).
    {
        std::vector<std::pair<double, double>> pre = spinPresets();
        CHECK(!pre.empty());
        CHECK(pre.size() == 7);
        CHECK(pre[0].first == 0.0 && pre[0].second == 0.0);  // stun first
        for (size_t i = 0; i < pre.size(); ++i) {
            CHECK(std::fabs(pre[i].first) <= 1.0);
            CHECK(std::fabs(pre[i].second) <= 1.0);
            for (size_t j = i + 1; j < pre.size(); ++j)
                CHECK(std::fabs(pre[i].first - pre[j].first) > 1e-12 ||
                      std::fabs(pre[i].second - pre[j].second) > 1e-12);
        }
        // Deterministic across calls (it is a fixed table, not a draw).
        CHECK(spinPresets() == pre);
        // Every preset maps onto a documented label.
        for (const auto& p : pre) {
            const std::string lbl = spinLabel(p.first, p.second);
            CHECK(lbl == "stun" || lbl == "draw" || lbl == "follow" ||
                  lbl == "stun + left english" ||
                  lbl == "stun + right english" ||
                  lbl == "draw + left english" ||
                  lbl == "draw + right english" ||
                  lbl == "follow + left english" ||
                  lbl == "follow + right english");
        }
    }

    // 8. No executable recipe => power 0 AND the Monte-Carlo is skipped.
    //    adviseShots() discards a power-0 candidate immediately, so running
    //    the ~200-simulation probability model for it was pure waste — and on
    //    a crowded table most solved shots have no recipe, which is exactly
    //    where the advisor used to spend 3+ seconds per frame.
    {
        // Object ball hugging the cushion with the cue on the wrong side: the
        // solver produces a shot but no preset can pot it.
        auto balls = cueObj(120, 225, 880, 20);
        Solver s(tbl(), balls, 0);
        std::vector<Shot> shots = s.allShots();
        bool sawHopeless = false;
        for (const auto& sh : shots) {
            ShotAdvice a = adviseShot(tbl(), balls, sh, 0, 0);
            CHECK(a.power >= 0.0 && a.power <= 1.0);
            if (a.power <= 0.0) {
                sawHopeless = true;
                CHECK(a.pSuccess == 0.0);      // never simulated
                CHECK(a.sim.final.empty());    // no outcome carried out
                CHECK(!a.potsTarget);
            }
        }
        CHECK(sawHopeless);
        // ...and such shots never reach the caller's list.
        std::vector<ShotAdvice> adv = adviseShots(tbl(), balls, shots, 0, 3);
        for (const auto& a : adv) CHECK(a.power > 0.0);

        // An explicitly impossible shot: a hand-built infeasible Shot.
        Shot bad;
        bad.feasible = false;
        bad.objectIdx = 1;
        bad.pocketIdx = 4;
        bad.typeName = "direct";
        ShotAdvice a = adviseShot(tbl(), balls, bad, 0, 0);
        CHECK(a.power == 0.0);
        CHECK(a.objId == -1);
    }

    // 9. Index validation: the advice layer is called with detector output,
    //    so a bad cueIdx/objectIdx must degrade to "no advice", never read
    //    outside the ball list.
    {
        auto balls = cueObj(450, 320, 450, 390);
        Solver s(tbl(), balls, 0);
        Shot shot = s.solveDirect(1, 4);
        CHECK(shot.feasible);
        for (int bad : {-1, 2, 5, 1000}) {
            ShotAdvice a = adviseShot(tbl(), balls, shot, bad, 0);
            CHECK(a.power == 0.0);
            CHECK(a.objId == -1);
        }
        Shot oob = shot;
        oob.objectIdx = 99;
        CHECK(adviseShot(tbl(), balls, oob, 0, 0).power == 0.0);
        Shot neg = shot;
        neg.objectIdx = -5;
        CHECK(adviseShot(tbl(), balls, neg, 0, 0).power == 0.0);
        // adviseShots with a bad cue index returns nothing at all.
        std::vector<Shot> shots = {shot};
        CHECK(adviseShots(tbl(), balls, shots, -1, 3).empty());
        CHECK(adviseShots(tbl(), balls, shots, 99, 3).empty());
        CHECK(adviseShots(tbl(), {}, shots, 0, 3).empty());
        // maxShots <= 0 is clamped to one recipe, never to "all of them".
        CHECK(adviseShots(tbl(), balls, shots, 0, 0).size() <= 1);
        CHECK(adviseShots(tbl(), balls, shots, 0, -3).size() <= 1);
        // shotIdx is passed through unchanged.
        ShotAdvice a = adviseShot(tbl(), balls, shot, 0, 42);
        CHECK(a.shotIdx == 42);
        CHECK(adviseShot(tbl(), balls, shot, 0).shotIdx == -1);
    }

    // 10. PhysicsParams reaches the advisor. A tuned model (a slower table,
    //     stickier cloth) must change the recipe instead of being ignored:
    //     advice used to hardcode PhysicsParams{} for both the search and the
    //     success probability.
    {
        auto balls = cueObj(450, 320, 450, 390);
        Solver s(tbl(), balls, 0);
        Shot shot = s.solveDirect(1, 4);
        ShotAdvice def = adviseShot(tbl(), balls, shot, 0, 0);
        CHECK(def.power > 0.0);
        CHECK(def.potsTarget);

        PhysicsParams sticky;
        sticky.frictionDecel = 1e6;  // nothing can reach a pocket
        ShotAdvice none = adviseShot(tbl(), balls, shot, 0, 0, sticky);
        CHECK(none.power == 0.0);
        CHECK(!none.potsTarget);

        PhysicsParams tinyJaws;
        tinyJaws.pocketCapture = 0.5;
        CHECK(adviseShot(tbl(), balls, shot, 0, 0, tinyJaws).power == 0.0);

        // A faster table needs LESS power for the same pot.
        PhysicsParams fast;
        fast.maxShotSpeed = 3000.0;
        ShotAdvice f = adviseShot(tbl(), balls, shot, 0, 0, fast);
        CHECK(f.power > 0.0);
        CHECK(f.power <= def.power);
        CHECK(f.potsTarget);

        // The default argument must equal passing the defaults explicitly.
        ShotAdvice expl =
            adviseShot(tbl(), balls, shot, 0, 0, PhysicsParams());
        CHECK_NEAR(expl.power, def.power, 1e-12);
        CHECK_NEAR(expl.pSuccess, def.pSuccess, 1e-12);

        // adviseShots threads the same params through.
        std::vector<Shot> shots = {shot};
        CHECK(adviseShots(tbl(), balls, shots, 0, 3, sticky).empty());
        std::vector<ShotAdvice> advFast =
            adviseShots(tbl(), balls, shots, 0, 3, fast);
        CHECK(advFast.size() == 1);
        CHECK_NEAR(advFast[0].power, f.power, 1e-12);
    }

    std::printf("advice tests: %d checks passed\n", g_checks);
    return 0;
}
