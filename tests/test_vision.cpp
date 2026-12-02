// test_vision.cpp — perspective-felt tests: bilinear quad round trip, a
// synthetic Pool-Club-style trapezoid table (cue must be found and the
// logical positions must land within tolerance), and a flat-table
// regression so the rectangle path stays intact.
#include "pool/vision.hpp"
#include "pool/solver.hpp"
#include "pool/synth.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

static int gFail = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
            ++gFail;                                                         \
        }                                                                    \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                \
    do {                                                                     \
        if (std::fabs((a) - (b)) > (eps)) {                                  \
            std::printf("FAIL %s:%d  %.4f != %.4f\n", __FILE__, __LINE__,    \
                        static_cast<double>(a), static_cast<double>(b));     \
            ++gFail;                                                         \
        }                                                                    \
    } while (0)

using namespace pool;

static void put(std::vector<uint8_t>& px, int w, int x, int y, int r, int g,
                int b) {
    if (x < 0 || y < 0 || x >= w || y >= static_cast<int>(px.size() / 3 / w))
        return;
    size_t i = (static_cast<size_t>(y) * w + x) * 3;
    px[i] = static_cast<uint8_t>(r);
    px[i + 1] = static_cast<uint8_t>(g);
    px[i + 2] = static_cast<uint8_t>(b);
}

static void disc(std::vector<uint8_t>& px, int w, double cx, double cy,
                 double rad, int r, int g, int b) {
    for (int y = static_cast<int>(cy - rad) - 1;
         y <= static_cast<int>(cy + rad) + 1; ++y)
        for (int x = static_cast<int>(cx - rad) - 1;
             x <= static_cast<int>(cx + rad) + 1; ++x) {
            double dx = x - cx, dy = y - cy;
            if (dx * dx + dy * dy <= rad * rad)
                put(px, w, x, y, r, g, b);
        }
}

// Fill a felt quad: per-row spans between the left and right edges.
static void fillQuad(std::vector<uint8_t>& px, int w, const Quad& q, int r,
                     int g, int b) {
    for (int y = static_cast<int>(q.tl.y); y <= static_cast<int>(q.bl.y); ++y) {
        double t = (y - q.tl.y) / std::max(1.0, q.bl.y - q.tl.y);
        int lo = static_cast<int>(q.tl.x + (q.bl.x - q.tl.x) * t);
        int hi = static_cast<int>(q.tr.x + (q.br.x - q.tr.x) * t);
        for (int x = lo; x <= hi; ++x) put(px, w, x, y, r, g, b);
    }
}

static Image makeImage(int w, int h, std::vector<uint8_t>& px) {
    Image img;
    img.w = w;
    img.h = h;
    img.px = std::move(px);
    return img;
}

int main() {
    // 1. Bilinear quad round trip on a strong trapezoid.
    {
        Quad q{{300, 100}, {700, 100}, {950, 560}, {50, 560}};
        for (int i = 0; i <= 10; ++i)
            for (int j = 0; j <= 10; ++j) {
                Vec2 l{i * 90.0, j * 45.0};
                Vec2 p = quadLogicalToPx(q, l, 900, 450);
                Vec2 back = quadPxToLogical(q, p, 900, 450);
                CHECK_NEAR(back.x, l.x, 1e-4);
                CHECK_NEAR(back.y, l.y, 1e-4);
            }
    }

    // 2. Synthetic Pool-Club-style perspective table.
    {
        const int W = 1000, H = 620;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 40; px[i + 1] = 44; px[i + 2] = 52;  // dark page bg
        }
        Quad felt{{300, 100}, {700, 100}, {950, 560}, {50, 560}};
        fillQuad(px, W, felt, 60, 170, 90);  // bright green felt
        TableSpec tbl = TableSpec::standard();  // 900x450, ballR 14
        auto toPx = [&](Vec2 l) {
            return quadLogicalToPx(felt, l, tbl.w, tbl.h);
        };
        // Pocket holes (dark discs at the 6 logical pockets).
        for (const auto& pk : tbl.pockets) {
            Vec2 p = toPx(pk.pos);
            disc(px, W, p.x, p.y, 12, 12, 12, 14);
        }
        // Cue ball at logical (150, 225); object balls elsewhere.
        Vec2 cue = toPx({150, 225});
        disc(px, W, cue.x, cue.y, 10, 250, 250, 250);
        Vec2 yellow = toPx({620, 110});
        disc(px, W, yellow.x, yellow.y, 10, 235, 200, 40);
        Vec2 purple = toPx({700, 300});
        disc(px, W, purple.x, purple.y, 10, 140, 60, 190);
        Vec2 black = toPx({430, 400});
        disc(px, W, black.x, black.y, 10, 25, 25, 28);
        Image img = makeImage(W, H, px);

        DetectResult det = detectBalls(img, {}, tbl);
        CHECK(det.hasQuad);
        // The fitted quad must track the drawn trapezoid.
        CHECK_NEAR(det.quadPx.tl.y, felt.tl.y, 6.0);
        CHECK_NEAR(det.quadPx.bl.y, felt.bl.y, 6.0);
        CHECK(det.balls.size() >= 4);
        int cueIdx = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue") cueIdx = static_cast<int>(i);
        CHECK(cueIdx >= 0);
        if (cueIdx >= 0) {
            Vec2 l = det.balls[static_cast<size_t>(cueIdx)].logical;
            CHECK_NEAR(l.x, 150.0, 30.0);  // perspective + fit tolerance
            CHECK_NEAR(l.y, 225.0, 30.0);
        }
        // Ball radius must follow the table scale, not merged clusters.
        double expectedR = ((felt.tr.x - felt.tl.x) + (felt.br.x - felt.bl.x)) /
                           2 / tbl.w * tbl.ballR;
        CHECK_NEAR(det.ballRPx, expectedR, 5.0);
        // Solver works on the detected positions: at least one shot.
        if (cueIdx >= 0 && det.balls.size() >= 2) {
            std::vector<Ball> balls;
            for (size_t i = 0; i < det.balls.size(); ++i) {
                Ball b;
                b.id = det.balls[i].number;
                b.kind = det.balls[i].kind;
                b.color = det.balls[i].color;
                b.pos = det.balls[i].logical;
                b.r = tbl.ballR;
                balls.push_back(b);
            }
            Solver solver(det.table, balls, cueIdx,
                          SolverOptions{1, 80.0, 0.98});
            CHECK(solver.allShots().size() >= 1);
        }
    }

    // 3. Flat rectangle table regression (no perspective).
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        disc(px, W, 200 + 130 * sx, 120 + 225 * sy, 13, 250, 250, 250);
        disc(px, W, 200 + 560 * sx, 120 + 110 * sy, 13, 235, 200, 40);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        CHECK(det.balls.size() >= 2);
        bool cue = false;
        for (const auto& d : det.balls) cue |= d.kind == "cue";
        CHECK(cue);
        // Flat felt: no meaningful trapezoid, or one that matches the rect.
        if (det.hasQuad) {
            CHECK_NEAR(det.quadPx.tl.x, 200.0, 25.0);
            CHECK_NEAR(det.quadPx.br.x, 900.0, 25.0);
        }
        int cueIdx = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue") cueIdx = static_cast<int>(i);
        if (cueIdx >= 0) {
            std::vector<Ball> balls;
            for (size_t i = 0; i < det.balls.size(); ++i) {
                Ball b;
                b.id = det.balls[i].number;
                b.kind = det.balls[i].kind;
                b.color = det.balls[i].color;
                b.pos = det.balls[i].logical;
                b.r = tbl.ballR;
                balls.push_back(b);
            }
            Solver solver(det.table, balls, cueIdx,
                          SolverOptions{1, 80.0, 0.98});
            CHECK(solver.allShots().size() >= 1);
        }
    }

    // 4. Flipped stripe ball (white cap facing up) must NOT be classified
    //    as the cue: its colored stripe colors the rim ring. The real
    //    white ball must win the cue vote even when the stripe is more
    //    isolated.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        // Real cue ball: white all the way to the edge.
        double cueX = 200 + 130 * sx, cueY = 120 + 225 * sy;
        disc(px, W, cueX, cueY, 13, 250, 250, 250);
        // Flipped stripe: colored disc with a white cap (pole up).
        double stX = 200 + 560 * sx, stY = 120 + 110 * sy;
        disc(px, W, stX, stY, 13, 235, 200, 40);       // yellow stripe body
        disc(px, W, stX, stY, 13 * 0.60, 252, 250, 246);  // white cap on top
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        CHECK(det.balls.size() >= 2);
        int cueIdx = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue") cueIdx = static_cast<int>(i);
        CHECK(cueIdx >= 0);
        if (cueIdx >= 0) {
            Vec2 p = det.balls[static_cast<size_t>(cueIdx)].px;
            CHECK_NEAR(p.x, cueX, 10.0);   // cue = the real white ball...
            CHECK_NEAR(p.y, cueY, 10.0);   // ...not the flipped stripe
        }
        bool flippedBecameCue = false;
        for (size_t i = 0; i < det.balls.size(); ++i) {
            const auto& d = det.balls[i];
            if (std::hypot(d.px.x - stX, d.px.y - stY) < 15.0 &&
                d.kind == "cue")
                flippedBecameCue = true;
        }
        CHECK(!flippedBecameCue);
    }

    // 5. A flipped stripe alone on the table: nothing may be classified
    //    as the cue ball (it used to become the cue all by itself).
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double stX = 200 + 350 * sx, stY = 120 + 200 * sy;
        disc(px, W, stX, stY, 13, 235, 200, 40);
        disc(px, W, stX, stY, 13 * 0.60, 252, 250, 246);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        CHECK(det.balls.size() >= 1);
        for (const auto& d : det.balls) CHECK(d.kind != "cue");
    }

    // 6. 8BP palette calibration (measured from real 8 Ball Pool renders):
    //    yellow hue 41..62 must read ball 1, orange 15..41 ball 5, dark red
    //    maroon ball 7 (v~0.46), purple 255..345 ball 4.
    {
        const int W = 1000, H = 640;
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        struct Case { int r, g, b; const char* kind; int num; };
        const Case cases[] = {
            {222, 180, 70, "solid", 1},    // yellow  (hue ~45)
            {210, 140, 50, "solid", 5},    // orange  (hue ~34)
            {120, 45, 28, "solid", 7},     // maroon  (dark red v~0.47)
            {130, 88, 165, "solid", 4},    // purple  (hue ~280)
            {235, 200, 40, "solid", 1},    // golden yellow (old orange bin)
        };
        for (const auto& cs : cases) {
            std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
            for (size_t i = 0; i < px.size(); i += 3) {
                px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
            }
            for (int y = 120; y < 520; ++y)
                for (int x = 200; x < 900; ++x)
                    put(px, W, x, y, 55, 165, 95);
            disc(px, W, 200 + 350 * sx, 120 + 200 * sy, 13, cs.r, cs.g, cs.b);
            Image img = makeImage(W, H, px);
            DetectResult det = detectBalls(img, {}, tbl);
            bool ok = false;
            for (const auto& d : det.balls)
                if (d.kind == cs.kind && d.number == cs.num) ok = true;
            if (!ok) {
                std::printf("FAIL palette: rgb(%d,%d,%d) -> ", cs.r, cs.g,
                            cs.b);
                for (const auto& d : det.balls)
                    std::printf("%s/%d ", d.kind.c_str(), d.number);
                std::printf("\n");
                ++gFail;
            }
        }
    }

    // 7. Locked boundary (forceRect) on a gradient felt: with the rect
    //    fixed, the far-end balls that a collapsing fit used to lose are
    //    always found, and the felt rect equals the forced rect exactly.
    {
        const int W = 1000, H = 640;
        TableSpec tbl = TableSpec::standard();
        // blue gradient felt like 8BP: saturation 0.45 at the left end,
        // 0.85 at the right end, brightness drifting too
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x) {
                double t = (x - 200) / 700.0;
                // hue ~200, s 0.45..0.85, v 0.62..0.5
                double s2 = 0.45 + 0.40 * t, v2 = 0.62 - 0.12 * t;
                // inline HSV(200deg) -> RGB
                double c = v2 * s2, xx = c * (1 - std::fabs(
                    std::fmod(200.0 / 60.0, 2.0) - 1)), m = v2 - c;
                double rr = m, gg = m, bb = m;  // sector 3: g+b... compute
                double hp = 200.0 / 60.0;      // 3.33 -> (0,c,x)+m
                double seg = hp - 3;           // 0.33
                rr = m; gg = c; bb = xx;
                (void)seg;
                put(px, W, x, y, static_cast<int>(rr * 255),
                    static_cast<int>(gg * 255), static_cast<int>(bb * 255));
            }
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        // two balls at the DARK far end + cue at the lit end
        disc(px, W, 200 + 660 * sx, 120 + 150 * sy, 13, 130, 88, 165);
        disc(px, W, 200 + 680 * sx, 120 + 300 * sy, 13, 120, 45, 28);
        disc(px, W, 200 + 120 * sx, 120 + 250 * sy, 13, 250, 250, 250);
        Image img = makeImage(W, H, px);
        Rect forced{200, 120, 900, 520};
        DetectOptions opt;
        opt.forceRect = forced;
        DetectResult det = detectBalls(img, opt, tbl);
        bool rectOk = std::fabs(det.feltRect.x0 - forced.x0) < 2 &&
                      std::fabs(det.feltRect.x1 - forced.x1) < 2 &&
                      std::fabs(det.feltRect.y0 - forced.y0) < 2 &&
                      std::fabs(det.feltRect.y1 - forced.y1) < 2;
        CHECK(rectOk);
        int cueCount = 0, purple = 0, maroon = 0;
        for (const auto& d : det.balls) {
            if (d.kind == "cue") ++cueCount;
            if (d.number == 4) ++purple;
            if (d.number == 7) ++maroon;
        }
        CHECK(cueCount >= 1);
        CHECK(purple >= 1);
        CHECK(maroon >= 1);
    }


    // 7. Touching-ball cluster that PASSES the area window (two glued
    //    balls = 2x a ball disc, inside areaHiFactor 2.4) used to be kept
    //    as ONE misdetection at the midpoint. The splitter must resolve
    //    it into two balls at the true centers.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double ax = 200 + 380 * sx, ay = 120 + 200 * sy;
        double bx = ax + 26, by = ay;  // touching: centers 2R apart
        disc(px, W, ax, ay, 13, 235, 200, 40);   // yellow 1
        disc(px, W, bx, by, 13, 235, 200, 40);   // yellow 1
        disc(px, W, 200 + 120 * sx, 120 + 300 * sy, 13, 250, 250, 250);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        bool cue = false;
        int clusterHits = 0;
        for (const auto& d : det.balls) {
            if (d.kind == "cue") cue = true;
            if (std::hypot(d.px.x - ax, d.px.y - ay) < 7.0 ||
                std::hypot(d.px.x - bx, d.px.y - by) < 7.0)
                ++clusterHits;
        }
        CHECK(cue);
        CHECK(clusterHits == 2);
    }

    // 8. A 3-ball triangle cluster (rejected by the area window) splits
    //    into three balls; a cue elsewhere stays intact.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double ax = 200 + 400 * sx, ay = 120 + 180 * sy;
        double bx = ax + 26, by = ay;
        double cx = ax + 13, cy = ay + 22;  // ~triangle side 26
        disc(px, W, ax, ay, 13, 40, 90, 220);     // blue 2
        disc(px, W, bx, by, 13, 214, 60, 55);     // red 3
        disc(px, W, cx, cy, 13, 235, 200, 40);    // yellow 1
        disc(px, W, 200 + 130 * sx, 120 + 320 * sy, 13, 250, 250, 250);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        int triHits = 0;
        bool cue = false;
        for (const auto& d : det.balls) {
            if (d.kind == "cue") cue = true;
            if (std::hypot(d.px.x - ax, d.px.y - ay) < 8.0 ||
                std::hypot(d.px.x - bx, d.px.y - by) < 8.0 ||
                std::hypot(d.px.x - cx, d.px.y - cy) < 8.0)
                ++triHits;
        }
        CHECK(cue);
        CHECK(triHits == 3);
    }

    // 9. A 2x2 cluster of four touching balls resolves to four balls.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double ax = 200 + 380 * sx, ay = 120 + 180 * sy;
        double pts[4][2] = {{ax, ay}, {ax + 26, ay},
                            {ax, ay + 26}, {ax + 26, ay + 26}};
        for (int k = 0; k < 4; ++k)
            disc(px, W, pts[k][0], pts[k][1], 13, 235, 200, 40);
        disc(px, W, 200 + 120 * sx, 120 + 320 * sy, 13, 250, 250, 250);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        int hits = 0;
        bool cue = false;
        for (const auto& d : det.balls) {
            if (d.kind == "cue") cue = true;
            for (int k = 0; k < 4; ++k)
                if (std::hypot(d.px.x - pts[k][0], d.px.y - pts[k][1]) < 8.0)
                    ++hits;
        }
        CHECK(cue);
        CHECK(hits == 4);
    }

    // 10. A big UI plate (> 12x a ball area) must yield at least TWO
    //     ball-sized discs to count as a cluster — a single disc means a
    //     name plate / icon, not balls. It must NOT become a detection.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double plateX = 200 + 400 * sx, plateY = 120 + 200 * sy;
        for (int y = -45; y <= 45; ++y)
            for (int x = -45; x <= 45; ++x)
                put(px, W, static_cast<int>(plateX) + x,
                    static_cast<int>(plateY) + y, 214, 60, 55);
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        bool plateBall = false;
        for (const auto& d : det.balls)
            if (std::hypot(d.px.x - plateX, d.px.y - plateY) < 40.0)
                plateBall = true;
        CHECK(!plateBall);
    }

    // 11. A ball with a soft shadow hugging it must NOT split into two:
    //     the shadow is part of the same blob and its visible crescent is
    //     too close/thin to host a second full-size ball disc.
    {
        const int W = 1000, H = 640;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 120; y < 520; ++y)
            for (int x = 200; x < 900; ++x)
                put(px, W, x, y, 55, 165, 95);
        TableSpec tbl = TableSpec::standard();
        double sx = 700.0 / tbl.w, sy = 400.0 / tbl.h;
        double bx = 200 + 300 * sx, by = 120 + 200 * sy;
        disc(px, W, bx, by + 10, 13, 120, 40, 30);   // dark shadow under
        disc(px, W, bx, by, 13, 235, 200, 40);       // yellow on top
        Image img = makeImage(W, H, px);
        DetectResult det = detectBalls(img, {}, tbl);
        int near = 0;
        for (const auto& d : det.balls)
            if (std::hypot(d.px.x - bx, d.px.y - by) < 20.0) ++near;
        CHECK(near == 1);
    }

    // ------------------------------------------------------------------
    // Hostile inputs. detectBalls() is the entry point for CLI flags
    // (--rect / --felt / --ball-r), pool-overlay.ini values and live overlay
    // hotkeys, so every number it receives can be out of range. An unclamped
    // forceRect used to walk off the end of img.px (SEGV under ASan); these
    // cases must throw std::runtime_error or degrade to the auto path.
    // ------------------------------------------------------------------
    {
        const int W = 800, H = 600;
        auto feltScene = [&]() {
            std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
            for (int y = 100; y < 500; ++y)
                for (int x = 100; x < 700; ++x) put(px, W, x, y, 45, 150, 90);
            disc(px, W, 400, 300, 13, 250, 250, 250);      // cue
            disc(px, W, 520, 220, 13, 235, 200, 40);       // yellow solid
            return makeImage(W, H, px);
        };

        // A helper: detectBalls either returns or throws std::runtime_error.
        // Anything else (a crash, a different exception type) fails the test.
        auto safeDetect = [&](const Image& img, const DetectOptions& opt) {
            try {
                detectBalls(img, opt);
                return std::string("ok");
            } catch (const std::runtime_error&) {
                return std::string("runtime_error");
            }
        };

        // 1. forceRect entirely outside the image: a clean error, not a SEGV.
        {
            Image img = feltScene();
            DetectOptions o;
            o.forceRect = {2000, 2000, 3000, 3000};
            CHECK(safeDetect(img, o) == "runtime_error");
            o.forceRect = {-3000, -3000, -2000, -2000};
            CHECK(safeDetect(img, o) == "runtime_error");
            // Fully outside on one axis only.
            o.forceRect = {-5000, 100, -4000, 500};
            CHECK(safeDetect(img, o) == "runtime_error");
        }

        // 2. forceRect partly outside: clamped into the image. Whatever comes
        //    back, the reported felt must lie inside the image bounds.
        for (const Rect r : {Rect{-500, -500, 300, 300}, Rect{600, 400, 5000, 5000},
                             Rect{-100, 200, 900, 400}, Rect{0, 0, 800, 600}}) {
            Image img = feltScene();
            DetectOptions o;
            o.forceRect = r;
            try {
                DetectResult det = detectBalls(img, o);
                CHECK(det.feltRect.x0 >= 0 && det.feltRect.y0 >= 0);
                CHECK(det.feltRect.x1 <= W && det.feltRect.y1 <= H);
                CHECK(std::isfinite(det.ballRPx));
                CHECK(det.ballRPx >= 0.0);
                for (const auto& b : det.balls) {
                    CHECK(b.px.x >= -1 && b.px.x <= W + 1);
                    CHECK(b.px.y >= -1 && b.px.y <= H + 1);
                    CHECK(std::isfinite(b.logical.x) &&
                          std::isfinite(b.logical.y));
                }
            } catch (const std::runtime_error&) {
                // Acceptable: the clamped overlap can be too small to detect.
            }
        }

        // 3. Degenerate forceRect values fall back to auto-detection instead
        //    of producing an empty or inverted field.
        for (const Rect r : {Rect{0, 0, 0, 0}, Rect{100, 100, 105, 105},
                             Rect{500, 500, 100, 100}, Rect{NAN, NAN, NAN, NAN}}) {
            Image img = feltScene();
            DetectOptions o;
            o.forceRect = r;
            CHECK(safeDetect(img, o) == "ok");  // auto path still finds balls
            DetectResult det = detectBalls(img, o);
            CHECK(!det.balls.empty());
        }

        // 4. forceBallR: a typo or a garbage ini value must not turn every
        //    probe disc into an astronomical region (which silently emptied
        //    the detection) nor divide by zero.
        for (double fr : {1e9, 1e18, -5.0, 0.5, 1.0, 2.0, std::nan("")}) {
            Image img = feltScene();
            DetectOptions o;
            o.forceBallR = fr;
            std::string st = safeDetect(img, o);
            CHECK(st == "ok" || st == "runtime_error");
            if (st == "ok") {
                DetectResult det = detectBalls(img, o);
                CHECK(std::isfinite(det.ballRPx));
                CHECK(det.ballRPx <= 0.45 * std::min(W, H) + 1.0);
            }
        }
        // A sane forced radius is honoured and recovers both balls.
        {
            Image img = feltScene();
            DetectOptions o;
            o.forceBallR = 13.0;
            DetectResult det = detectBalls(img, o);
            CHECK(std::fabs(det.ballRPx - 13.0) < 3.0);
            CHECK(det.balls.size() >= 2);
        }

        // 5. Degenerate images: no crash, no infinite loop, either an error
        //    or an empty result.
        {
            std::vector<uint8_t> onePx(3, 128);
            Image one = makeImage(1, 1, onePx);
            CHECK(safeDetect(one, {}) != "");
            std::vector<uint8_t> thinPx(12, 90);
            Image thin = makeImage(4, 1, thinPx);
            CHECK(safeDetect(thin, {}) != "");
            Image empty;  // w = h = 0, no pixels
            CHECK(safeDetect(empty, {}) == "runtime_error");
            // Dimensions that disagree with the buffer: a short buffer used to
            // be read past its end.
            Image lying;
            lying.w = 800; lying.h = 600;
            lying.px.assign(96, 0);
            CHECK(safeDetect(lying, {}) == "runtime_error");

            for (int fill : {0, 255}) {
                std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3,
                                        static_cast<uint8_t>(fill));
                Image flat = makeImage(W, H, px);
                CHECK(safeDetect(flat, {}) != "");
            }
            // Solid felt, no balls at all.
            {
                std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
                for (int y = 0; y < H; ++y)
                    for (int x = 0; x < W; ++x) put(px, W, x, y, 45, 150, 90);
                Image flat = makeImage(W, H, px);
                CHECK(safeDetect(flat, {}) != "");
            }
            // Per-pixel noise (a corrupted capture).
            {
                std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3);
                unsigned st = 12345;
                for (size_t i = 0; i < px.size(); ++i) {
                    st = st * 1103515245u + 12345u;
                    px[i] = static_cast<uint8_t>(st >> 16);
                }
                Image noise = makeImage(W, H, px);
                CHECK(safeDetect(noise, {}) != "");
            }
        }

        // 6. Hostile threshold options: inverted or zeroed windows must not
        //    hang or read out of bounds.
        {
            Image img = feltScene();
            DetectOptions o;
            o.feltHueMin = 300; o.feltHueMax = -10;   // empty window
            o.feltSatMin = 5.0; o.feltValMin = 5.0;
            o.areaMin = 1e9;
            CHECK(safeDetect(img, o) != "");
            DetectOptions o2;
            o2.areaMin = -1;
            o2.areaLoFactor = 99; o2.areaHiFactor = 0;
            o2.forceBallR = 1e6;
            o2.forceRect = {-1e9, -1e9, 1e9, 1e9};
            CHECK(safeDetect(img, o2) != "");
        }
    }

    // Pocket-hole fragments must never classify as a black 8: with a shifted
    // felt rect (partial occlusion moves the fit, hence the pocket anchors)
    // the six dark holes used to leak into the detection list. A black disc
    // whose centre sits on the felt edge line is a hole, not a ball.
    {
        SynthScene sc = randomScene(4);
        Image img = renderSynth(sc, 4);
        const int hx = static_cast<int>(img.w * 0.55);
        const int hy = 22;  // centre just inside the top felt edge line
        for (int y = hy - 12; y <= hy + 12; ++y)
            for (int x = hx - 12; x <= hx + 12; ++x) {
                if ((x - hx) * (x - hx) + (y - hy) * (y - hy) <= 144 &&
                    x > 0 && y > 0 && x < img.w && y < img.h)
                    img.set(x, y, 14, 14, 17);
            }
        const DetectResult det = detectBalls(img);
        int eights = 0, phantom = 0;
        for (const auto& d : det.balls) {
            if (d.number != 8) continue;
            ++eights;
            if (std::hypot(d.px.x - hx, d.px.y - hy) < 20) ++phantom;
        }
        CHECK(phantom == 0);
        CHECK(eights == 1);  // only the scene's real 8-ball survives
    }

    // Portrait tables: phone-layout pool games rotate the table a quarter
    // turn. A CCW-rotated render must analyse exactly like the landscape
    // original - same numbers, same logical spots, pixels mapped back.
    {
        SynthScene sc = randomScene(4);
        const Image flat = renderSynth(sc, 4);
        Image port;
        port.w = flat.h;
        port.h = flat.w;
        port.px.assign(static_cast<size_t>(port.w) * port.h * 3, 0);
        for (int y = 0; y < flat.h; ++y)
            for (int x = 0; x < flat.w; ++x)
                for (int c = 0; c < 3; ++c)
                    port.px[(static_cast<size_t>(flat.w - 1 - x) * port.w +
                             static_cast<size_t>(y)) * 3 + c] =
                        flat.px[(static_cast<size_t>(y) * flat.w + x) * 3 + c];
        const DetectResult fd = detectBalls(flat);
        const DetectResult pd = detectBalls(port);
        CHECK(pd.feltRect.h() > pd.feltRect.w());   // px space stays portrait
        CHECK(fd.feltRect.w() > fd.feltRect.h());
        if (pd.balls.size() != fd.balls.size()) {
            std::printf("FAIL portrait: %d balls vs %d landscape\n",
                        (int)pd.balls.size(), (int)fd.balls.size());
            ++gFail;
        }
        for (const auto& d : fd.balls) {
            const Vec2 want{d.px.y, flat.w - 1.0 - d.px.x};
            bool ok = false;
            for (const auto& q : pd.balls)
                if (q.number == d.number && q.px.dist(want) < 3.0 &&
                    q.logical.dist(d.logical) < 3.0)
                    ok = true;
            if (!ok) {
                std::printf("FAIL portrait: ball %d lost in the quarter "
                            "turn\n", d.number);
                ++gFail;
            }
        }
        std::printf("portrait round trip: %d balls match the landscape "
                    "analysis\n", (int)pd.balls.size());
    }

    // Same-hue page background + anti-alias bridges: a real portrait game
    // painted its surround in the felt's hue family and the 1-2 px felt/
    // rail/background anti-aliasing pixels bridged felt and background into
    // one component spanning the whole window (30 detected "balls", most of
    // them ads). Erosion must cut the bridges and the interior tier must
    // pick the table, not the border-touching background.
    {
        SynthScene sc = randomScene(4);
        Image img = renderSynth(sc, 4);
        for (int y = 0; y < img.h; ++y)
            for (int x = 0; x < img.w; ++x) {
                if (x < 8 || y < 8 || x >= img.w - 8 || y >= img.h - 8)
                    img.set(x, y, 6, 60, 40);  // same-hue page background
            }
        for (int y = 0; y < img.h / 2; ++y)  // 10 px halo bridge: anti-
            for (int x = img.w / 2 - 5; x < img.w / 2 + 5; ++x)  // alias +
                img.set(x, y, 20, 95, 75);  // glow halo, 14 px post-dilation
        const DetectResult det = detectBalls(img);
        if (det.feltRect.x0 <= 4 || det.feltRect.y0 <= 4 ||
            det.feltRect.x1 >= img.w - 5 || det.feltRect.y1 >= img.h - 5) {
            std::printf("FAIL same-hue bg: felt rect (%.0f,%.0f)-(%.0f,%.0f) "
                        "escaped to the page\n", det.feltRect.x0,
                        det.feltRect.y0, det.feltRect.x1, det.feltRect.y1);
            ++gFail;
        }
        auto cam = [](const SceneBall& gb) {
            const Rgb bc = ballColorRGB(gb.color);
            const Hsv hb = rgbToHsv(bc.r, bc.g, bc.b);
            const Hsv hf = rgbToHsv(34, 138, 84);
            if (hb.s < 0.25 || hf.s < 0.25) return false;
            const double dh = std::fabs(hb.h - hf.h);
            return std::min(dh, 360.0 - dh) < 25.0;
        };
        int gt = 0, matched = 0;
        for (const auto& gb : sc.balls) {
            if (cam(gb)) continue;
            ++gt;
            for (const auto& d : det.balls)
                if (d.number == gb.number &&
                    d.logical.dist(gb.pos) < det.table.ballR * 1.5) {
                    ++matched;
                    break;
                }
        }
        if (matched < gt) {
            std::printf("FAIL same-hue bg: %d/%d balls under the bridged "
                        "mask\n", matched, gt);
            ++gFail;
        }
        std::printf("same-hue background: %d/%d balls, felt stays inside\n",
                    matched, gt);
    }

    if (gFail == 0) {
        std::printf("ALL VISION TESTS PASSED\n");
        return 0;
    }
    std::printf("%d VISION TEST FAILURES\n", gFail);
    return 1;
}
