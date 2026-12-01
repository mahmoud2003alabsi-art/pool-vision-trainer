// test_stick.cpp — live cue stick + power slider detectors: angle recovery
// from a drawn shaft, pull-back power, the no-stick case, the navy
// background false-positive guard, and the slider knob fraction.
#include "pool/vision.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

static int gFail = 0;

#define CHECK(cond)                                                         \
    do {                                                                    \
        if (!(cond)) {                                                      \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);     \
            ++gFail;                                                        \
        }                                                                   \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                               \
    do {                                                                    \
        if (std::fabs((a) - (b)) > (eps)) {                                 \
            std::printf("FAIL %s:%d  %.4f != %.4f\n", __FILE__, __LINE__,   \
                        static_cast<double>(a), static_cast<double>(b));    \
            ++gFail;                                                        \
        }                                                                   \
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

static void thickLine(std::vector<uint8_t>& px, int w, double x0, double y0,
                      double x1, double y1, double wd, int r, int g, int b) {
    double len = std::hypot(x1 - x0, y1 - y0);
    for (double t = 0; t <= len; t += 0.7) {
        double cx = x0 + (x1 - x0) * t / len;
        double cy = y0 + (y1 - y0) * t / len;
        disc(px, w, cx, cy, wd, r, g, b);
    }
}

static Image makeImage(int w, int h, std::vector<uint8_t>& px) {
    Image img;
    img.w = w;
    img.h = h;
    img.px = px;
    return img;
}

// Felt + cue ball + an optional stick. Stick at screen angle `stickDeg`
// (y grows down), tip touching the ball unless `gapR` > 0.
struct Scene {
    Image img;
    Vec2 cue{400, 300};
};

static Scene buildScene(double stickDeg, double gapR, bool navyAbove) {
    const int W = 800, H = 600;
    std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
    for (size_t i = 0; i < px.size(); i += 3) {
        px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;  // dark page bg
    }
    Rect field{100, 100, 700, 500};
    for (int y = static_cast<int>(field.y0); y < static_cast<int>(field.y1); ++y)
        for (int x = static_cast<int>(field.x0); x < static_cast<int>(field.x1); ++x)
            put(px, W, x, y, 45, 150, 90);  // green felt
    Scene sc;
    double R = 14.0;
    // cue ball
    disc(px, W, sc.cue.x, sc.cue.y, R, 250, 250, 250);
    // stick: wood shaft with a dark edge, screen angle stickDeg
    double a = stickDeg * 3.14159265358979323846 / 180.0;
    double dx = std::cos(a), dy = std::sin(a);
    double tipR = R * 1.05 + gapR * R;
    double len = 8.5 * R;
    double x0 = sc.cue.x + dx * tipR, y0 = sc.cue.y + dy * tipR;
    double x1 = sc.cue.x + dx * (tipR + len), y1 = sc.cue.y + dy * (tipR + len);
    thickLine(px, W, x0, y0, x1, y1, 2.0, 150, 105, 60);   // tan shaft
    thickLine(px, W, x0 + dy * 3, y0 - dx * 3, x1 + dy * 3, y1 - dx * 3,
              1.2, 60, 40, 25);                            // dark edge
    if (navyAbove) {
        // navy game background block above the felt (hue ~215)
        for (int y = 20; y < 100; ++y)
            for (int x = 150; x < 650; ++x)
                put(px, W, x, y, 25, 40, 68);
        // the stick still crosses it (over the dark UI)
        thickLine(px, W, x0, y0 - 0, x1, y1, 2.0, 150, 105, 60);
    }
    sc.img = makeImage(W, H, px);
    return sc;
}

int main() {
    Rect field{100, 100, 700, 500};
    double R = 14.0;

    // 1. Stick touching the ball at 45 deg up-right -> aim = down-left.
    {
        Scene sc = buildScene(315.0, 0.0, false);  // screen: up-right
        CueStick st = findCueStick(sc.img, sc.cue, R, field);
        CHECK(st.found);
        if (st.found) {
            // aim direction = opposite the shaft: down-left ~135 deg
            double aimDeg = std::atan2(st.dir.y, st.dir.x) * 180.0 /
                            3.14159265358979323846;
            double d = std::fabs(aimDeg - 135.0);
            if (d > 180) d = 360 - d;
            CHECK(d < 15.0);
            CHECK(st.power < 0.25);  // touching = idle
        }
    }

    // 2. Pulled-back stick: gap 4R -> power ~0.5.
    {
        Scene sc = buildScene(300.0, 4.0, false);
        CueStick st = findCueStick(sc.img, sc.cue, R, field);
        CHECK(st.found);
        if (st.found) CHECK_NEAR(st.power, 0.5, 0.18);
    }

    // 3. No stick at all -> not found.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x)
                put(px, W, x, y, 45, 150, 90);
        disc(px, W, 400, 300, R, 250, 250, 250);
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, {400, 300}, R, field);
        CHECK(!st.found);
    }

    // 4. Navy background above the felt: the stick over it is still found
    //    and the navy itself must not fabricate extra directions (the
    //    recovered aim stays within tolerance of the true one).
    {
        Scene sc = buildScene(285.0, 0.0, true);
        CueStick st = findCueStick(sc.img, sc.cue, R, field);
        CHECK(st.found);
        if (st.found) {
            double aimDeg = std::atan2(st.dir.y, st.dir.x) * 180.0 /
                            3.14159265358979323846;
            double d = std::fabs(aimDeg - 105.0);
            if (d > 180) d = 360 - d;
            CHECK(d < 15.0);
        }
    }

    // 5. Power slider: orange bar with a whiter knob at 40% of its height.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x)
                put(px, W, x, y, 45, 150, 90);
        // bar: hue 28, s 0.57, v 0.95 -> rgb(242,164,102)-ish
        for (int y = 150; y < 390; ++y)
            for (int x = 60; x < 65; ++x)
                put(px, W, x, y, 242, 164, 102);
        // knob at y = 150 + 0.40*240 = 246: whiter (v ~1, s ~0.3)
        for (int y = 240; y <= 252; ++y)
            for (int x = 58; x < 67; ++x)
                put(px, W, x, y, 255, 222, 180);
        Image img = makeImage(W, H, px);
        double pw = findPowerSlider(img, field, R);
        CHECK(pw >= 0);
        if (pw >= 0) CHECK_NEAR(pw, 0.40, 0.10);
    }

    // 6. Bar without a visible knob -> unknown (-1), never a fake number.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x)
                put(px, W, x, y, 45, 150, 90);
        for (int y = 150; y < 390; ++y)
            for (int x = 60; x < 65; ++x)
                put(px, W, x, y, 242, 164, 102);
        Image img = makeImage(W, H, px);
        double pw = findPowerSlider(img, field, R);
        CHECK_NEAR(pw, -1.0, 1e-9);
    }

    // 7. Straightness gate: a LONE hairline of stick-colored pixels (a rail
    //    edge, a scratch, a wood-colored UI strip) must NOT be reported as a
    //    cue stick. A real shaft is ~4 px wide, so its +-2 deg neighbours
    //    still see it; a hairline's neighbours collapse. The gate used to
    //    include d == 0 in its own maximum, which made it dead code.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x)
                put(px, W, x, y, 45, 150, 90);
        Vec2 cue{400, 300};
        disc(px, W, cue.x, cue.y, R, 250, 250, 250);
        double a = 20.0 * 3.14159265358979323846 / 180.0;
        double dx = std::cos(a), dy = std::sin(a);
        thickLine(px, W, cue.x + dx * R * 1.1, cue.y + dy * R * 1.1,
                  cue.x + dx * R * 10.0, cue.y + dy * R * 10.0, 0.4,
                  150, 105, 60);  // hairline, wood colored, 9R long
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, cue, R, field);
        CHECK(!st.found);
    }

    // 8. Wood rail false positive: the frame around the felt is stick-coloured
    //    by definition, so a cue ball near a cushion used to fabricate a phantom
    //    stick (found=true, power=1.0, aim pointing INTO the rail) - which the
    //    overlay drew as the live aim and `simulate` read as the player's own
    //    pull. The shaft is thin (~0.4R at the tip) and the rail is not, so the
    //    thickness gate must reject it. Reproduces tests/fixtures/table_seed2
    //    and table_seed3, where this fired on every run.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;  // dark page bg
        }
        Rect wood{84, 84, 716, 516};  // 16px frame around the felt
        for (int y = static_cast<int>(wood.y0); y < static_cast<int>(wood.y1); ++y)
            for (int x = static_cast<int>(wood.x0);
                 x < static_cast<int>(wood.x1); ++x)
                put(px, W, x, y, 150, 105, 60);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x) put(px, W, x, y, 45, 150, 90);
        Vec2 cue{122, 406};  // frozen near the bottom-left cushion
        disc(px, W, cue.x, cue.y, R, 250, 250, 250);
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, cue, R, field);
        CHECK(!st.found);
    }

    // 9. Same framed table, real shaft: the tip is over the cloth, so the stick
    //    must still be found and the aim must come back opposite the shaft.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (size_t i = 0; i < px.size(); i += 3) {
            px[i] = 30; px[i + 1] = 32; px[i + 2] = 38;
        }
        for (int y = 84; y < 516; ++y)
            for (int x = 84; x < 716; ++x) put(px, W, x, y, 150, 105, 60);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x) put(px, W, x, y, 45, 150, 90);
        Vec2 cue{122, 406};
        disc(px, W, cue.x, cue.y, R, 250, 250, 250);
        double a = -30.0 * 3.14159265358979323846 / 180.0;  // shaft up-right
        double dx = std::cos(a), dy = std::sin(a);
        thickLine(px, W, cue.x + dx * R * 1.05, cue.y + dy * R * 1.05,
                  cue.x + dx * R * 8.0, cue.y + dy * R * 8.0, 2.0, 150, 105, 60);
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, cue, R, field);
        CHECK(st.found);
        if (st.found) {
            double aimDeg = std::atan2(st.dir.y, st.dir.x) * 180.0 /
                            3.14159265358979323846;
            double d = std::fabs(aimDeg - 150.0);
            if (d > 180) d = 360 - d;
            CHECK(d < 15.0);
        }
    }

    // 10. A shaft that runs PAST the felt into the frame and beyond must still
    //     be found: the ray bound is the image, not the felt (measured on real
    //     captures, where clipping to the felt cut the visible stick to ~3R).
    //     The gates above are about the TIP only, and the tip stays on cloth.
    {
        Scene sc = buildScene(100.0, 0.0, false);  // shaft down, 8.5R long
        // extend it well past the felt edge (y = 500) and the frame
        double a = 100.0 * 3.14159265358979323846 / 180.0;
        double dx = std::cos(a), dy = std::sin(a);
        std::vector<uint8_t> px = sc.img.px;
        thickLine(px, 800, sc.cue.x + dx * R * 1.05, sc.cue.y + dy * R * 1.05,
                  sc.cue.x + dx * R * 20.0, sc.cue.y + dy * R * 20.0, 2.0, 150,
                  105, 60);
        sc.img.px = px;
        CueStick st = findCueStick(sc.img, sc.cue, R, field);
        CHECK(st.found);
        if (st.found) {
            double aimDeg = std::atan2(st.dir.y, st.dir.x) * 180.0 /
                            3.14159265358979323846;
            double d = std::fabs(aimDeg - (-80.0));
            if (d > 180) d = 360 - d;
            CHECK(d < 15.0);
        }
    }

    // 11. A wood-coloured OBJECT BALL is not a cue. The yellow/orange solids and
    //     stripes read as stick-coloured, and `rayLen` measures out to the far
    //     side of whatever it hits, so the 5R minimum never excluded a ball 7R
    //     away: the curated demo fixture reported a phantom cue pointing at the
    //     9-ball with power 0.63. A ball's run is only its own diameter (2R), a
    //     shaft's is far longer.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x) put(px, W, x, y, 45, 150, 90);
        Vec2 cue{400, 300};
        disc(px, W, cue.x, cue.y, R, 250, 250, 250);
        disc(px, W, cue.x - R * 7.0, cue.y, R, 240, 200, 60);  // yellow 9-ball
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, cue, R, field);
        CHECK(!st.found);
    }

    // 12. Same scene, real shaft pointing the other way: the ball must not stop
    //     the detector from finding a genuine cue on the opposite side.
    {
        const int W = 800, H = 600;
        std::vector<uint8_t> px(static_cast<size_t>(W) * H * 3, 0);
        for (int y = 100; y < 500; ++y)
            for (int x = 100; x < 700; ++x) put(px, W, x, y, 45, 150, 90);
        Vec2 cue{400, 300};
        disc(px, W, cue.x, cue.y, R, 250, 250, 250);
        disc(px, W, cue.x - R * 7.0, cue.y, R, 240, 200, 60);  // yellow 9-ball
        double a = 20.0 * 3.14159265358979323846 / 180.0;  // shaft down-right
        double dx = std::cos(a), dy = std::sin(a);
        thickLine(px, W, cue.x + dx * R * 1.05, cue.y + dy * R * 1.05,
                  cue.x + dx * R * 8.0, cue.y + dy * R * 8.0, 2.0, 150, 105, 60);
        Image img = makeImage(W, H, px);
        CueStick st = findCueStick(img, cue, R, field);
        CHECK(st.found);
        if (st.found) {
            double aimDeg = std::atan2(st.dir.y, st.dir.x) * 180.0 /
                            3.14159265358979323846;
            double d = std::fabs(aimDeg - (-160.0));
            if (d > 180) d = 360 - d;
            CHECK(d < 15.0);
        }
    }

    if (gFail == 0) std::printf("stick/slider tests OK\n");
    return gFail == 0 ? 0 : 1;
}
