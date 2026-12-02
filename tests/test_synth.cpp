// test_synth.cpp — the synthetic scene generator that feeds `demo`,
// `simulate` and the whole CI pipeline: scene invariants, determinism, and
// the render -> detect round trip against the known ground truth.
//
// Two regressions are pinned here. randomScene() used to draw each ball's
// number independently, so a scene could contain the SAME number twice (the
// solver, the physics sim and the advice layer all identify balls by number),
// and it could exhaust its rejection-sampling tries and silently drop the
// 8-ball, leaving black.pos at the origin — a ball buried in the corner
// pocket.
#include "pool/synth.hpp"
#include "pool/vision.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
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

namespace {

// One scene's contract: legal numbers, no duplicates, exactly one cue and one
// 8-ball, everything inside the playing field and nothing overlapping.
void checkScene(const SynthScene& sc, const char* tag) {
    const double R = sc.table.ballR;
    std::vector<int> nums;
    int cue = 0, black = 0;
    for (const auto& b : sc.balls) {
        nums.push_back(b.number);
        if (b.number == 0) {
            ++cue;
            CHECK(b.kind == "cue");
            CHECK(b.color == "white");
        }
        if (b.number == 8) {
            ++black;
            CHECK(b.kind == "black");
            CHECK(b.color == "black");
        }
        if (b.number >= 1 && b.number <= 7) CHECK(b.kind == "solid");
        if (b.number >= 9 && b.number <= 15) CHECK(b.kind == "stripe");
        // Inside the field, clear of the cushions by a full radius.
        CHECK(b.pos.x > R && b.pos.x < sc.table.w - R);
        CHECK(b.pos.y > R && b.pos.y < sc.table.h - R);
        // Not sitting in a pocket.
        for (const auto& pk : sc.table.pockets)
            CHECK(b.pos.dist(pk.pos) > sc.table.pocketR);
    }
    std::set<int> uniq(nums.begin(), nums.end());
    if (uniq.size() != nums.size()) {
        std::printf("FAIL %s: duplicate ball numbers in scene (%zu balls, "
                    "%zu unique)\n", tag, nums.size(), uniq.size());
        ++gFail;
    }
    if (cue != 1) {
        std::printf("FAIL %s: expected exactly 1 cue ball, got %d\n", tag, cue);
        ++gFail;
    }
    if (black != 1) {
        std::printf("FAIL %s: expected exactly 1 eight ball, got %d\n", tag,
                    black);
        ++gFail;
    }
    // No overlapping balls (a physical impossibility, and it makes the
    // detector's job well defined).
    for (size_t i = 0; i < sc.balls.size(); ++i)
        for (size_t j = i + 1; j < sc.balls.size(); ++j)
            CHECK(sc.balls[i].pos.dist(sc.balls[j].pos) > 2.0 * R);
}

bool sameScene(const SynthScene& a, const SynthScene& b) {
    if (a.balls.size() != b.balls.size()) return false;
    for (size_t i = 0; i < a.balls.size(); ++i) {
        if (a.balls[i].number != b.balls[i].number) return false;
        if (a.balls[i].kind != b.balls[i].kind) return false;
        if (std::fabs(a.balls[i].pos.x - b.balls[i].pos.x) > 1e-9) return false;
        if (std::fabs(a.balls[i].pos.y - b.balls[i].pos.y) > 1e-9) return false;
    }
    return true;
}

// A ball whose own hue sits inside the felt hue is invisible to ANY colour-
// mask detector (green 6/14 on green cloth, blue 2/10 on 8BP blue): the felt
// mask swallows it. Recovery metrics skip those pairs; everything else must
// be found on every cloth colour.
bool camouflaged(const SceneBall& b, Rgb felt) {
    Rgb bc = ballColorRGB(b.color);
    Hsv hb = rgbToHsv(bc.r, bc.g, bc.b);
    Hsv hf = rgbToHsv(felt.r, felt.g, felt.b);
    if (hb.s < 0.25 || hf.s < 0.25) return false;  // white/black/gray cloth
    double dh = std::fabs(hb.h - hf.h);
    dh = std::min(dh, 360.0 - dh);
    return dh < 25.0;
}

const Rgb kGreenFelt{34, 138, 84};

}  // namespace

int main() {
    // 1. The curated demo layout is the one the README documents.
    {
        SynthScene sc = demoScene();
        checkScene(sc, "demoScene");
        CHECK(sc.balls.size() == 6);
        CHECK(sc.table.w > 0 && sc.table.h > 0);
        CHECK(sc.table.pockets.size() == 6);
    }

    // 2. Random layouts: same contract for many seeds, plus determinism.
    {
        for (unsigned seed = 1; seed <= 24; ++seed) {
            SynthScene sc = randomScene(seed);
            char tag[64];
            std::snprintf(tag, sizeof(tag), "randomScene(%u)", seed);
            checkScene(sc, tag);
            // cue + 4..7 object balls + the 8-ball
            CHECK(sc.balls.size() >= 6 && sc.balls.size() <= 9);
            CHECK(sameScene(sc, randomScene(seed)));  // seed -> scene is a function
        }
        // Different seeds really produce different layouts (a constant scene
        // would make every "random" test below vacuous).
        CHECK(!sameScene(randomScene(1), randomScene(2)));
        CHECK(!sameScene(randomScene(7), randomScene(700)));
        // Seed 0 must work too: mt19937(0) is a legal generator state.
        checkScene(randomScene(0), "randomScene(0)");
    }

    // 3. renderSynth geometry: felt + an 18 px wood margin on every side.
    {
        SynthScene sc = demoScene();
        Image img = renderSynth(sc, 42);
        CHECK(img.w == static_cast<int>(sc.table.w) + 36);
        CHECK(img.h == static_cast<int>(sc.table.h) + 36);
        CHECK(img.px.size() == static_cast<size_t>(img.w) * img.h * 3);
        CHECK(!img.empty());
        // Wood border at the corner, felt in the middle, a ball where the
        // scene says one is (logical + margin).
        CHECK(img.px[0] == 84 && img.px[1] == 52 && img.px[2] == 24);
        const SceneBall& cue = sc.balls[0];
        int cx = static_cast<int>(cue.pos.x) + 18;
        int cy = static_cast<int>(cue.pos.y) + 18;
        size_t ci = (static_cast<size_t>(cy) * img.w + cx) * 3;
        CHECK(img.px[ci] > 200 && img.px[ci + 1] > 200 && img.px[ci + 2] > 200);
        // Deterministic for a fixed noise seed; the felt noise changes with
        // the seed but the drawn balls do not move.
        Image img2 = renderSynth(sc, 42);
        CHECK(img2.px == img.px);
        Image img3 = renderSynth(sc, 7);
        CHECK(img3.px != img.px);
    }

    // 4. Round trip: the detector must recover the synthetic ground truth.
    //    This is what `demo` prints and what CI checks, so a regression in
    //    the colour classifier or the blob pipeline shows up here.
    {
        int totalGt = 0, totalMatched = 0, scenesWithEight = 0, scenes = 0;
        for (unsigned seed = 1; seed <= 8; ++seed) {
            SynthScene sc = randomScene(seed);
            Image img = renderSynth(sc, seed);
            DetectResult det;
            bool threw = false;
            try {
                det = detectBalls(img);
            } catch (const std::exception& e) {
                std::printf("FAIL randomScene(%u): detectBalls threw: %s\n",
                            seed, e.what());
                ++gFail;
                threw = true;
            }
            if (threw) continue;
            ++scenes;
            CHECK(!det.balls.empty());
            int matched = 0, eight = 0, gtBalls = 0;
            for (const auto& gb : sc.balls) {
                if (camouflaged(gb, kGreenFelt)) continue;  // invisible by physics
                ++gtBalls;
                double best = 1e30;
                const Detection* bd = nullptr;
                for (const auto& d : det.balls) {
                    double dd = d.logical.dist(gb.pos);
                    if (dd < best) { best = dd; bd = &d; }
                }
                if (bd && best < det.table.ballR * 1.5 &&
                    bd->number == gb.number) {
                    ++matched;
                    if (gb.number == 8) eight = 1;
                }
            }
            totalGt += gtBalls;
            totalMatched += matched;
            scenesWithEight += eight;
            // Every scene keeps most of its visible balls, and the 8-ball is
            // found.
            double ratio = gtBalls > 0
                               ? matched / static_cast<double>(gtBalls)
                               : 1.0;
            if (ratio < 0.75) {
                std::printf("FAIL randomScene(%u): only %d/%zu balls "
                            "recovered\n", seed, matched, sc.balls.size());
                ++gFail;
            }
            if (!eight) {
                std::printf("FAIL randomScene(%u): eight ball not recovered\n",
                            seed);
                ++gFail;
            }
        }
        CHECK(scenes == 8);
        CHECK(scenesWithEight == scenes);
        CHECK(totalMatched >= totalGt * 3 / 4);
        std::printf("synth round trip: %d/%d balls recovered\n", totalMatched,
                    totalGt);
    }

    // 4b. Every table colour: green (classic), blue (8 Ball Pool), red
    //     (tournament) and gray (broadcast) cloth. The felt must be found,
    //     the visible balls recovered and the 8-ball present on each.
    {
        const Rgb felts[] = {kGreenFelt, Rgb{23, 62, 132}, Rgb{122, 28, 34},
                             Rgb{72, 76, 82}};
        const char* names[] = {"green", "blue", "red", "gray"};
        for (size_t f = 0; f < 4; ++f) {
            for (unsigned seed : {4u, 8u}) {
                SynthScene sc = randomScene(seed);
                Image img = renderSynth(sc, seed, felts[f]);
                DetectResult det;
                bool threw = false;
                try {
                    det = detectBalls(img);
                } catch (const std::exception& e) {
                    std::printf("FAIL felt %s seed %u: %s\n", names[f], seed,
                                e.what());
                    ++gFail;
                    threw = true;
                }
                if (threw) continue;
                char tag[64];
                std::snprintf(tag, sizeof(tag), "felt %s seed %u", names[f],
                              seed);
                // The cloth rectangle covers most of the rendered felt.
                if (det.feltRect.w() < img.w * 0.6 ||
                    det.feltRect.h() < img.h * 0.6) {
                    std::printf("FAIL %s: felt rect (%.0f,%.0f)-(%.0f,%.0f) "
                                "in %dx%d\n", tag, det.feltRect.x0,
                                det.feltRect.y0, det.feltRect.x1,
                                det.feltRect.y1, img.w, img.h);
                    ++gFail;
                }
                int gt = 0, matched = 0, eight = 0;
                for (const auto& gb : sc.balls) {
                    if (camouflaged(gb, felts[f])) continue;
                    ++gt;
                    double best = 1e30;
                    const Detection* bd = nullptr;
                    for (const auto& d : det.balls) {
                        double dd = d.logical.dist(gb.pos);
                        if (dd < best) { best = dd; bd = &d; }
                    }
                    if (bd && best < det.table.ballR * 1.5 &&
                        bd->number == gb.number) {
                        ++matched;
                        if (gb.number == 8) eight = 1;
                    }
                }
                if (gt > 0 && matched < gt * 3 / 4) {
                    std::printf("FAIL %s: only %d/%d visible balls recovered\n",
                                tag, matched, gt);
                    ++gFail;
                }
                if (!eight) {
                    std::printf("FAIL %s: eight ball not recovered\n", tag);
                    ++gFail;
                }
            }
        }
        std::printf("felt colour matrix: 4 cloths x 2 seeds checked\n");
    }

    // 5. ballColorRGB documents the classifier's colour expectations.
    {
        Rgb y = ballColorRGB("yellow"), b = ballColorRGB("blue");
        Rgb k = ballColorRGB("black"), w = ballColorRGB("white");
        CHECK(y.r > 200 && y.g > 180 && y.b < 80);
        CHECK(b.b > b.r && b.b > 150);
        CHECK(k.r < 40 && k.g < 40 && k.b < 40);
        CHECK(w.r > 230 && w.g > 230 && w.b > 230);
        CHECK(ballColorRGB("no-such-color").r == w.r);  // unknown -> cue white
        Rgb m = ballColorRGB("maroon");
        CHECK_NEAR((m.r + m.g + m.b) / 3.0, 46.0, 20.0);  // dark red family
        // Stripes share the solid palette: 9 is yellow, 1 is yellow.
        CHECK(ballColorRGB("green").g > ballColorRGB("green").r);
    }

    if (gFail == 0) std::printf("synth scene tests OK\n");
    return gFail == 0 ? 0 : 1;
}
