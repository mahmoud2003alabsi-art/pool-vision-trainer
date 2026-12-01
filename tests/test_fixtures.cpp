// test_fixtures.cpp — detection regression fixtures: re-run the detector over
// the committed PNGs in tests/fixtures/ and compare with what manifest.txt
// records (felt rect, ball radius, ball numbers and pixel positions, and
// whether a cue stick was found).
//
// Why this file exists: the thresholds in include/pool/vision.hpp were
// calibrated on real 8 Ball Pool window captures that are not in the
// repository, so until now NOTHING pinned what the detector actually returns.
// Every other vision test here builds its own synthetic image, which means a
// threshold change that shifts real-world behaviour could pass the whole suite.
// These fixtures are the recorded output; a failure means src/vision.cpp sees
// something different than it did when the manifest was written. Decide whether
// that is intended, then regenerate with tests/fixtures/regenerate.sh.
//
// The expectations are the detector's CURRENT numbers on seeded synthetic
// scenes, not a hand-verified ideal - synthetic renders are not a perfect oracle
// (pocket-corner felt blobs and balls whose hue is close to the felt can still
// be missed). They are a drift alarm, and the place a real capture should be
// pinned once one is available.
#include "pool/vision.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#ifndef PV_FIXTURE_DIR
// Fallback for a manual build: run the binary from the repository root.
#define PV_FIXTURE_DIR "tests/fixtures"
#endif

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
            std::printf("FAIL %s:%d  %.4f != %.4f (eps %.4f)\n", __FILE__,  \
                        __LINE__, static_cast<double>(a),                   \
                        static_cast<double>(b), static_cast<double>(eps));  \
            ++gFail;                                                        \
        }                                                                   \
    } while (0)

using namespace pool;

namespace {

struct ExpectBall {
    int number = -1;
    double x = 0, y = 0;  // centroid, image pixels
};

struct Fixture {
    std::string file;
    int w = 0, h = 0;
    Rect felt{0, 0, 0, 0};
    double ballR = 0;
    bool stick = false;
    std::vector<ExpectBall> balls;
};

// manifest.txt is deliberately a line-oriented format, not JSON: the repository
// has a JSON *writer* only, and a fixture record must stay readable (and
// hand-editable for a real capture) without pulling a parser into the tests.
std::vector<Fixture> readManifest(const std::string& path) {
    std::vector<Fixture> out;
    std::ifstream in(path);
    if (!in) {
        std::printf("FAIL cannot open %s\n", path.c_str());
        std::printf("     regenerate the fixtures: tests/fixtures/regenerate.sh\n");
        ++gFail;
        return out;
    }
    std::string line;
    Fixture cur;
    bool have = false;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string key;
        ss >> key;
        if (key == "fixture") {
            if (have) out.push_back(cur);
            cur = Fixture{};
            have = true;
            ss >> cur.file;
            CHECK(!cur.file.empty());
        } else if (key == "w") {
            ss >> cur.w;
        } else if (key == "h") {
            ss >> cur.h;
        } else if (key == "felt") {
            ss >> cur.felt.x0 >> cur.felt.y0 >> cur.felt.x1 >> cur.felt.y1;
        } else if (key == "ballr") {
            ss >> cur.ballR;
        } else if (key == "stick") {
            int v = 0;
            ss >> v;
            cur.stick = v != 0;
        } else if (key == "balls") {
            int n = 0;
            ss >> n;
            cur.balls.reserve(static_cast<size_t>(std::max(0, n)));
        } else if (key == "ball") {
            ExpectBall b;
            ss >> b.number >> b.x >> b.y;
            cur.balls.push_back(b);
        } else if (key == "end") {
            if (have) out.push_back(cur);
            cur = Fixture{};
            have = false;
        } else {
            std::printf("FAIL %s: unknown manifest key '%s'\n", path.c_str(),
                        key.c_str());
            ++gFail;
        }
    }
    if (have) out.push_back(cur);
    return out;
}

std::vector<ExpectBall> sortedBalls(const std::vector<Detection>& d) {
    std::vector<ExpectBall> v;
    v.reserve(d.size());
    for (const Detection& b : d) v.push_back({b.number, b.px.x, b.px.y});
    std::sort(v.begin(), v.end(), [](const ExpectBall& a, const ExpectBall& b) {
        if (a.number != b.number) return a.number < b.number;
        if (a.x != b.x) return a.x < b.x;
        return a.y < b.y;
    });
    return v;
}

void compareBalls(const std::string& name, const std::vector<ExpectBall>& want,
                  const std::vector<ExpectBall>& got) {
    if (want.size() != got.size()) {
        std::printf("FAIL %s: detected %zu balls, manifest records %zu\n",
                    name.c_str(), got.size(), want.size());
        for (const ExpectBall& b : got)
            std::printf("       got  num=%2d px=(%.1f,%.1f)\n", b.number, b.x,
                        b.y);
        for (const ExpectBall& b : want)
            std::printf("       want num=%2d px=(%.1f,%.1f)\n", b.number, b.x,
                        b.y);
        ++gFail;
        return;
    }
    for (size_t i = 0; i < want.size(); ++i) {
        if (want[i].number != got[i].number) {
            std::printf("FAIL %s: ball #%zu is number %d, manifest says %d "
                        "(px %.1f,%.1f vs %.1f,%.1f)\n",
                        name.c_str(), i, got[i].number, want[i].number, got[i].x,
                        got[i].y, want[i].x, want[i].y);
            ++gFail;
            continue;
        }
        // Sub-pixel tolerance: the centroid is a weighted mean over the blob, so
        // a different compiler's arithmetic must not be able to fail the test,
        // while a threshold change that moves a detection by a pixel does.
        if (std::fabs(want[i].x - got[i].x) > 0.75 ||
            std::fabs(want[i].y - got[i].y) > 0.75) {
            std::printf("FAIL %s: ball %d moved to (%.2f,%.2f), manifest says "
                        "(%.2f,%.2f)\n",
                        name.c_str(), got[i].number, got[i].x, got[i].y,
                        want[i].x, want[i].y);
            ++gFail;
        }
    }
}

void checkFixture(const std::string& dir, const Fixture& fx) {
    const std::string path = dir + "/" + fx.file;
    const std::string name = fx.file;

    Image img;
    try {
        img = loadImage(path);
    } catch (const std::exception& e) {
        std::printf("FAIL %s: cannot load: %s\n", name.c_str(), e.what());
        ++gFail;
        return;
    }

    // 1. The committed image is the one the manifest describes.
    CHECK(img.w == fx.w);
    CHECK(img.h == fx.h);
    CHECK(img.px.size() == static_cast<size_t>(fx.w) * fx.h * 3);
    if (img.w != fx.w || img.h != fx.h) return;

    // 2. Detection reproduces the record.
    DetectResult det = detectBalls(img);
    CHECK_NEAR(det.feltRect.x0, fx.felt.x0, 0.5);
    CHECK_NEAR(det.feltRect.y0, fx.felt.y0, 0.5);
    CHECK_NEAR(det.feltRect.x1, fx.felt.x1, 0.5);
    CHECK_NEAR(det.feltRect.y1, fx.felt.y1, 0.5);
    CHECK_NEAR(det.ballRPx, fx.ballR, 0.15);
    compareBalls(name, fx.balls, sortedBalls(det.balls));

    // 3. Invariants that hold no matter what the manifest says.
    {
        std::set<int> seen;
        int cue = -1;
        for (const Detection& b : det.balls) {
            CHECK(b.number >= 0 && b.number <= 15);
            // A duplicated number means one ball was detected twice (the
            // radius estimate halved and both halves were kept).
            CHECK(seen.insert(b.number).second);
            CHECK(b.rPx > 0.5 * det.ballRPx && b.rPx < 2.0 * det.ballRPx);
            // Every detection sits on the cloth, not in the frame.
            CHECK(b.px.x >= det.feltRect.x0 - det.ballRPx);
            CHECK(b.px.y >= det.feltRect.y0 - det.ballRPx);
            CHECK(b.px.x <= det.feltRect.x1 + det.ballRPx);
            CHECK(b.px.y <= det.feltRect.y1 + det.ballRPx);
            // Logical coordinates land inside the logical table.
            CHECK(b.logical.x >= -1.0 && b.logical.x <= det.table.w + 1.0);
            CHECK(b.logical.y >= -1.0 && b.logical.y <= det.table.h + 1.0);
            if (b.kind == "cue") cue++;
        }
        CHECK(cue <= 1);  // at most one cue ball
    }

    // 4. Detection is deterministic: same image in, same numbers out. The
    //    overlay re-runs this every frame and caches recipes on the result, so
    //    a frame-to-frame difference would churn the whole solver pipeline.
    {
        DetectResult again = detectBalls(img);
        CHECK(again.balls.size() == det.balls.size());
        CHECK(again.feltRect.x0 == det.feltRect.x0);
        CHECK(again.feltRect.y1 == det.feltRect.y1);
        CHECK(again.ballRPx == det.ballRPx);
        for (size_t i = 0; i < std::min(again.balls.size(), det.balls.size());
             ++i) {
            CHECK(again.balls[i].px.x == det.balls[i].px.x);
            CHECK(again.balls[i].px.y == det.balls[i].px.y);
            CHECK(again.balls[i].number == det.balls[i].number);
        }
    }

    // 5. Locking the boundary to the rect detection just produced must not
    //    change the answer: that is exactly what `tune --rect`, `analyze --felt`
    //    and the overlay's F10 lock do.
    {
        DetectOptions opt;
        opt.forceRect = det.feltRect;
        DetectResult locked = detectBalls(img, opt);
        CHECK_NEAR(locked.feltRect.x0, det.feltRect.x0, 0.5);
        CHECK_NEAR(locked.feltRect.y1, det.feltRect.y1, 0.5);
        compareBalls(name + " (locked rect)", fx.balls,
                     sortedBalls(locked.balls));
    }

    // 6. Cue stick: no fixture has one drawn in it, so `stick 0` is the record.
    //    These images are what caught two phantom-stick bugs: a ray skimming the
    //    wood frame around the felt, and a ray that ends on a wood-coloured
    //    object ball. Both reported found=true with power 1.0, which the overlay
    //    drew as the live aim and `simulate` read as the player's own pull.
    {
        int cue = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue") cue = static_cast<int>(i);
        if (cue >= 0) {
            CueStick st = findCueStick(img, det.balls[cue].px, det.ballRPx,
                                       det.feltRect);
            if (st.found != fx.stick) {
                std::printf("FAIL %s: cue stick found=%d power=%.2f "
                            "dir=(%.2f,%.2f), manifest says found=%d\n",
                            name.c_str(), st.found ? 1 : 0, st.power, st.dir.x,
                            st.dir.y, fx.stick ? 1 : 0);
                ++gFail;
            }
            if (st.found) {
                CHECK(st.power >= 0.0 && st.power <= 1.0);
                CHECK_NEAR(std::hypot(st.dir.x, st.dir.y), 1.0, 1e-6);
            }
        } else {
            CHECK(!fx.stick);  // a stick without a cue ball makes no sense
        }
    }
}

}  // namespace

int main() {
    const std::string dir = PV_FIXTURE_DIR;
    const std::vector<Fixture> fixtures = readManifest(dir + "/manifest.txt");
    if (fixtures.empty() && gFail == 0) {
        std::printf("FAIL %s/manifest.txt records no fixtures\n", dir.c_str());
        ++gFail;
    }
    for (const Fixture& fx : fixtures) checkFixture(dir, fx);

    if (gFail == 0)
        std::printf("fixture tests OK (%zu image(s))\n", fixtures.size());
    return gFail == 0 ? 0 : 1;
}
