// test_main.cpp — the CLI itself: src/main.cpp is linked into this binary
// (with PV_NO_MAIN so this file owns main()) and driven end to end, then the
// FILES it produced are inspected.
//
// What this pins down that no other test could:
//   * pool/hud.hpp — the one-line recipe drawn over the cue ball. It used to be
//     `line.insert(line.find(" PS"), spin)`: if the wording ever lost " PS",
//     find() returned npos and insert() threw std::out_of_range, i.e. `analyze`
//     died AFTER doing all of its work and wrote neither PNG nor JSON.
//   * the reported version comes from CMake's project(VERSION ...) instead of
//     two hardcoded "1.0.0" strings that could disagree.
//   * `tune --save` writes pool-overlay.ini through overlay/menu_ui.hpp's own
//     serializer, and the overlay's own parser reads it back unchanged. The
//     hand-rolled fprintf it replaced was already missing `trainer=` and
//     overwrote the user's `window=`.
//   * bare invocation prints the usage and exits 0; unknown commands exit 2
//     (the exit-code matrix in CI covers the rest, since usageError() calls
//     std::exit() and would take this process with it).
#include "menu_ui.hpp"
#include "pool/geom.hpp"
#include "pool/hud.hpp"
#include "pool/render.hpp"  // Rgb, for the shot-colour palette check
#include "pool/vision.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

// Defined in src/main.cpp (PV_NO_MAIN leaves main() to this file).
int runMain(int argc, char** argv);
pool::Rgb shotColor(int i);  // annotated-arrow colour, one per shot rank

#ifndef PV_VERSION
#define PV_VERSION "0.0.0-unknown"
#endif

static int gFail = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            ++gFail;                                                       \
        }                                                                  \
    } while (0)

#define CHECK_EQ(a, b)                                                     \
    do {                                                                   \
        std::string av = (a), bv = (b);                                    \
        if (av != bv) {                                                    \
            std::printf("FAIL %s:%d  [%s] != [%s]\n", __FILE__, __LINE__,  \
                        av.c_str(), bv.c_str());                           \
            ++gFail;                                                       \
        }                                                                  \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                              \
    do {                                                                   \
        double av = (a), bv = (b);                                         \
        if (!(std::fabs(av - bv) <= (tol))) {                              \
            std::printf("FAIL %s:%d  %g != %g (tol %g)\n", __FILE__,       \
                        __LINE__, av, bv, static_cast<double>(tol));       \
            ++gFail;                                                       \
        }                                                                  \
    } while (0)

namespace fs = std::filesystem;
using namespace pool;

namespace {

// Run the CLI in-process. Arguments are copied so the caller can pass literals.
int run(const std::vector<std::string>& args) {
    std::string prog = "pool-trainer";
    std::vector<std::string> owned = args;
    std::vector<char*> argv;
    argv.push_back(&prog[0]);
    for (auto& s : owned) argv.push_back(&s[0]);
    argv.push_back(nullptr);
    return runMain(static_cast<int>(argv.size()) - 1, argv.data());
}

std::string readAll(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return std::string();
    return std::string((std::istreambuf_iterator<char>(f)),
                       std::istreambuf_iterator<char>());
}

bool has(const std::string& hay, const std::string& needle) {
    return hay.find(needle) != std::string::npos;
}

}  // namespace

int main() {
    // ---- 1. HUD line ---------------------------------------------------
    CHECK_EQ(hudLine(0.45, 0.87, "draw"), "PWR 45% DRAW PS 87%");
    CHECK_EQ(hudLine(0.45, 0.87, "stun"), "PWR 45% STUN PS 87%");
    CHECK_EQ(hudLine(1.0, 1.0, "follow"), "PWR 100% FOLLOW PS 100%");
    CHECK_EQ(hudLine(0.0, 0.0, "draw"), "PWR 0% DRAW PS 0%");
    // English is abbreviated away, exactly as the old first-word logic did.
    CHECK_EQ(hudLine(0.45, 0.87, "draw + right english"),
             "PWR 45% DRAW PS 87%");
    CHECK_EQ(hudLine(0.45, 0.87, "follow + left english"),
             "PWR 45% FOLLOW PS 87%");
    // No spin label must not leave a double space or an empty token.
    CHECK_EQ(hudLine(0.45, 0.87, ""), "PWR 45% PS 87%");
    // Rounding and clamping-ish edges: nothing may throw, nothing may read
    // past the buffer.
    CHECK_EQ(hudLine(0.4567, 0.8734, "draw"), "PWR 46% DRAW PS 87%");
    CHECK_EQ(hudLine(0.004, 0.999, "draw"), "PWR 0% DRAW PS 100%");
    const std::string nanLine =
        hudLine(std::nan(""), std::nan(""), "draw");  // no throw, no crash
    CHECK(has(nanLine, "PWR") && has(nanLine, "PS"));
    CHECK(nanLine.size() < 96);

    CHECK_EQ(spinAbbrev("draw + right english"), "DRAW");
    CHECK_EQ(spinAbbrev("stun"), "STUN");
    CHECK_EQ(spinAbbrev(""), "");
    CHECK_EQ(spinAbbrev(" leading space"), "");  // substr(0, find(' '))
    CHECK(spinAbbrev(std::string(400, 'x')).size() == 400);  // no fixed buffer

    // ---- 1b. the shot colour palette stays inside its array -------------
    // `palette[i & 3]` on a 3-entry array handed back index 3 for every fourth
    // shot (UBSan: "index 3 out of bounds for type 'Rgb [3]'"), i.e. the
    // annotated arrows were drawn with a colour read past the palette.
    {
        const Rgb pal[3] = {{255, 214, 40}, {255, 140, 30}, {235, 80, 200}};
        for (int i = -8; i <= 40; ++i) {
            const Rgb c = shotColor(i);
            const int want = ((i % 3) + 3) % 3;
            CHECK(c.r == pal[want].r && c.g == pal[want].g &&
                  c.b == pal[want].b);
        }
        // The three colours really are distinct, and the cycle repeats.
        CHECK(shotColor(0).r != shotColor(1).r || shotColor(0).g != shotColor(1).g);
        CHECK(shotColor(3).r == shotColor(0).r && shotColor(3).g == shotColor(0).g);
    }

    // ---- 2. one pi, from one header ------------------------------------
    CHECK_NEAR(kPi, 3.14159265358979323846, 1e-18);
    CHECK_NEAR(std::cos(kPi), -1.0, 1e-15);
    CHECK_NEAR(std::atan2(0.0, -1.0) * 180.0 / kPi, 180.0, 1e-12);

    // ---- 3. usage / version -------------------------------------------
    CHECK(run({}) == 0);                 // prints the usage, exits 0
    CHECK(run({"version"}) == 0);        // prints "pool-vision-trainer <ver>"
    // NOTE: --help, unknown options and malformed values all end in
    // usageError() -> std::exit(), which would take this test process with
    // it. Those paths are covered by the "Bad arguments exit cleanly" matrix
    // in CI (which runs the real binary); here only the in-process-safe ones.

    // ---- 4. end to end: demo -> analyze -> tune --save -----------------
    // Next to the test binary (ctest runs each test in the build tree), NOT in
    // /tmp: a world-writable directory is how a test gets its files swapped
    // under it, and it is what the security scan flags here.
    const fs::path tmp = fs::path("pv_cli_test");
    std::error_code ec;
    fs::remove_all(tmp, ec);
    fs::create_directories(tmp, ec);
    CHECK(!ec);

    CHECK(run({"demo", "--out", tmp.string(), "--seed", "3"}) == 0);
    const fs::path table = tmp / "table.png";
    CHECK(fs::exists(table));
    CHECK(fs::exists(tmp / "table_annotated.png"));  // demo runs the pipeline

    // The JSON carries the version CMake was configured with.
    const std::string demoJson = readAll(tmp / "table_result.json");
    CHECK(!demoJson.empty());
    CHECK(has(demoJson, std::string("\"version\":\"") + PV_VERSION + "\""));
    CHECK(has(demoJson, "\"tool\""));
    CHECK(has(demoJson, "\"felt_rect_x0\""));
    CHECK(has(demoJson, "\"ball_radius_px\""));

    // analyze draws the HUD over the cue ball: if hudLine() ever regressed to
    // the throwing find()/insert() form this call would abort the run.
    CHECK(run({"analyze", table.string(), "--out", tmp.string(), "--top",
               "1"}) == 0);
    CHECK(fs::exists(tmp / "table_annotated.png"));

    // The image size decides a --rect that is guaranteed to be inside it.
    const pool::Image img = pool::loadImage(table.string());
    CHECK(img.w > 8 && img.h > 8);

    CHECK(run({"tune", table.string(), "--out", tmp.string(), "--save",
               "--window", "My Game", "--max-rails", "2", "--top", "2"}) == 0);
    const fs::path ini = tmp / "pool-overlay.ini";
    CHECK(fs::exists(ini));
    const std::string text = readAll(ini);
    CHECK(has(text, "# pool-overlay.ini - generated by: pool-trainer tune"));
    CHECK(has(text, "window=My Game"));
    CHECK(has(text, "trainer="));       // the key the old fprintf omitted
    CHECK(has(text, "feltTolS="));
    CHECK(has(text, "manualRect=0"));

    // Read it back with the overlay's OWN parser: same code path the Windows
    // overlay takes at startup, so a format drift fails here.
    mui::Settings back;
    mui::iniApply(back, text);
    CHECK_EQ(back.window, "My Game");
    CHECK(back.rails == 2);
    CHECK(back.shots >= 1 && back.shots <= 5);
    CHECK(back.fps == 12);
    CHECK(back.manualRect == 0);
    CHECK(back.tableW >= 200 && back.tableH >= 100);
    CHECK_NEAR(back.tableW, 900.0, 1.0);
    CHECK_NEAR(back.tableH, 450.0, 1.0);  // the trainer's own default
                                          // (the overlay defaults to 530)

    // A locked rect round-trips too, and `--window auto` is written verbatim.
    const std::string rx0 = std::to_string(img.w / 10);
    const std::string ry0 = std::to_string(img.h / 10);
    const std::string rx1 = std::to_string(img.w * 9 / 10);
    const std::string ry1 = std::to_string(img.h * 9 / 10);
    CHECK(run({"tune", table.string(), "--out", tmp.string(), "--save",
               "--window", "auto",
               "--rect", rx0 + "," + ry0 + "," + rx1 + "," + ry1}) == 0);
    const std::string text2 = readAll(ini);
    mui::Settings locked;
    mui::iniApply(locked, text2);
    CHECK_EQ(locked.window, "auto");
    // The flag is written for a human reading the file, but iniApply()
    // deliberately does NOT restore it: a rect marked on one screen would force
    // itself onto the next one and misalign every guide. Both halves of that
    // decision are pinned here.
    CHECK(has(text2, "manualRect=1"));
    CHECK(locked.manualRect == 0);
    CHECK_NEAR(locked.rectX0, 0.1, 0.02);
    CHECK_NEAR(locked.rectY0, 0.1, 0.02);
    CHECK_NEAR(locked.rectX1, 0.9, 0.02);
    CHECK_NEAR(locked.rectY1, 0.9, 0.02);
    CHECK(locked.rectX1 > locked.rectX0 && locked.rectY1 > locked.rectY0);

    // simulate also writes a JSON with the same version field.
    // -950 (the pre-validation "unset" sentinel) is now rejected at parse time;
    // a real negative angle still runs.
    CHECK(run({"simulate", table.string(), "--out", tmp.string(), "--dir",
               "-35"}) == 0);
    const std::string simJson = readAll(tmp / "table_sim_result.json");
    CHECK(!simJson.empty());
    CHECK(has(simJson, std::string("\"version\":\"") + PV_VERSION + "\""));

    // ---- 5. a manual aim names the ball it is pointed at ---------------
    // simulate used to call minPotPower() with NO target for a manual or
    // guideline aim, so it quoted the lowest power that pots ANY ball - a power
    // for a ball the player is not shooting at, with pSuccess measured on the
    // wrong ball too. firstBallOnRay() reads the target off the line.
    {
        const DetectResult det = detectBalls(img);
        int cue = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue" && cue < 0)
                cue = static_cast<int>(i);
        CHECK(cue >= 0);
        CHECK(det.balls.size() >= 2);
        if (cue >= 0 && det.balls.size() >= 2) {
            double bestD = -1, ang = 0;
            for (size_t i = 0; i < det.balls.size(); ++i) {
                if (static_cast<int>(i) == cue) continue;
                const Vec2 d = det.balls[i].px - det.balls[cue].px;
                const double L = d.len();
                if (L < 1) continue;
                if (bestD < 0 || L < bestD) {
                    bestD = L;
                    ang = std::atan2(d.y, d.x) * 180.0 / kPi;
                }
            }
            char deg[32];
            std::snprintf(deg, sizeof(deg), "%.3f", ang);  // --dir takes degrees
            CHECK(run({"simulate", table.string(), "--out", tmp.string(),
                       "--dir", deg}) == 0);
            const std::string j = readAll(tmp / "table_sim_result.json");
            CHECK(has(j, "-> ball "));  // the target was identified on the line
            CHECK(has(j, std::string("\"version\":\"") + PV_VERSION + "\""));
        }
    }

    // 6. bench: the video-responsiveness probe must run clean on a synthetic
    //    clip, on an image loop and on another cloth, and reject bad flags
    //    with the usual exit codes.
    {
        CHECK(run({"bench", "--frames", "6"}) == 0);
        CHECK(run({"bench", "--frames", "4", "--cloth", "blue"}) == 0);
        CHECK(run({"bench", (tmp / "table.png").string(), "--frames", "3"}) == 0);
        // Bad-flag probes (--frames 0, --cloth pink) stay in the CI bad-arg
        // matrix: usageError() exits the process, which would kill this
        // in-process test binary mid-run.
    }

    fs::remove_all(tmp, ec);

    if (gFail == 0) std::printf("CLI / HUD tests OK\n");
    return gFail == 0 ? 0 : 1;
}
