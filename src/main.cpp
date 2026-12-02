// main.cpp — pool-trainer CLI.
//
//   pool-trainer demo   [--out DIR] [--seed N]
//       Generate a synthetic table, detect its balls, solve shots, write
//       table.png / table_annotated.png / result.json and a ground-truth
//       accuracy report.
//
//   pool-trainer analyze <image> [--out DIR] [--table WxH] [--max-rails N]
//       Detect balls on any top-down table image, solve shots, write
//       <image>_annotated.png / <image>_result.json. The top shots come
//       with a full RECIPE: recommended power, cue contact point (spin),
//       predicted ball destinations and the Monte-Carlo success probability.
//
//   pool-trainer simulate <image> [--out DIR] [--table WxH] [--power P]
//       [--contact DX,DY] [--dir DEG] [--shot N] [--max-rails N]
//       Detect balls, pick an aim (in-game guideline when visible, else the
//       best solved shot), run the full physics simulation with the given
//       power and cue contact point, and report the complete outcome:
//       every ball's path and rest position, potted balls, scratch warning
//       and the minimum power that pots. Writes <image>_sim_annotated.png
//       and <image>_sim_result.json.
//
//   pool-trainer tune <image> [--out DIR] [--table WxH] [--rect x0,y0,x1,y1]
//       [--ballr N] [--tols S] [--tolv V] [--no-strip] [--save]
//       Manual calibration on a screenshot: apply overrides, print what
//       detection finds, optionally --save them into pool-overlay.ini for
//       the live overlay to consume.
//
//   pool-trainer version
#include "pool/advice.hpp"
#include "pool/hud.hpp"
#include "pool/jsonw.hpp"
#include "pool/physics.hpp"
#include "pool/render.hpp"
#include "pool/solver.hpp"
#include "pool/synth.hpp"
#include "pool/vision.hpp"
// Platform-free half of the Windows overlay: the settings struct and the
// pool-overlay.ini serializer/parser. tune --save writes that file, so it has to
// agree with what the overlay reads - sharing the code is the only way to keep
// the two from drifting.
#include "menu_ui.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <map>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

using namespace pool;

// Single source of truth: CMake passes project(VERSION ...) in, so `version`,
// the JSON "version" field and a release tag can never disagree again (the
// string used to be hardcoded in two places).
#ifndef PV_VERSION
#define PV_VERSION "0.0.0-unknown"
#endif
static const char* const kVersion = PV_VERSION;

// Outside the anonymous namespace so tests/test_main.cpp can link to it: the
// annotated arrow colours are part of the output, and this one used to read past
// the end of its own palette.
Rgb shotColor(int i) {
    static const Rgb palette[] = {
        {255, 214, 40},   // amber
        {255, 140, 30},   // orange
        {235, 80, 200},   // magenta
    };
    constexpr int n = static_cast<int>(sizeof(palette) / sizeof(palette[0]));
    // Was `palette[i & 3]`: masking a 3-entry array with 3 yields indices 0..3,
    // so every fourth shot (--top 4 and up, or any i with the low bits set to 3)
    // read one element PAST the palette. UBSan: "index 3 out of bounds for type
    // 'Rgb [3]'" - garbage arrow colours, and a read the optimizer is free to
    // assume never happens.
    return palette[((i % n) + n) % n];
}

namespace {

struct Args {
    std::string cmd;
    std::string in;
    std::string out = "output";
    unsigned seed = 42;
    bool random = false;      // demo: render a random layout, not the curated one
    double tableW = 900, tableH = 450;
    int maxRails = 2;
    int top = 3;
    int frames = 240;             // bench: video frames / image passes
    std::string cloth = "green";  // bench: synthetic felt colour name
    double power = -1.0;      // <0 = auto (minimum that pots)
    double contactX = 0, contactY = 0;  // cue contact point, ball-radius units
    double dirDeg = 0;        // manual aim direction (image axes, y down)
    bool hasDirDeg = false;   // set by --dir, which is range-checked to
                              // [-360, 360]: an out-of-range value used to be
                              // taken modulo 360 and aimed somewhere else
    int shotIdx = 1;          // 1-based solver shot index for simulate
    // detection calibration overrides ("edit anything"), shared by every
    // command that runs detection
    double ballR = 0;          // px, 0 = auto
    double tolS = -1, tolV = -1;
    bool noStrip = false;
    bool saveIni = false;
    // tune --save: window title written into pool-overlay.ini (the overlay's
    // own default). Hardcoding it used to overwrite a saved title.
    std::string window = "8 Ball Pool";
};

// Forced table rect (--rect / --felt x0,y0,x1,y1, image pixels): runs
// detection with the felt FORCED, exactly as the overlay lock does.
static Rect g_feltRectOverride{0, 0, 0, 0};
static bool g_hasForcedRect = false;

// ---- usage + validated flag parsing -------------------------------------
// Every numeric flag used to go straight through std::stod/std::stoi, which
// THROWS on garbage. Nothing caught it, so `pool-trainer analyze x.png --power
// abc` died with std::terminate (SIGABRT, exit 134) and no message at all.
static const char* const kUsage =
    "pool-trainer - offline pool vision + shot solver\n"
    "\n"
    "usage:\n"
    "  pool-trainer demo     [--out DIR] [--seed N] [--random] [--max-rails N]\n"
    "                        [--top N]\n"
    "  pool-trainer analyze  <image> [--out DIR] [--table WxH] [--max-rails N]\n"
    "                        [--top N] [--felt x0,y0,x1,y1] [--ballr N]\n"
    "                        [--tols S] [--tolv V] [--no-strip]\n"
    "  pool-trainer simulate <image> [--out DIR] [--table WxH] [--power P]\n"
    "                        [--contact DX,DY] [--dir DEG] [--shot N]\n"
    "                        [--max-rails N] [--rect x0,y0,x1,y1] [--ballr N]\n"
    "                        [--tols S] [--tolv V] [--no-strip]\n"
    "  pool-trainer tune     <image> [--out DIR] [--table WxH]\n"
    "                        [--rect x0,y0,x1,y1] [--ballr N] [--tols S]\n"
    "                        [--tolv V] [--no-strip] [--save]\n"
    "  pool-trainer bench    [image] [--frames N] [--seed N] [--cloth C]\n"
    "                        video-responsiveness probe: runs the detection\n"
    "                        pipeline over a synthetic 60 fps clip (moving\n"
    "                        balls, per-frame noise) or N passes over image,\n"
    "                        and reports latency percentiles, throughput vs\n"
    "                        the 60/30 fps budgets, advice latency, jitter.\n"
    "  pool-trainer version\n"
    "  pool-trainer --help   this text\n"
    "\n"
    "options:\n"
    "  --out DIR          where the PNG/JSON artifacts go (default: output)\n"
    "  --seed N           demo seed: felt noise, and the layout when --random\n"
    "                     (default 42)\n"
    "  --random           demo: render a random scene instead of the curated\n"
    "                     one (the detection fixtures are generated this way)\n"
    "  --table WxH        logical playing field the detections map onto\n"
    "                     (default 900x450; the six pockets are re-laid out for\n"
    "                     the new size)\n"
    "  --max-rails N      max cushion bounces for bank/kick shots (default 2)\n"
    "  --top N            how many best shots to report and annotate (default 3)\n"
    "  --power P          cue power 0.05..1 (default: the player's own pull when\n"
    "                     visible, else the minimum power that pots)\n"
    "  --contact DX,DY    cue contact point in ball-radius units (+Y follow,\n"
    "                     -Y draw, X side english; default 0,0 = stun)\n"
    "  --dir DEG          manual aim direction in degrees, -360..360\n"
    "                        (image axes, y down)\n"
    "  --shot N           1-based solver shot to simulate (default 1)\n"
    "  --rect X0,Y0,X1,Y1 force the table rect, in image pixels. Accepted by\n"
    "  --felt X0,Y0,X1,Y1 every command that runs detection (the two are\n"
    "                     synonyms); --felt reads better when verifying a\n"
    "                     locked boundary, --rect when calibrating one.\n"
    "  --ballr N          force the ball radius in px (0 or absent = auto)\n"
    "  --tols S           felt match tolerance S\n"
    "  --tolv V           felt match tolerance V\n"
    "  --no-strip         keep in-game aim lines instead of stripping them\n"
    "  --save             tune: also write pool-overlay.ini into --out\n"
    "  --window TITLE     tune --save: window title to put in that ini\n"
    "                     (default \"8 Ball Pool\"; \"auto\" = any pool game)\n"
    "\n"
    "Exit codes: 0 ok, 1 pipeline/detection failure, 2 bad command line.\n";

void printUsage(FILE* out) { std::fputs(kUsage, out); }

[[noreturn]] void usageError(const std::string& msg) {
    std::fprintf(stderr, "error: %s\n", msg.c_str());
    std::fprintf(stderr, "try: pool-trainer --help\n");
    std::exit(2);
}

double flagDouble(const std::string& flag, const std::string& v) {
    size_t end = 0;
    double d = 0;
    try {
        d = std::stod(v, &end);
    } catch (const std::exception&) {
        usageError(flag + " expects a number, got '" + v + "'");
    }
    while (end < v.size() &&
           std::isspace(static_cast<unsigned char>(v[end])))
        ++end;
    if (end != v.size())
        usageError(flag + " expects a number, got '" + v + "'");
    if (!std::isfinite(d)) usageError(flag + " must be finite, got '" + v + "'");
    return d;
}

long long flagInt(const std::string& flag, const std::string& v) {
    size_t end = 0;
    long long n = 0;
    try {
        n = std::stoll(v, &end);
    } catch (const std::exception&) {
        usageError(flag + " expects an integer, got '" + v + "'");
    }
    while (end < v.size() &&
           std::isspace(static_cast<unsigned char>(v[end])))
        ++end;
    if (end != v.size())
        usageError(flag + " expects an integer, got '" + v + "'");
    return n;
}

unsigned long long flagUint(const std::string& flag, const std::string& v) {
    long long n = flagInt(flag, v);
    if (n < 0) usageError(flag + " must not be negative, got '" + v + "'");
    return static_cast<unsigned long long>(n);
}

// "x0,y0,x1,y1" -> Rect, or a clean usage error. The old --rect loop filled a
// raw `double v[4]` and only assigned what it managed to parse, so
// `--rect 100,100` handed UNINITIALIZED stack garbage to the detector, which
// then walked off the end of the image buffer.
// A numeric flag is only meaningful inside a range, and every one of them used
// to be accepted blindly: --power 5 was clamped somewhere deep in the
// simulator, --max-rails 40 made the solver explode, --ballr 0.5 was silently
// dropped by applyCalibration's `> 1` test so the flag did nothing at all.
// Validate here, where the flag name and the raw text are still known.
std::string num(double d) {
    char b[32];
    std::snprintf(b, sizeof(b), "%g", d);
    return b;
}

double flagRange(const std::string& flag, const std::string& v, double lo,
                 double hi) {
    double d = flagDouble(flag, v);
    if (d < lo || d > hi)
        usageError(flag + " must be in [" + num(lo) + ", " + num(hi) +
                   "], got '" + v + "'");
    return d;
}

int flagRangeInt(const std::string& flag, const std::string& v, long long lo,
                 long long hi) {
    long long n = flagInt(flag, v);
    if (n < lo || n > hi)
        usageError(flag + " must be in [" + std::to_string(lo) + ", " +
                   std::to_string(hi) + "], got '" + v + "'");
    return static_cast<int>(n);
}

Rect flagRect(const std::string& flag, const std::string& v) {
    std::vector<double> nums;
    size_t pos = 0;
    while (pos <= v.size()) {
        size_t comma = v.find(',', pos);
        nums.push_back(flagDouble(
            flag, v.substr(pos, comma == std::string::npos ? std::string::npos
                                                           : comma - pos)));
        if (comma == std::string::npos) break;
        pos = comma + 1;
    }
    if (nums.size() != 4)
        usageError(flag + " expects exactly 4 numbers (x0,y0,x1,y1), got " +
                   std::to_string(nums.size()) + " in '" + v + "'");
    Rect r{nums[0], nums[1], nums[2], nums[3]};
    // An inverted or empty rect is never what the caller meant; the detector
    // would only report a confusing "lies outside the image" for it. Rects
    // inside the image that miss the felt stay the detector's problem (exit 1).
    if (r.w() <= 0 || r.h() <= 0)
        usageError(flag + " must have x1 > x0 and y1 > y0, got '" + v + "'");
    return r;
}

// The calibration overrides apply to EVERY command that runs detection.
// simulate used to build a bare DetectOptions, so --ballr / --tols / --tolv /
// --rect / --no-strip were silently ignored there.
void applyCalibration(DetectOptions& dopt, const Args& a) {
    // parseArgs already rejected out-of-range values, so nothing is silently
    // dropped here any more: the old `a.ballR > 1` test meant --ballr 0.5 was
    // ignored without a word, and a --rect narrower than 10px was discarded.
    if (a.tolS > 0) dopt.feltTolS = a.tolS;  // -1 = absent, keep the default
    if (a.tolV > 0) dopt.feltTolV = a.tolV;
    dopt.stripLines = !a.noStrip;
    if (a.ballR > 0) dopt.forceBallR = a.ballR;  // 0 = auto
    if (g_hasForcedRect) dopt.forceRect = g_feltRectOverride;
}

Args parseArgs(int argc, char** argv) {
    Args a;
    std::vector<std::string> pos;
    for (int i = 1; i < argc; ++i) {
        std::string s = argv[i];
        auto need = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) usageError(std::string("missing value for ") + flag);
            return argv[++i];
        };
        if (s == "--help" || s == "-h") {
            printUsage(stdout);
            std::exit(0);
        } else if (s == "--out") a.out = need(s.c_str());
        else if (s == "--seed")
            a.seed = static_cast<unsigned>(flagUint(s, need(s.c_str())));
        else if (s == "--table") {
            std::string v = need(s.c_str());
            size_t x = v.find('x');
            if (x == std::string::npos)
                usageError("--table expects WxH (e.g. 900x450), got '" + v + "'");
            // Same lower bounds the overlay's ini clamps to (menu_ui.hpp
            // iniClamp): a field smaller than this cannot hold six pockets.
            a.tableW = flagRange("--table W", v.substr(0, x), 200, 1e6);
            a.tableH = flagRange("--table H", v.substr(x + 1), 100, 1e6);
        } else if (s == "--max-rails")
            a.maxRails = flagRangeInt(s, need(s.c_str()), 0, 3);
        else if (s == "--top") a.top = flagRangeInt(s, need(s.c_str()), 1, 50);
        else if (s == "--frames")
            a.frames = flagRangeInt(s, need(s.c_str()), 1, 100000);
        else if (s == "--cloth") {
            a.cloth = need(s.c_str());
            if (a.cloth != "green" && a.cloth != "blue" && a.cloth != "red" &&
                a.cloth != "gray")
                usageError("--cloth expects green|blue|red|gray, got '" +
                           a.cloth + "'");
        }
        else if (s == "--power") a.power = flagRange(s, need(s.c_str()), 0.05, 1.0);
        else if (s == "--random") a.random = true;
        else if (s == "--contact") {
            std::string v = need(s.c_str());
            size_t c = v.find(',');
            if (c == std::string::npos)
                usageError("--contact expects DX,DY in [-1,1] (e.g. 0,-0.6), "
                           "got '" + v + "'");
            a.contactX = flagRange("--contact DX", v.substr(0, c), -1.0, 1.0);
            a.contactY = flagRange("--contact DY", v.substr(c + 1), -1.0, 1.0);
        } else if (s == "--dir") {
            // Range-checked like every other number. -950 (the old "unset"
            // sentinel) is a real angle modulo 360, so a typo aimed the
            // simulation 130 degrees off and printed a confident answer for it.
            a.dirDeg = flagRange(s, need(s.c_str()), -360.0, 360.0);
            a.hasDirDeg = true;
        } else if (s == "--shot")
            a.shotIdx = flagRangeInt(s, need(s.c_str()), 1, 1000);
        else if (s == "--rect" || s == "--felt") {
            g_feltRectOverride = flagRect(s, need(s.c_str()));
            g_hasForcedRect = true;
        }
        else if (s == "--ballr") {
            // 0 keeps the detector's own estimate; anything else is a radius in
            // pixels (a real table fills 300..1900px, so 1..500 is generous).
            std::string v = need(s.c_str());
            double b = flagDouble(s, v);
            if (b != 0 && (b < 1 || b > 500))
                usageError("--ballr must be 0 (auto) or 1..500 px, got '" + v +
                           "'");
            a.ballR = b;
        }
        else if (s == "--tols") a.tolS = flagRange(s, need(s.c_str()), 0.01, 1.0);
        else if (s == "--tolv") a.tolV = flagRange(s, need(s.c_str()), 0.01, 1.0);
        else if (s == "--no-strip") a.noStrip = true;
        else if (s == "--save") a.saveIni = true;
        else if (s == "--window") {
            a.window = need(s.c_str());
            if (a.window.empty()) usageError("--window must not be empty");
        }
        else if (s == "demo" || s == "analyze" || s == "version" ||
                 s == "simulate" || s == "tune" || s == "bench") a.cmd = s;
        else if (s.size() > 1 && s[0] == '-' && s[1] == '-')
            usageError("unknown option '" + s + "'");
        else pos.push_back(s);
    }
    if (!pos.empty()) a.in = pos[0];
    return a;
}

static void drawArrowPng(Image& img, Vec2 a, Vec2 b, Rgb col, int wdt) {
    drawLine(img, a, b, col, wdt);
    double ang = std::atan2(b.y - a.y, b.x - a.x);
    double len = std::max(6.0, wdt * 4.0);
    for (double sg : {-0.42, 0.42}) {
        Vec2 e{b.x - len * std::cos(ang + sg), b.y - len * std::sin(ang + sg)};
        drawLine(img, b, e, col, wdt);
    }
}

std::string labelFor(const Detection& d) {
    if (d.number == 0) return "CUE";
    if (d.number == 8) return "8";
    if (d.number > 0) return std::to_string(d.number);
    return "?";
}

// The full pipeline shared by demo and analyze.
int runPipeline(const Image& img, const TableSpec& table, const std::string& outDir,
                const std::string& baseName, int maxRails, int top,
                const SynthScene* groundTruth, const Args& a) {
    fs::create_directories(outDir);

    DetectOptions dopt;
    applyCalibration(dopt, a);
    DetectResult det;
    try {
        det = detectBalls(img, dopt, table);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "detection failed: %s\n", e.what());
        return 1;
    }

    // Live cue stick + power slider (also reported in the JSON so the
    // angle/power readings are verifiable on any screenshot).
    pool::CueStick stick;
    {
        int cueIdx = -1;
        for (size_t i = 0; i < det.balls.size(); ++i)
            if (det.balls[i].kind == "cue") { cueIdx = static_cast<int>(i); break; }
        if (cueIdx >= 0)
            stick = pool::findCueStick(img, det.balls[cueIdx].px, det.ballRPx,
                                       det.feltRect);
    }
    double powSlider = pool::findPowerSlider(img, det.feltRect, det.ballRPx);

    TableSpec tbl = det.table;  // detected table (pockets snapped to real holes)
    if (det.hasQuad) {
        const auto& q = det.quadPx;
        std::cout << "felt quad px: TL(" << q.tl.x << "," << q.tl.y << ") TR("
                  << q.tr.x << "," << q.tr.y << ") BR(" << q.br.x << ","
                  << q.br.y << ") BL(" << q.bl.x << "," << q.bl.y << ")\n";
    }
    std::cout << "table rect px: (" << det.feltRect.x0 << "," << det.feltRect.y0
              << ")-(" << det.feltRect.x1 << "," << det.feltRect.y1 << ")"
              << "  ballR_px=" << det.ballRPx << "\n";
    std::cout << "cue stick: " << (stick.found ? "found" : "not found");
    if (stick.found)
        std::cout << "  aim_deg=" << std::atan2(stick.dir.y, stick.dir.x) * 180.0 / kPi
                  << "  power=" << stick.power;
    std::cout << "  slider=" << powSlider << "\n";
    std::cout << "detected " << det.balls.size() << " balls:\n";
    for (const auto& d : det.balls) {
        std::printf("  %-5s %-8s num=%2d  logical=(%6.1f,%6.1f)  px=(%5.1f,%5.1f)"
                    "  white=%.2f val=%.2f hue=%.0f\n",
                    d.kind.c_str(), d.color.c_str(), d.number, d.logical.x,
                    d.logical.y, d.px.x, d.px.y, d.whiteRatio, d.val, d.hue);
    }

    // Build the solver ball list from detections.
    std::vector<Ball> balls;
    int cueIdx = -1;
    for (size_t i = 0; i < det.balls.size(); ++i) {
        const auto& d = det.balls[i];
        Ball b;
        b.id = d.number;
        b.kind = d.kind;
        b.color = d.color;
        b.pos = d.logical;
        b.r = tbl.ballR;
        if (d.kind == "cue" && cueIdx < 0) cueIdx = static_cast<int>(i);
        balls.push_back(b);
    }
    if (cueIdx < 0) {
        std::fprintf(stderr, "warning: no cue ball detected; only geometry reports\n");
    }

    Solver solver(tbl, balls, cueIdx, SolverOptions{maxRails, 80.0, 0.98});
    std::vector<Shot> shots = solver.allShots();

    // Full shot recipes for the best shots: recommended power, cue contact
    // point, predicted destinations and Monte-Carlo success probability.
    // --top drives the recipe count too: it used to be hardcoded to 3 while
    // the shot list above respected --top, so `--top 1` still paid for (and
    // printed) three Monte-Carlo recipes.
    std::vector<ShotAdvice> advices =
        adviseShots(tbl, balls, shots, cueIdx, std::max(1, top));

    if (det.balls.empty() && det.feltRect.w() > 0) {
        std::fprintf(stderr,
                     "hint: table found but no balls - if the table aspect is "
                     "not the standard 900x450 logical ratio, pass "
                     "--table WxH (and --ballr N for unusual ball sizes)\n");
    }
    std::cout << "\nshots found: " << shots.size() << " (top " << top << ")\n";
    for (int i = 0; i < static_cast<int>(shots.size()) && i < top; ++i) {
        const Shot& s = shots[i];
        std::string obj = s.objectIdx >= 0 && s.objectIdx < static_cast<int>(balls.size())
                              ? std::to_string(balls[s.objectIdx].id)
                              : "?";
        std::printf("  #%d %-6s obj=%-3s pocket=%d cut=%5.1f deg conf=%.3f",
                    i + 1, s.typeName.c_str(), obj.c_str(), s.pocketIdx + 1,
                    s.cutDeg, s.confidence);
        if (s.typeName == "kick") std::printf("  [hit object, no pocket]\n");
        else std::printf("\n");
    }

    // ----- RECIPE block: what to hit, with what, and where balls go ---------
    std::cout << "\nrecipes (best first):\n";
    for (size_t i = 0; i < advices.size(); ++i) {
        const ShotAdvice& a = advices[i];
        std::printf("  R%zu ball=%-3s pocket=%d pwr=%3.0f%% %-14s pots=%s "
                    "scratch=%s PS=%3.0f%% cueRest=(%.0f,%.0f)\n",
                    i + 1, a.objId >= 0 ? std::to_string(a.objId).c_str() : "-",
                    a.pocketIdx + 1, a.power * 100.0, a.spinLabel.c_str(),
                    a.potsTarget ? "YES" : "no", a.scratch ? "YES!" : "no",
                    a.pSuccess * 100.0, a.cueRest.x, a.cueRest.y);
    }
    if (advices.empty())
        std::printf("  (no executable recipe found)\n");

    // ----- annotated image -------------------------------------------------
    // Rendered exactly like the live overlay: perspective quad mapping,
    // trainer guide lines for every ball, thick best-3, arrows and rings.
    Image ann = img;
    auto toPx = [&](Vec2 logical) {
        if (det.hasQuad)
            return quadLogicalToPx(det.quadPx, logical, tbl.w, tbl.h);
        return Vec2{det.feltRect.x0 + logical.x / tbl.w * det.feltRect.w(),
                    det.feltRect.y0 + logical.y / tbl.h * det.feltRect.h()};
    };
    auto scaleW = [&]() {
        return det.hasQuad
                   ? ((det.quadPx.tr.x - det.quadPx.tl.x) +
                      (det.quadPx.br.x - det.quadPx.bl.x)) / 2
                   : det.feltRect.w();
    };
    const double ballPx = tbl.ballR * scaleW() / tbl.w;
    drawRect(ann, det.feltRect, {90, 190, 90}, 1);
    // Pocket markers (red rings, quad-corrected).
    for (const auto& pk : tbl.pockets) {
        Vec2 p = toPx(pk.pos);
        drawCircle(ann, p, tbl.pocketR * scaleW() / tbl.w, {255, 70, 70}, 2);
    }
    // Balls + labels.
    for (const auto& d : det.balls) {
        drawCircle(ann, d.px, d.rPx + 2, {80, 220, 255}, 2);
        drawTextCentered(ann, d.px + Vec2{0, -d.rPx - 10}, labelFor(d),
                         {80, 220, 255}, 2);
    }
    // Classic trainer guide lines: the best shot for EVERY object ball,
    // thin (direct > bank > kick; shots arrive confidence-sorted).
    {
        auto typeRank = [](const Shot& x) {
            return x.typeName == "direct" ? 0 : (x.typeName == "bank" ? 1 : 2);
        };
        std::map<int, const Shot*> perBall;
        for (const auto& s : shots) {
            auto it = perBall.find(s.objectIdx);
            if (it == perBall.end()) {
                perBall[s.objectIdx] = &s;
                continue;
            }
            if (typeRank(s) < typeRank(*it->second)) it->second = &s;
        }
        const Rgb cueThin{205, 230, 255};
        const Rgb objThin{255, 215, 80};
        const Rgb kickThin{95, 220, 255};
        const Rgb ringDim{150, 180, 210};
        for (const auto& kv : perBall) {
            const Shot& s = *kv.second;
            Rgb cc = s.typeName == "kick" ? kickThin : cueThin;
            for (size_t k = 0; k + 1 < s.cuePath.size(); ++k)
                drawArrowPng(ann, toPx(s.cuePath[k]), toPx(s.cuePath[k + 1]),
                             cc, 1);
            if (s.typeName != "kick")
                drawCircle(ann, toPx(s.ghost), ballPx, ringDim, 1);
            for (size_t k = 0; k + 1 < s.objPath.size(); ++k)
                drawArrowPng(ann, toPx(s.objPath[k]), toPx(s.objPath[k + 1]),
                             objThin, 1);
        }
    }

    // Top shots drawn thick on top, with rank labels.
    int nDraw = std::min<int>(top, static_cast<int>(shots.size()));
    for (int rank = nDraw - 1; rank >= 0; --rank) {
        const Shot& s = shots[rank];
        Rgb col = shotColor(rank);

        // Cue path (dashed) + ghost circle.
        for (size_t k = 0; k + 1 < s.cuePath.size(); ++k)
            drawLine(ann, toPx(s.cuePath[k]), toPx(s.cuePath[k + 1]), col, 2,
                     true, 8);
        if (s.typeName != "kick")
            drawCircle(ann, toPx(s.ghost), ballPx, col, 2);
        // Object path (solid) + bounce markers.
        for (size_t k = 0; k + 1 < s.objPath.size(); ++k)
            drawLine(ann, toPx(s.objPath[k]), toPx(s.objPath[k + 1]), col, 2);
        for (size_t k = 1; k + 1 < s.objPath.size(); ++k) {
            Vec2 p = toPx(s.objPath[k]);
            drawCircle(ann, p, 4, col, 1, true);
        }
        // Pocket ring (red) + dot (yellow).
        if (s.pocketIdx >= 0 && s.pocketIdx < static_cast<int>(tbl.pockets.size())) {
            Vec2 p = toPx(tbl.pockets[s.pocketIdx].pos);
            drawCircle(ann, p, ballPx * 0.85, {255, 70, 70}, 2);
            drawCircle(ann, p, ballPx * 0.3, {255, 255, 0}, 2);
        }
        // Tangent arrow: cue departure after contact (direct shots).
        if (s.typeName == "direct") {
            Vec2 g = toPx(s.ghost);
            Vec2 t = g + s.tangentDir * (ballPx * 2.6);
            drawArrowPng(ann, g, t, {220, 235, 255}, 1);
        }
        // Rank + stats label near the ghost (direct/bank) or near the first
        // bounce (kick), offset downward per rank to avoid collisions.
        Vec2 labelAt;
        if (s.typeName == "kick" && s.cuePath.size() >= 2)
            labelAt = toPx((s.cuePath[0] + s.cuePath[1]) / 2.0);
        else
            labelAt = toPx(s.ghost) + Vec2{0, ballPx + 6};
        char buf[64];
        std::snprintf(buf, sizeof(buf), "#%d %s CUT=%.0f CONF=%.2f",
                      rank + 1, s.typeName.c_str(),
                      static_cast<double>(s.cutDeg), s.confidence);
        drawTextCentered(ann, labelAt + Vec2{0.0, 8.0 + 12.0 * rank}, buf, col, 2);
    }

    // ----- recipe overlay (best advice) --------------------------------------
    // The hacker view: WHERE to strike the cue ball (contact dot), WHAT
    // power and spin to use (HUD text), and WHERE every ball goes (sim
    // paths + rest rings + pot flashes).
    if (!advices.empty() && advices[0].potsTarget && advices[0].objId >= 0) {
        const ShotAdvice& a = advices[0];
        const Shot* src = a.shotIdx >= 0 &&
                          a.shotIdx < static_cast<int>(shots.size())
                              ? &shots[a.shotIdx] : nullptr;
        Vec2 aimDir = src ? (src->ghost - balls[cueIdx].pos).norm()
                          : Vec2{1, 0};
        Vec2 right = aimDir.rot90();
        Vec2 cuePx2 = toPx(balls[cueIdx].pos);
        // Contact point on the cue ball: side english shifts the dot along
        // the perpendicular, follow/draw shifts it along the aim line
        // (top-down view of the cue tip position).
        Vec2 contactPx =
            cuePx2 + right * (a.spinS * ballPx) - aimDir * (a.spinF * ballPx);
        Rgb dotCol = a.spinF < -0.25 ? Rgb{80, 180, 255}
                     : a.spinF > 0.25 ? Rgb{255, 120, 120}
                                      : Rgb{255, 210, 60};
        drawCircle(ann, contactPx, ballPx * 0.3, dotCol, 2, true);
        drawCircle(ann, cuePx2, ballPx + 3, dotCol, 1);

        // Predicted paths from the actual recipe sim (cue = white dashed,
        // object = its shot color solid), rest rings for every ball.
        for (size_t i = 0; i < a.sim.paths.size(); ++i) {
            bool isCue = static_cast<int>(i) == cueIdx;
            bool isObj = src && static_cast<int>(i) == src->objectIdx;
            if (!isCue && !isObj) continue;
            const auto& path = a.sim.paths[i];
            Rgb c = isCue ? Rgb{255, 255, 255} : shotColor(0);
            for (size_t k = 0; k + 1 < path.size(); ++k)
                drawLine(ann, toPx(path[k]), toPx(path[k + 1]), c, 1,
                         isCue, 6);
        }
        for (const auto& fb : a.sim.final) {
            if (!fb.active) continue;
            drawCircle(ann, toPx(fb.pos), ballPx * 0.9, {200, 255, 200}, 1);
        }
        for (const auto& e : a.sim.events) {
            if (e.kind != "pot" || e.other < 0 ||
                e.other >= static_cast<int>(tbl.pockets.size()))
                continue;
            drawCircle(ann, toPx(tbl.pockets[e.other].pos), ballPx * 1.1,
                       {255, 255, 0}, 2);
        }
        // HUD: the recipe in one line near the cue ball, e.g.
        // "PWR 45% DRAW PS 87%". pool/hud.hpp owns the formatting so it is
        // covered by a test (and cannot throw: the old find()/insert() pair
        // raised std::out_of_range as soon as the wording changed).
        const std::string hud = hudLine(a.power, a.pSuccess, a.spinLabel);
        drawTextCentered(ann, cuePx2 + Vec2{0, -ballPx - 12}, hud.c_str(),
                         dotCol, 2);
    }
    std::string annPath = (fs::path(outDir) / (baseName + "_annotated.png")).string();
    if (!saveImage(annPath, ann)) {
        std::fprintf(stderr, "failed to save %s\n", annPath.c_str());
        return 1;
    }

    // ----- result JSON -----------------------------------------------------
    JsonWriter j;
    j.beginObj()
        .kv("tool", "pool-vision-trainer")
        .kv("version", kVersion)
        .beginObj("table")
            .kvNum("w", tbl.w, 1)
            .kvNum("h", tbl.h, 1)
            .kvNum("ballR", tbl.ballR, 1)
            .kvNum("pocketR", tbl.pocketR, 1)
        .endObj()
        .beginObj("detection")
            .kvNum("felt_rect_x0", det.feltRect.x0, 1)
            .kvNum("felt_rect_y0", det.feltRect.y0, 1)
            .kvNum("felt_rect_x1", det.feltRect.x1, 1)
            .kvNum("felt_rect_y1", det.feltRect.y1, 1)
            .kvNum("ball_radius_px", det.ballRPx, 2)
        .endObj()
        .beginObj("cue_stick")
            .kvBool("found", stick.found)
            .kvRaw("dir", jsonVec2(stick.dir.x, stick.dir.y))
            .kvNum("pull_px", stick.pullPx, 1)
            .kvNum("power", stick.power, 3)
        .endObj()
        .kvNum("power_slider", powSlider, 3);
    j.beginArr("balls");
    for (const auto& d : det.balls) {
        j.beginObj()
            .kv("kind", d.kind)
            .kv("color", d.color)
            .kvInt("number", d.number)
            .kvRaw("logical", jsonVec2(d.logical.x, d.logical.y))
            .kvRaw("px", jsonVec2(d.px.x, d.px.y))
            .kvNum("radius_px", d.rPx, 2)
            .kvNum("white_ratio", d.whiteRatio, 3)
            .kvNum("sat", d.sat, 3)
            .kvNum("val", d.val, 3)
            .kvNum("hue", d.hue, 1)
        .endObj();
    }
    j.endArr();
    j.beginArr("shots");
    for (const auto& s : shots) {
        j.beginObj()
            .kv("type", s.typeName)
            .kvInt("object", s.objectIdx >= 0 && s.objectIdx < static_cast<int>(balls.size())
                                 ? balls[s.objectIdx].id : -1)
            .kvInt("pocket", s.pocketIdx + 1)
            .kvNum("cut_deg", s.cutDeg, 1)
            .kvNum("confidence", s.confidence, 3)
            .kvBool("feasible", s.feasible)
            .kvRaw("ghost", jsonVec2(s.ghost.x, s.ghost.y))
            .kvRaw("cue_path", jsonVec2List(s.cuePath))
            .kvRaw("object_path", jsonVec2List(s.objPath))
            .kvRaw("tangent_dir", jsonVec2(s.tangentDir.x, s.tangentDir.y))
        .endObj();
    }
    j.endArr();
    // Shot recipes (best first): executable power + cue contact + outcome.
    j.beginArr("recipes");
    for (const auto& a : advices) {
        j.beginObj()
            .kvInt("shot_index", a.shotIdx)
            .kvInt("ball", a.objId)
            .kvInt("pocket", a.pocketIdx + 1)
            .kv("type", a.typeName)
            .kvNum("power", a.power, 2)
            .kvNum("contact_x", a.spinS, 2)
            .kvNum("contact_y", a.spinF, 2)
            .kv("spin", a.spinLabel)
            .kvBool("pots_ball", a.potsTarget)
            .kvBool("cue_scratch", a.scratch)
            .kvInt("potted_count", a.potted)
            .kvNum("success_probability", a.pSuccess, 3)
            .kvRaw("cue_rest", jsonVec2(a.cueRest.x, a.cueRest.y))
            .kvRaw("ball_rest", jsonVec2(a.objRest.x, a.objRest.y))
        .endObj();
    }
    j.endArr();
    // Ground truth comparison (demo mode).
    if (groundTruth) {
        int matched = 0;
        j.beginObj("ground_truth");
        j.beginArr("balls");
        for (const auto& gb : groundTruth->balls) {
            double best = 1e30;
            const Detection* bd = nullptr;
            for (const auto& d : det.balls) {
                double dist = d.logical.dist(gb.pos);
                if (dist < best) { best = dist; bd = &d; }
            }
            bool ok = bd && best < tbl.ballR * 1.5 && bd->number == gb.number;
            if (ok) ++matched;
            j.beginObj()
                .kvInt("number", gb.number)
                .kv("kind", gb.kind)
                .kvRaw("pos", jsonVec2(gb.pos.x, gb.pos.y))
                .kvBool("detected", ok)
                .kvNum("error_px_logical", bd ? best : -1.0, 2)
            .endObj();
        }
        j.endArr();
        j.kvInt("matched", matched);
        j.kvInt("total", static_cast<long long>(groundTruth->balls.size()));
        j.endObj();
        std::printf("\nground truth: %d/%d balls matched\n", matched,
                    static_cast<int>(groundTruth->balls.size()));
    }
    j.endObj();

    std::string jsonPath = (fs::path(outDir) / (baseName + "_result.json")).string();
    FILE* f = std::fopen(jsonPath.c_str(), "w");
    if (!f) {
        std::fprintf(stderr, "failed to write %s\n", jsonPath.c_str());
        return 1;
    }
    std::fputs(j.str().c_str(), f);
    std::fputs("\n", f);
    std::fclose(f);
    std::printf("wrote %s\n", annPath.c_str());
    std::printf("wrote %s\n", jsonPath.c_str());
    return 0;
}

// Full-shot simulation: detect, aim (in-game guideline / solver shot /
// manual), simulate with power + cue contact point, report and draw
// everything that will happen.
int runSimulate(const Image& img, const TableSpec& tableIn,
                const std::string& outDir, const std::string& baseName,
                const Args& a) {
    fs::create_directories(outDir);
    DetectOptions dopt;
    applyCalibration(dopt, a);  // --ballr/--tols/--tolv/--rect/--no-strip
    DetectResult det;
    try {
        det = detectBalls(img, dopt, tableIn);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "detection failed: %s\n", e.what());
        return 1;
    }
    const TableSpec tbl = det.table;

    std::vector<Ball> balls;
    int cueIdx = -1;
    std::vector<Vec2> otherPx;
    for (size_t i = 0; i < det.balls.size(); ++i) {
        const auto& d = det.balls[i];
        Ball b;
        b.id = d.number;
        b.kind = d.kind;
        b.color = d.color;
        b.pos = d.logical;
        b.r = tbl.ballR;
        if (d.kind == "cue" && cueIdx < 0) cueIdx = static_cast<int>(i);
        balls.push_back(b);
    }
    for (size_t i = 0; i < det.balls.size(); ++i)
        if (static_cast<int>(i) != cueIdx) otherPx.push_back(det.balls[i].px);
    if (cueIdx < 0) {
        std::fprintf(stderr, "no cue ball detected - cannot simulate\n");
        return 1;
    }

    // The player's ACTUAL power, read off the frame: the 8BP power slider
    // (most direct) or the cue stick pull distance. Fixes the evaluated
    // error mode where the sim blasted full power while the player played
    // soft.
    pool::CueStick stick =
        pool::findCueStick(img, det.balls[cueIdx].px, det.ballRPx,
                           det.feltRect);
    double powSlider = pool::findPowerSlider(img, det.feltRect, det.ballRPx);

    // Pixel <-> logical mapping (identical to the detection shrink).
    Rect f = det.feltRect;
    // The 2px shrink keeps the mapping off the felt border, but a --felt rect
    // only a few pixels wide would leave it empty and every f.w()/f.h() below
    // would divide by zero, turning the aim direction (and the whole report)
    // into NaN.
    if (f.w() > 4 && f.h() > 4) {
        f.x0 += 2; f.y0 += 2; f.x1 -= 2; f.y1 -= 2;
    }
    if (!(f.w() > 0) || !(f.h() > 0))
        f = Rect{0, 0, static_cast<double>(img.w), static_cast<double>(img.h)};
    auto toPx = [&](Vec2 l) {
        return Vec2{f.x0 + l.x / tbl.w * f.w(), f.y0 + l.y / tbl.h * f.h()};
    };
    auto toLogicalDir = [&](Vec2 pxDir) {
        Vec2 d{pxDir.x * tbl.w / f.w(), pxDir.y * tbl.h / f.h()};
        return d.len() > 1e-12 ? d.norm() : Vec2{1, 0};
    };

    // Choose the aim direction.
    Vec2 dirL{};
    std::string aimSource;
    int targetId = -1;
    bool haveDir = false;
    if (a.hasDirDeg) {  // range-checked at parse time (-360..360)
        double rad = a.dirDeg * kPi / 180.0;
        dirL = toLogicalDir(Vec2{std::cos(rad), std::sin(rad)});
        aimSource = "manual";
        haveDir = true;
    } else if (estimateAimDirPx(img, det.balls[cueIdx].px, det.ballRPx, otherPx,
                                dirL)) {  // dirL reused as px buffer here
        dirL = toLogicalDir(dirL);
        aimSource = "in-game guideline";
        haveDir = true;
    }
    if (haveDir) {
        // The direction came from the player, not from a solved shot, so the
        // target has to be read off the line itself: minPotPower() with no
        // target returns the lowest power that pots ANY ball, which for a
        // guideline aim reported a power for a ball the player is not shooting
        // at (and pSuccess was then measured on the wrong ball too).
        int rayIdx = firstBallOnRay(balls, balls[cueIdx].pos, dirL, cueIdx);
        if (rayIdx >= 0) {
            targetId = balls[rayIdx].id;
            aimSource += " -> ball " + std::to_string(targetId);
        } else {
            // Say so instead of quoting a power for some other ball: nothing on
            // this line can be potted, so the answer below is the full-power
            // outcome of a miss.
            aimSource += " (no ball directly on this line)";
        }
    }
    if (!haveDir) {
        Solver solver(tbl, balls, cueIdx, SolverOptions{a.maxRails, 80.0, 0.98});
        std::vector<Shot> shots = solver.allShots();
        if (shots.empty()) {
            std::fprintf(stderr, "no aim line visible and no feasible shot found\n");
            return 1;
        }
        size_t idx = static_cast<size_t>(std::max(1, a.shotIdx) - 1);
        if (idx >= shots.size()) idx = 0;
        const Shot& s = shots[idx];
        dirL = (s.ghost - balls[cueIdx].pos).norm();
        targetId = s.objectIdx >= 0 ? balls[s.objectIdx].id : -1;
        aimSource = "solver shot #" + std::to_string(a.shotIdx);
    }

    double spinF = clampd(a.contactY, -1.0, 1.0);  // +Y follow, -Y draw
    double spinS = clampd(a.contactX, -1.0, 1.0);  // X side english

    // Power priority: explicit --power > the player's OWN pull detected in
    // the frame (slider, then cue pull) > minimum that pots > full power.
    double power = a.power;
    bool autoPower = power < 0;
    std::string powerSource = autoPower ? "" : "manual";
    if (autoPower && powSlider > 0.02) {
        power = clampd(powSlider, 0.05, 1.0);
        powerSource = "detected slider";
    } else if (autoPower && stick.found && stick.power > 0.02) {
        power = clampd(stick.power, 0.05, 1.0);
        powerSource = "detected cue pull";
    }
    if (autoPower && powerSource.empty()) {
        power = minPotPower(tbl, balls, dirL, spinF, spinS, targetId);
        if (power < 0) {
            std::printf("no pot possible along this aim even at 100%% power "
                        "- showing the full-power outcome anyway\n");
            power = 1.0;
            powerSource = "full-power fallback";
        } else {
            powerSource = "auto-min-pot";
        }
    }
    power = clampd(power, 0.05, 1.0);

    Vec2 cueVel = dirL * (PhysicsParams{}.maxShotSpeed * power);
    SimResult sim = simulate(tbl, balls, cueVel, spinF, spinS);

    // ----- console report ---------------------------------------------------
    double aimDeg = std::atan2(dirL.y, dirL.x) * 180.0 / kPi;
    std::string contactLbl =
        spinF > 0.25 ? "follow" : (spinF < -0.25 ? "draw" : "stun");
    if (spinS > 0.25) contactLbl += " + right english";
    else if (spinS < -0.25) contactLbl += " + left english";
    std::printf("\n===== SIMULATION =====\n");
    std::printf("aim: %.1f deg (%s) | power: %.2f (%s) | contact: (%.1f,%.1f) %s\n",
                aimDeg, aimSource.c_str(), power, powerSource.c_str(),
                spinS, spinF, contactLbl.c_str());
    if (sim.firstContact >= 0)
        std::printf("first contact: ball %d\n", sim.firstContact);
    else
        std::printf("first contact: none - the aim misses every ball\n");
    if (sim.potted.empty()) {
        std::printf("potted: none\n");
    } else {
        std::printf("potted:");
        for (int id : sim.potted) {
            std::printf(" %d", id);
            for (const auto& e : sim.events)
                if (e.kind == "pot" && e.ball == id)
                    std::printf(" (pocket %d)", e.other + 1);
        }
        std::printf("\n");
    }
    if (sim.cueScratch)
        std::printf("WARNING: cue ball scratches - use draw/stun, softer power "
                    "or another aim\n");
    std::printf("cue rests at logical (%.0f,%.0f) after %.2f s\n",
                sim.final[cueIdx].pos.x, sim.final[cueIdx].pos.y, sim.duration);

    // ----- annotated image --------------------------------------------------
    Image ann = img;
    drawRect(ann, det.feltRect, {90, 190, 90}, 1);
    Vec2 cuePx = det.balls[cueIdx].px;
    Vec2 pd{dirL.x * f.w() / tbl.w, dirL.y * f.h() / tbl.h};
    pd = pd.len() > 1e-12 ? pd.norm() : Vec2{1, 0};
    double rayLen = std::hypot(f.w(), f.h());
    drawLine(ann, cuePx, cuePx + pd * rayLen, {255, 255, 255}, 1, true, 10);
    static const Rgb simPal[6] = {
        {255, 255, 255}, {255, 210, 40}, {60, 200, 255},
        {120, 255, 120}, {255, 120, 80}, {230, 120, 255}};
    for (size_t i = 0; i < sim.paths.size(); ++i) {
        const Rgb col = simPal[i % 6];
        for (size_t k = 0; k + 1 < sim.paths[i].size(); ++k)
            drawLine(ann, toPx(sim.paths[i][k]), toPx(sim.paths[i][k + 1]), col,
                     1, true, 7);
        const auto& fb = sim.final[i];
        if (fb.active)
            drawCircle(ann, toPx(fb.pos), balls[i].r * f.w() / tbl.w, col, 1,
                       true);
    }
    for (const auto& e : sim.events) {
        if (e.kind != "pot" || e.other < 0 ||
            e.other >= static_cast<int>(tbl.pockets.size()))
            continue;
        drawCircle(ann, toPx(tbl.pockets[e.other].pos), 6, {255, 255, 0}, 2);
    }
    std::string annPath =
        (fs::path(outDir) / (baseName + "_sim_annotated.png")).string();
    if (!saveImage(annPath, ann)) {
        std::fprintf(stderr, "failed to save %s\n", annPath.c_str());
        return 1;
    }

    // ----- result JSON ------------------------------------------------------
    std::string pottedStr;
    for (size_t i = 0; i < sim.potted.size(); ++i)
        pottedStr += (i ? "," : "") + std::to_string(sim.potted[i]);
    JsonWriter j;
    j.beginObj()
        .kv("tool", "pool-vision-trainer")
        .kv("version", kVersion)  // analyze had this; simulate did not
        .kv("kind", "simulation")
        .beginObj("aim")
            .kv("source", aimSource)
            .kv("power_source", powerSource)
            .kvNum("deg", aimDeg, 1)
            .kvNum("power", power, 2)
            .kvNum("contact_x", spinS, 2)
            .kvNum("contact_y", spinF, 2)
        .endObj()
        .beginObj("outcome")
            .kvInt("first_contact", sim.firstContact)
            .kv("potted", pottedStr)
            .kvBool("cue_scratch", sim.cueScratch)
            .kvNum("cue_rest_x", sim.final[cueIdx].pos.x, 1)
            .kvNum("cue_rest_y", sim.final[cueIdx].pos.y, 1)
            .kvNum("duration_s", sim.duration, 2)
        .endObj()
        .beginArr("balls_final");
    for (size_t i = 0; i < sim.final.size(); ++i) {
        j.beginObj()
            .kvInt("id", balls[i].id)
            .kvNum("x", sim.final[i].pos.x, 1)
            .kvNum("y", sim.final[i].pos.y, 1)
            .kvBool("active", sim.final[i].active)
        .endObj();
    }
    j.endArr().beginArr("events");
    for (const auto& e : sim.events) {
        j.beginObj()
            .kvNum("t", e.t, 3)
            .kv("kind", e.kind)
            .kvInt("ball", e.ball)
            .kvInt("other", e.other)
            .kvRaw("pos", jsonVec2(e.pos.x, e.pos.y, 1))
        .endObj();
    }
    j.endArr().endObj();
    std::string jsonPath =
        (fs::path(outDir) / (baseName + "_sim_result.json")).string();
    FILE* fj = std::fopen(jsonPath.c_str(), "w");
    if (!fj) {
        std::fprintf(stderr, "failed to write %s\n", jsonPath.c_str());
        return 1;
    }
    std::fputs(j.str().c_str(), fj);
    std::fputs("\n", fj);
    std::fclose(fj);
    std::printf("wrote %s\n", annPath.c_str());
    std::printf("wrote %s\n", jsonPath.c_str());
    return 0;
}

}  // namespace


// Manual calibration ("edit anything"): apply overrides to the detection,
// report everything found and optionally persist them into pool-overlay.ini.
int runTune(const Image& img, const TableSpec& tableIn, const std::string& outDir,
            const std::string& baseName, const Args& a) {
    fs::create_directories(outDir);
    DetectOptions dopt;
    applyCalibration(dopt, a);  // rect validated by flagRect() at parse time
    DetectResult det;
    try {
        det = detectBalls(img, dopt, tableIn);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "detection failed: %s\n", e.what());
        return 1;
    }
    std::vector<Ball> balls;
    int cueIdx = -1;
    for (size_t i = 0; i < det.balls.size(); ++i) {
        const auto& d = det.balls[i];
        Ball b;
        b.id = d.number; b.kind = d.kind; b.color = d.color;
        b.pos = d.logical; b.r = det.table.ballR;
        if (d.kind == "cue" && cueIdx < 0) cueIdx = static_cast<int>(i);
        balls.push_back(b);
    }
    std::printf("rect px: (%.0f,%.0f)-(%.0f,%.0f)  ballR_px=%.1f  balls=%d\n",
                det.feltRect.x0, det.feltRect.y0, det.feltRect.x1, det.feltRect.y1,
                det.ballRPx, static_cast<int>(det.balls.size()));
    for (const auto& d : det.balls)
        std::printf("  %-7s %-12s px=(%.0f,%.0f) white=%.2f\n", d.kind.c_str(),
                    d.color.c_str(), d.px.x, d.px.y, d.whiteRatio);
    int shotCount = 0;
    if (cueIdx >= 0 && balls.size() >= 2) {
        Solver solver(det.table, balls, cueIdx, SolverOptions{a.maxRails, 80.0, 0.98});
        shotCount = static_cast<int>(solver.allShots().size());
    }
    std::printf("shots: %d\n", shotCount);

    // Persist everything the overlay consumes. Rect stored as fractions of
    // the image size so the live overlay can map it onto its own capture.
    if (a.saveIni) {
        double fx0 = det.feltRect.x0 / img.w, fy0 = det.feltRect.y0 / img.h;
        double fx1 = det.feltRect.x1 / img.w, fy1 = det.feltRect.y1 / img.h;
        std::string iniPath = (fs::path(a.out) / "pool-overlay.ini").string();
        FILE* f = std::fopen(iniPath.c_str(), "w");
        if (!f) {
            std::fprintf(stderr, "failed to write %s\n", iniPath.c_str());
            return 1;
        }
        // Written by the overlay's OWN serializer (overlay/menu_ui.hpp is
        // platform-free), so the trainer cannot drift from the format the
        // overlay reads. The hand-rolled fprintf that lived here was already
        // missing `trainer=` and hardcoded `window=` over whatever the user had
        // saved.
        mui::Settings st;
        st.window = a.window;
        st.tableW = a.tableW;
        st.tableH = a.tableH;
        st.rails = a.maxRails;
        st.shots = std::max(1, std::min(5, a.top));  // the overlay draws 1..5
        st.fps = 12;
        st.ballR = a.ballR > 0 ? a.ballR : 0.0;
        st.feltTolS = dopt.feltTolS;
        st.feltTolV = dopt.feltTolV;
        st.stripLines = dopt.stripLines;
        st.manualRect = g_hasForcedRect;
        st.rectX0 = fx0;
        st.rectY0 = fy0;
        st.rectX1 = fx1;
        st.rectY1 = fy1;
        std::fprintf(f,
                     "# pool-overlay.ini - generated by: pool-trainer tune %s "
                     "--save\n",
                     baseName.c_str());
        const std::string body = mui::iniWrite(st);
        if (std::fwrite(body.data(), 1, body.size(), f) != body.size()) {
            std::fclose(f);
            std::fprintf(stderr, "failed to write %s\n", iniPath.c_str());
            return 1;
        }
        if (std::fclose(f) != 0) {
            std::fprintf(stderr, "failed to flush %s\n", iniPath.c_str());
            return 1;
        }
        std::printf("wrote %s\n", iniPath.c_str());
        // The overlay reads pool-overlay.ini from its own directory; it has no
        // --config flag, so the old hint promised an option that did not exist.
        std::printf("copy it next to pool-overlay.exe\n");
    }
    return 0;
}

// ---- bench: video-responsiveness probe ------------------------------------
// Feeds the detection pipeline a video-like stream - a synthetic 60 fps clip
// (balls in motion, cushion/ball impacts, per-frame sensor noise) or repeated
// passes over a real capture - and reports what a live overlay feels like:
// per-frame latency percentiles, throughput against the 60/30 fps budgets,
// on-demand advice latency and cue-position jitter. Rendering stays OUTSIDE
// the timers: the numbers measure the work a live overlay pays for each
// captured frame, which is the responsiveness a player actually feels.
int runBench(const Args& a) {
    using Clock = std::chrono::steady_clock;
    auto toMs = [](Clock::duration d) {
        return std::chrono::duration<double, std::milli>(d).count();
    };
    Rgb cloth{34, 138, 84};
    if (a.cloth == "blue") cloth = Rgb{23, 62, 132};
    else if (a.cloth == "red") cloth = Rgb{122, 28, 34};
    else if (a.cloth == "gray") cloth = Rgb{72, 76, 82};

    std::vector<double> detMs, advMs;
    std::vector<Vec2> cueTrack;
    size_t failed = 0;
    int W = 0, H = 0;
    std::string mode;

    auto measureAdvice = [&](const Image& img) {
        const auto t0 = Clock::now();
        try {
            DetectResult d = detectBalls(img);
            std::vector<Ball> balls;
            int cueIdx = -1;
            for (size_t i = 0; i < d.balls.size(); ++i) {
                Ball b;
                b.id = d.balls[i].number;
                b.kind = d.balls[i].kind;
                b.color = d.balls[i].color;
                b.pos = d.balls[i].logical;
                b.r = d.table.ballR;
                if (d.balls[i].kind == "cue" && cueIdx < 0)
                    cueIdx = static_cast<int>(i);
                balls.push_back(b);
            }
            Solver solver(d.table, balls, cueIdx,
                          SolverOptions{a.maxRails, 80.0, 0.98});
            std::vector<Shot> shots = solver.allShots();
            adviseShots(d.table, balls, shots, cueIdx, std::max(1, a.top));
            advMs.push_back(toMs(Clock::now() - t0));
        } catch (const std::exception&) {
            // Geometry-only frame (no cue ball): advice is not applicable.
        }
    };
    auto oneDetect = [&](const Image& img) {
        const auto t0 = Clock::now();
        try {
            DetectResult d = detectBalls(img);
            for (const auto& b : d.balls)
                if (b.kind == "cue") { cueTrack.push_back(b.px); break; }
        } catch (const std::exception&) {
            ++failed;
        }
        detMs.push_back(toMs(Clock::now() - t0));
    };

    if (!a.in.empty()) {
        Image img;
        try {
            img = loadImage(a.in);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 1;
        }
        W = img.w;
        H = img.h;
        mode = "image loop: " + a.in;
        for (int f = 0; f < a.frames; ++f) oneDetect(img);
        measureAdvice(img);
    } else {
        mode = "synth 60 fps clip, seed " + std::to_string(a.seed) +
               ", cloth " + a.cloth;
        const SynthScene base = randomScene(a.seed);
        const TableSpec tbl = base.table;
        struct KB {
            Vec2 p, v;
            bool alive = true;
        };
        std::vector<KB> kb;
        {
            Vec2 cen{0, 0}, aim{1, 0};
            int n = 0;
            for (const auto& b : base.balls)
                if (b.number != 0) { cen = cen + b.pos; ++n; }
            if (n > 0) {
                cen = Vec2{cen.x / n, cen.y / n};
                for (const auto& b : base.balls)
                    if (b.number == 0) aim = cen - b.pos;
            }
            const double len = std::hypot(aim.x, aim.y);
            if (len > 1e-9) aim = Vec2{aim.x / len, aim.y / len};
            for (const auto& b : base.balls) {
                KB k;
                k.p = b.pos;
                if (b.number == 0) k.v = Vec2{aim.x * 700.0, aim.y * 700.0};
                kb.push_back(k);
            }
        }
        const double dt = 1.0 / 60.0;
        const double r = tbl.ballR;
        const PhysicsParams pp;
        for (int f = 0; f < a.frames; ++f) {
            if (f > 0) {
                // Integrate one 60 fps step: rolling friction, cushion
                // bounces, pocket capture and equal-mass ball impacts.
                for (auto& k : kb) {
                    if (!k.alive) continue;
                    const double sp = std::hypot(k.v.x, k.v.y);
                    if (sp > 0) {
                        double ns = std::max(0.0, sp - pp.frictionDecel * dt);
                        if (ns < pp.stopSpeed) ns = 0;
                        k.v = Vec2{k.v.x * ns / sp, k.v.y * ns / sp};
                        k.p = k.p + Vec2{k.v.x * dt, k.v.y * dt};
                    }
                    if (k.p.x < r && k.v.x < 0) {
                        k.p.x = r;
                        k.v.x *= -pp.restitutionCushion;
                    }
                    if (k.p.x > tbl.w - r && k.v.x > 0) {
                        k.p.x = tbl.w - r;
                        k.v.x *= -pp.restitutionCushion;
                    }
                    if (k.p.y < r && k.v.y < 0) {
                        k.p.y = r;
                        k.v.y *= -pp.restitutionCushion;
                    }
                    if (k.p.y > tbl.h - r && k.v.y > 0) {
                        k.p.y = tbl.h - r;
                        k.v.y *= -pp.restitutionCushion;
                    }
                    for (const auto& pk : tbl.pockets)
                        if (std::hypot(k.p.x - pk.pos.x, k.p.y - pk.pos.y) <
                            pp.pocketCapture) {
                            k.alive = false;
                            k.v = Vec2{0, 0};
                        }
                }
                for (size_t i = 0; i < kb.size(); ++i)
                    for (size_t j = i + 1; j < kb.size(); ++j) {
                        KB& A = kb[i];
                        KB& B = kb[j];
                        if (!A.alive || !B.alive) continue;
                        const Vec2 d = B.p - A.p;
                        const double dist = std::hypot(d.x, d.y);
                        if (dist <= 1e-9 || dist >= 2 * r) continue;
                        const Vec2 n{d.x / dist, d.y / dist};
                        const double rel =
                            (A.v.x - B.v.x) * n.x + (A.v.y - B.v.y) * n.y;
                        if (rel <= 0) continue;
                        const double imp = (1.0 + pp.restitutionBall) * 0.5 * rel;
                        A.v = A.v - Vec2{n.x * imp, n.y * imp};
                        B.v = B.v + Vec2{n.x * imp, n.y * imp};
                        const double push = (2 * r - dist) * 0.5;
                        A.p = A.p - Vec2{n.x * push, n.y * push};
                        B.p = B.p + Vec2{n.x * push, n.y * push};
                    }
            }
            SynthScene sc = base;
            sc.balls.clear();
            for (size_t i = 0; i < base.balls.size(); ++i) {
                if (!kb[i].alive) continue;
                SceneBall sb = base.balls[i];
                sb.pos = kb[i].p;
                sc.balls.push_back(sb);
            }
            const Image img =
                renderSynth(sc, 1000u + static_cast<unsigned>(f), cloth);
            W = img.w;
            H = img.h;
            oneDetect(img);
            if (f % 30 == 0) measureAdvice(img);
        }
    }

    if (detMs.empty()) {
        std::fprintf(stderr, "bench: no frames measured\n");
        return 1;
    }
    std::vector<double> srt = detMs;
    std::sort(srt.begin(), srt.end());
    auto pct = [&](double q) {
        return srt[static_cast<size_t>(q * static_cast<double>(srt.size() - 1))];
    };
    double sum = 0;
    for (double v : detMs) sum += v;
    const double mean = sum / static_cast<double>(detMs.size());
    std::printf("bench: %zu frames %dx%d - %s\n", detMs.size(), W, H,
                mode.c_str());
    std::printf("detect ms: min %.2f  mean %.2f  med %.2f  p95 %.2f  p99 %.2f"
                "  max %.2f\n",
                srt.front(), mean, pct(0.50), pct(0.95), pct(0.99), srt.back());
    std::printf("throughput: %.0f fps single-thread; 60 fps budget (16.7 ms)"
                " used %.0f%%; 30 fps budget (33.3 ms) used %.0f%%\n",
                mean > 0 ? 1000.0 / mean : 0.0, mean / 16.667 * 100.0,
                mean / 33.333 * 100.0);
    if (!advMs.empty()) {
        double as = 0, amx = 0;
        for (double v : advMs) {
            as += v;
            amx = std::max(amx, v);
        }
        std::printf("advice (solver + monte-carlo, top %d): mean %.2f ms  "
                    "max %.2f ms  over %zu calls\n",
                    std::max(1, a.top), as / static_cast<double>(advMs.size()),
                    amx, advMs.size());
        }
    if (cueTrack.size() > 4) {
        const size_t span = std::min<size_t>(60, cueTrack.size() / 4);
        const size_t from = cueTrack.size() - span;
        double js = 0;
        size_t jn = 0;
        for (size_t i = from + 1; i < cueTrack.size(); ++i) {
            js += std::hypot(cueTrack[i].x - cueTrack[i - 1].x,
                             cueTrack[i].y - cueTrack[i - 1].y);
            ++jn;
        }
        if (jn > 0)
            std::printf("cue jitter (last %zu frames): mean %.2f px/frame\n",
                        jn, js / static_cast<double>(jn));
    }
    std::printf("failed frames: %zu\n", failed);
    return failed < detMs.size() ? 0 : 1;
}

int runMain(int argc, char** argv) {
    Args a = parseArgs(argc, argv);

    if (a.cmd == "version") {
        std::printf("pool-vision-trainer %s\n", kVersion);
        return 0;
    }

    if (a.cmd == "demo") {
        // The curated scene is the demo; --random renders a different layout
        // per seed, which is what tests/fixtures/regenerate.sh uses to give the
        // detection fixtures something varied to look at.
        SynthScene scene = a.random ? randomScene(a.seed) : demoScene();
        Image img = renderSynth(scene, a.seed);
        std::string tablePath = (fs::path(a.out) / "table.png").string();
        fs::create_directories(a.out);
        if (!saveImage(tablePath, img)) {
            std::fprintf(stderr, "failed to save %s\n", tablePath.c_str());
            return 1;
        }
        std::printf("wrote %s\n", tablePath.c_str());
        // The rendered image IS this scene, so its table is the ground truth.
        const TableSpec& table = scene.table;
        return runPipeline(img, table, a.out, "table", a.maxRails, a.top, &scene,
                           a);
    }

    if (a.cmd == "analyze") {
        if (a.in.empty()) {
            std::fprintf(stderr, "usage: pool-trainer analyze <image> [options]\n");
            return 2;
        }
        Image img;
        try {
            img = loadImage(a.in);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 1;
        }
        // TableSpec::make moves the six pockets with the field: resizing w/h
        // alone left every pocket at its 900x450 position, so --table 1000x500
        // solved shots into pockets that were no longer on the table.
        TableSpec table = TableSpec::make(a.tableW, a.tableH);
        fs::path p(a.in);
        std::string base = p.stem().string();
        return runPipeline(img, table, a.out, base, a.maxRails, a.top, nullptr,
                           a);
    }

    if (a.cmd == "simulate") {
        if (a.in.empty()) {
            std::fprintf(stderr, "usage: pool-trainer simulate <image> [options]\n");
            return 2;
        }
        Image img;
        try {
            img = loadImage(a.in);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 1;
        }
        // TableSpec::make moves the six pockets with the field: resizing w/h
        // alone left every pocket at its 900x450 position, so --table 1000x500
        // solved shots into pockets that were no longer on the table.
        TableSpec table = TableSpec::make(a.tableW, a.tableH);
        fs::path p(a.in);
        std::string base = p.stem().string();
        return runSimulate(img, table, a.out, base, a);
    }

    if (a.cmd == "tune") {
        if (a.in.empty()) {
            std::fprintf(stderr, "usage: pool-trainer tune <image> [options]\n");
            return 2;
        }
        Image img;
        try {
            img = loadImage(a.in);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "%s\n", e.what());
            return 1;
        }
        // TableSpec::make moves the six pockets with the field: resizing w/h
        // alone left every pocket at its 900x450 position, so --table 1000x500
        // solved shots into pockets that were no longer on the table.
        TableSpec table = TableSpec::make(a.tableW, a.tableH);
        fs::path p(a.in);
        std::string base = p.stem().string();
        return runTune(img, table, a.out, base, a);
    }

    if (a.cmd == "bench") return runBench(a);

    // No command, or an unknown one: print the usage. Running with no
    // arguments used to exit 0 having done nothing at all.
    printUsage(a.cmd.empty() && a.in.empty() ? stdout : stderr);
    return a.cmd.empty() ? (a.in.empty() ? 0 : 2) : 2;
}

#ifndef PV_NO_MAIN
// Compiled out for tests/test_main.cpp, which links this translation unit and
// calls runMain() directly.
int main(int argc, char** argv) {
    // Last line of defence: a std::filesystem error, a bad_alloc or an
    // exception from a helper that validates its input must produce a message
    // and a non-zero exit code, not std::terminate (SIGABRT, exit 134).
    try {
        return runMain(argc, argv);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    } catch (...) {
        std::fprintf(stderr, "error: unknown exception\n");
        return 1;
    }
}
#endif  // PV_NO_MAIN
