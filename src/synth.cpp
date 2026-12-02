// synth.cpp — synthetic table renderer.
#include "pool/synth.hpp"
#include "pool/render.hpp"
#include <algorithm>
#include <cmath>
#include <random>

namespace pool {

Rgb ballColorRGB(const std::string& color) {
    if (color == "yellow") return {244, 205, 10};
    if (color == "blue") return {22, 68, 198};
    if (color == "red") return {208, 30, 36};
    if (color == "purple") return {112, 40, 170};
    if (color == "orange") return {235, 118, 20};
    if (color == "green") return {22, 140, 60};
    if (color == "maroon") return {100, 16, 24};  // dark red family, V < 0.45
    if (color == "black") return {16, 16, 19};
    return {245, 248, 250};  // white / cue
}

SynthScene demoScene() {
    SynthScene s;
    s.table = TableSpec::standard();  // 900 x 450, R = 12
    s.balls = {
        {0, "cue", "white", {380, 120}},
        {1, "solid", "yellow", {420, 330}},
        {3, "solid", "red", {520, 180}},
        {8, "black", "black", {700, 380}},
        {9, "stripe", "yellow", {300, 120}},
        {12, "stripe", "purple", {620, 350}},
    };
    return s;
}

SynthScene randomScene(unsigned seed) {
    std::mt19937 rng(seed);
    SynthScene s;
    s.table = TableSpec::standard();
    const double R = s.table.ballR;
    // Ball number -> color: 1..7 solids and 9..15 stripes share the palette.
    const char* colors[7] = {"yellow", "blue", "red", "purple",
                             "orange", "green", "maroon"};

    auto rnd = [&](double lo, double hi) {
        return std::uniform_real_distribution<double>(lo, hi)(rng);
    };

    // Free spot at least `gap` from every ball already placed, inside the
    // object-ball region. Random rejection first, then a deterministic grid
    // walk: the old version could exhaust its tries and SILENTLY DROP a ball
    // — worst case the whole scene came back without the 8-ball and with
    // black.pos left at the origin.
    const double x0 = s.table.w * 0.30, x1 = s.table.w - 3 * R;
    const double y0 = 3 * R, y1 = s.table.h - 3 * R;
    auto farEnough = [&](const Vec2& p, double gap) {
        for (const auto& b : s.balls)
            if (p.dist(b.pos) < gap) return false;
        return true;
    };
    auto place = [&](double gap) {
        for (int tries = 0; tries < 400; ++tries) {
            Vec2 p{rnd(x0, x1), rnd(y0, y1)};
            if (farEnough(p, gap)) return p;
        }
        for (int gy = 1; gy <= 6; ++gy)
            for (int gx = 1; gx <= 9; ++gx) {
                Vec2 p{x0 + (x1 - x0) * gx / 10.0, y0 + (y1 - y0) * gy / 7.0};
                if (farEnough(p, gap)) return p;
            }
        return Vec2{(x0 + x1) * 0.5, (y0 + y1) * 0.5};
    };

    // Cue in the left half, object balls scattered on the right.
    SceneBall cue;
    cue.number = 0; cue.kind = "cue"; cue.color = "white";
    cue.pos = {rnd(3 * R, s.table.w * 0.45), rnd(3 * R, s.table.h - 3 * R)};
    s.balls.push_back(cue);

    // Numbers are dealt WITHOUT replacement. The old per-ball random index
    // could place two balls with the same number, which makes the demo's
    // ground-truth match ambiguous and breaks the "id identifies the ball"
    // contract the solver, the physics sim and the advice layer all rely on.
    std::vector<int> deck;
    for (int i = 1; i <= 7; ++i) deck.push_back(i);
    for (int i = 9; i <= 15; ++i) deck.push_back(i);
    // mt19937 on purpose: this is scene layout variety for the detection
    // fixtures, not a secret. Nothing here needs cryptographic randomness (a
    // static-analysis review point, answered once instead of per call site).
    std::shuffle(deck.begin(), deck.end(), rng);

    int n = 4 + static_cast<int>(rng() % 4);  // 4..7 object balls
    for (int i = 0; i < n && i < static_cast<int>(deck.size()); ++i) {
        const int num = deck[static_cast<size_t>(i)];
        SceneBall nb;
        nb.number = num;
        nb.kind = num <= 7 ? "solid" : "stripe";
        nb.color = colors[num <= 7 ? num - 1 : num - 9];
        nb.pos = place(2.6 * R);
        s.balls.push_back(nb);
    }

    // The black ball is ALWAYS present.
    SceneBall black;
    black.number = 8; black.kind = "black"; black.color = "black";
    black.pos = place(2.6 * R);
    s.balls.push_back(black);
    return s;
}

Image renderSynth(const SynthScene& scene, unsigned noiseSeed, Rgb felt) {
    const TableSpec& t = scene.table;
    const int margin = 18;  // wood frame thickness in px
    Image img;
    img.w = static_cast<int>(t.w) + 2 * margin;
    img.h = static_cast<int>(t.h) + 2 * margin;
    img.px.assign(static_cast<size_t>(img.w) * img.h * 3, 0);

    std::mt19937 noiseRng(noiseSeed);

    // Wood border.
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x)
            img.set(x, y, 84, 52, 24);

    // Felt with per-pixel noise (keeps the classifier honest).
    const unsigned char fr = felt.r, fg = felt.g, fb = felt.b;
    for (int y = margin; y < img.h - margin; ++y) {
        for (int x = margin; x < img.w - margin; ++x) {
            int nz = static_cast<int>(noiseRng() % 13) - 6;
            auto cl = [&](int v) {
                return static_cast<unsigned char>(std::max(0, std::min(255, v)));
            };
            img.set(x, y, cl(fr + nz), cl(fg + nz), cl(fb + nz));
        }
    }

    // Logical -> pixel mapping (felt origin at margin).
    auto toPx = [&](Vec2 p) { return Vec2{p.x + margin, p.y + margin}; };

    // Pockets: dark circles slightly recessed into the felt.
    Rgb pocketCol{14, 14, 17};
    for (const auto& pk : t.pockets) {
        Vec2 c = toPx(pk.pos);
        // Corner pockets sit on the corner; nudge them a touch inward for
        // realism. Side pockets sit on the edge lines.
        drawCircle(img, c, t.pocketR, pocketCol, 1, true);
    }

    // Balls.
    const double R = t.ballR;
    for (const auto& b : scene.balls) {
        Vec2 c = toPx(b.pos);
        // Shadow (dark felt tone — the detector treats it as felt), derived
        // from the cloth colour so it stays "felt" on every table style.
        drawCircle(img, c + Vec2{3, 4}, R * 1.02,
                   Rgb{static_cast<unsigned char>(fr * 70 / 100),
                       static_cast<unsigned char>(fg * 70 / 100),
                       static_cast<unsigned char>(fb * 70 / 100)},
                   1, true);

        Rgb col = ballColorRGB(b.color);
        if (b.kind == "stripe") {
            // White disc with a horizontal color band (keeps the white
            // fraction comfortably above the classifier's stripe threshold).
            drawCircle(img, c, R, {244, 246, 248}, 1, true);
            double bandH = R * 0.80;
            for (int y = static_cast<int>(c.y - bandH);
                 y <= static_cast<int>(c.y + bandH); ++y) {
                for (int x = static_cast<int>(c.x - R); x <= static_cast<int>(c.x + R); ++x) {
                    double dx = x - c.x, dy = y - c.y;
                    if (dx * dx + dy * dy <= R * R && std::fabs(dy) <= bandH / 2)
                        img.set(x, y, col.r, col.g, col.b);
                }
            }
        } else {
            drawCircle(img, c, R, col, 1, true);
        }
        // Small white number disc on solid balls (like a printed number spot).
        if (b.kind == "solid")
            drawCircle(img, c, R * 0.30, {244, 246, 248}, 1, true);
        // Specular highlight.
        drawCircle(img, c - Vec2{R * 0.35, R * 0.35}, R * 0.16, {250, 252, 254},
                   1, true);
    }
    return img;
}

}  // namespace pool
