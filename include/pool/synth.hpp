// synth.hpp — synthetic pool table generator. Produces realistic top-down
// table images (felt with noise, wood border, pockets, solid/stripe balls)
// plus ground-truth scene data, used for the demo pipeline and CI tests.
#pragma once
#include "pool/geom.hpp"
#include "pool/render.hpp"
#include "pool/vision.hpp"
#include <string>
#include <vector>

namespace pool {

struct SceneBall {
    int number = 0;        // 0 = cue, 1..15, 8 = black
    std::string kind;      // cue | solid | stripe | black
    std::string color;
    Vec2 pos;
};

struct SynthScene {
    TableSpec table;
    std::vector<SceneBall> balls;
};

// Curated layout: a clean direct shot (cue -> red 3 -> bottom-right pocket)
// plus bank/kick opportunities for the other balls.
SynthScene demoScene();

// Random layout with rejection sampling (no overlaps, inside the field).
SynthScene randomScene(unsigned seed);

// Render the scene into an image (image is table + margin for the wood).
// `felt` selects the cloth colour so tests can cover every table style the
// detector claims to handle: classic green, 8-Ball-Pool blue, tournament
// red/maroon and broadcast gray. Balls whose own hue sits inside the felt's
// hue are camouflaged by construction (a green 6 on green cloth) and are
// excluded from recovery metrics by the callers.
Image renderSynth(const SynthScene& scene, unsigned noiseSeed = 42,
                  Rgb felt = Rgb{34, 138, 84});

// RGB values used for each ball family (also documents the classifier's
// color expectations).
Rgb ballColorRGB(const std::string& color);

}  // namespace pool
