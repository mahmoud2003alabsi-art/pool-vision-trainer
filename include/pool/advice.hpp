// advice.hpp — the full shot recipe ("hacker mode"): turn a solved Shot
// into an executable recipe — recommended power, recommended cue contact
// point (stun / draw / follow / english) and the predicted outcome of
// playing that recipe, computed with the real physics simulation plus the
// Monte-Carlo success probability from accuracy.hpp.
//
// The advisor tries a fixed set of spin presets and, for each, the lowest
// power that pots the intended object ball (plus small speed margins for
// execution noise). Among the candidates that pot it prefers, in order:
//   1. pots the target AND no scratch,
//   2. pots the target (scratch tolerated),
//   3. lower power,
//   4. less spin (stun first).
// This is what makes the advice "hacker-grade": when a stun follow-through
// would scratch into a pocket, the advisor automatically switches to draw.
// Pure math on top of solver.hpp + physics.hpp + accuracy.hpp; deterministic.
#pragma once
#include "pool/accuracy.hpp"
#include "pool/physics.hpp"
#include "pool/solver.hpp"
#include <string>
#include <utility>
#include <vector>

namespace pool {

struct ShotAdvice {
    // the source shot (index into the solver's shot list it was built from)
    int shotIdx = -1;
    int objId = -1;        // object ball id the recipe pots
    int pocketIdx = -1;    // target pocket (kick: -1)
    std::string typeName;  // "direct" | "bank" | "kick"

    // the recipe
    double power = 0;      // 0..1 recommended pull
    double spinF = 0;      // +follow / -draw, ball-radius units
    double spinS = 0;      // +right / -left english, ball-radius units
    std::string spinLabel; // "stun" | "draw" | "follow" [+ english]

    // predicted outcome (from the physics sim of exactly this recipe)
    bool potsTarget = false;
    bool scratch = false;
    int potted = 0;              // total balls potted
    Vec2 cueRest{0, 0};
    Vec2 objRest{0, 0};
    double pSuccess = 0;         // Monte-Carlo under execution noise [0..1]
    SimResult sim;               // full outcome for drawing paths
};

// "stun" | "draw" | "follow" (+ " + left/right english")
std::string spinLabel(double spinF, double spinS);

// The (spinF, spinS) cue-contact presets the advisor searches, in preference
// order: the first three are the core presets (stun, left english, right
// english); the rest are draw/follow escapes that are only tried while no
// scratch-free pot has been found. Exposed so the search space is inspectable
// and unit-testable. Every entry MUST be distinct: the simulation is
// deterministic, so a duplicate re-buys an identical answer at full cost.
std::vector<std::pair<double, double>> spinPresets();

// Build the best recipe for one solved shot. Returns power == 0 when no
// preset can pot the target (the Monte-Carlo is then skipped: it is the most
// expensive part of this call and the result would be discarded). `phys`
// feeds both the recipe search and the success probability, so advice follows
// a tuned physics model instead of the defaults.
ShotAdvice adviseShot(const TableSpec& table, const std::vector<Ball>& balls,
                      const Shot& shot, int cueIdx, int shotIdx = -1,
                      const PhysicsParams& phys = PhysicsParams());

// Advise the first `maxShots` feasible shots and return them sorted best
// first: success tier (scratch-free pot, pot, miss), then Monte-Carlo
// probability in 2% buckets, then more balls potted, then solver confidence
// (shots arrive best-confidence first, so their index is the tie-break).
// Infeasible shots and shots with no executable recipe (power == 0) are
// skipped.
std::vector<ShotAdvice> adviseShots(const TableSpec& table,
                                    const std::vector<Ball>& balls,
                                    const std::vector<Shot>& shots, int cueIdx,
                                    int maxShots = 3,
                                    const PhysicsParams& phys = PhysicsParams());

}  // namespace pool
