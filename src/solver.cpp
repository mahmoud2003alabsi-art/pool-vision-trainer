// solver.cpp — ghost ball, mirror folding (bank/kick), obstruction, scoring.
#include "pool/solver.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace pool {
namespace {

bool idxOk(int i, size_t n) { return i >= 0 && i < static_cast<int>(n); }

bool railsOk(const std::vector<int>& rails) {
    for (int r : rails)
        if (r < 0 || r > 3) return false;
    return true;
}

}  // namespace

Solver::Solver(const TableSpec& table, const std::vector<Ball>& balls, int cueIdx,
               const SolverOptions& opt)
    : t_(table), balls_(balls), cueIdx_(cueIdx), opt_(opt) {}

void Solver::railLine(const TableSpec& t, int rail, Vec2& lp, Vec2& ld) {
    switch (rail) {
        case 0: lp = {0, 0}; ld = {1, 0}; break;       // top
        case 1: lp = {t.w, 0}; ld = {0, 1}; break;     // right
        case 2: lp = {0, t.h}; ld = {1, 0}; break;     // bottom
        default: lp = {0, 0}; ld = {0, 1}; break;      // left
    }
}

std::vector<Vec2> Solver::foldImages(const Vec2& P,
                                     const std::vector<int>& rails) const {
    // Fold from the LAST rail backwards: image across rails[N-1], then that
    // image across rails[N-2], ... The final image is reached by aiming
    // straight through the first rail.
    std::vector<Vec2> imgs{P};
    for (auto it = rails.rbegin(); it != rails.rend(); ++it) {
        Vec2 lp, ld;
        railLine(t_, *it, lp, ld);
        imgs.push_back(reflectPoint(imgs.back(), lp, ld));
    }
    return imgs;  // imgs[0] = real point, imgs[N] = fully folded
}

bool Solver::unfoldPath(const Vec2& from, const std::vector<Vec2>& imgs,
                        const std::vector<int>& rails, std::vector<Vec2>& pts,
                        std::string& err) const {
    Vec2 cur = from;
    int targetIdx = static_cast<int>(imgs.size()) - 1;  // most folded image
    for (int rail : rails) {
        Vec2 lp, ld, hit;
        railLine(t_, rail, lp, ld);
        if (!segLineHit(cur, imgs[targetIdx], lp, ld, hit)) {
            err = "no crossing with rail";
            return false;
        }
        if (!bounceOk(hit, rail)) {
            err = "bounce outside rail or at pocket mouth";
            return false;
        }
        pts.push_back(hit);
        cur = hit;
        --targetIdx;
    }
    return true;
}

bool Solver::pathClear(const Vec2& a, const Vec2& b, int ignoreA,
                       int ignoreB) const {
    // Contact happens at the SUM of the two radii. The old code used the table's
    // ball radius for both, so any ball carrying its own radius (a per-detection
    // estimate, or a game that renders the cue ball larger) was tested with the
    // wrong clearance - and a path that really was blocked read as clear.
    const bool moverOk =
        ignoreA >= 0 && ignoreA < static_cast<int>(balls_.size());
    const double moverR = moverOk && balls_[ignoreA].r > 0 ? balls_[ignoreA].r
                                                           : t_.ballR;
    for (int i = 0; i < static_cast<int>(balls_.size()); ++i) {
        if (i == ignoreA || i == ignoreB || i == cueIdx_) continue;
        const double r = balls_[i].r > 0 ? balls_[i].r : t_.ballR;
        if (segHitsCircle(a, b, balls_[i].pos,
                          opt_.clearance * (moverR + r)))
            return false;
    }
    return true;
}

bool Solver::bounceOk(const Vec2& p, int rail) const {
    // Extent check: point must sit on the rail segment.
    if (rail == 0 || rail == 2) {
        if (p.x < 0 || p.x > t_.w) return false;
    } else {
        if (p.y < 0 || p.y > t_.h) return false;
    }
    // Pocket-mouth check: too close to any pocket center means the ball
    // would fall in (or the geometry is degenerate).
    for (const auto& pk : t_.pockets) {
        if (p.dist(pk.pos) < t_.pocketR + t_.ballR) return false;
    }
    return true;
}

bool Solver::inField(const Vec2& p) const {
    return p.x >= 0 && p.x <= t_.w && p.y >= 0 && p.y <= t_.h;
}

// --------------------------------------------------------------------------
// DIRECT: cue -> ghost -> object falls straight toward the pocket.
Shot Solver::solveDirect(int objIdx, int pocketIdx) const {
    Shot s;
    s.type = Shot::Type::Direct;
    s.typeName = "direct";
    s.objectIdx = objIdx;
    s.pocketIdx = pocketIdx;
    if (cueIdx_ < 0) { s.feasible = false; s.note = "no cue ball"; return s; }
    // Public entry points: indices come from detectors and callers, so they
    // are validated before anything is subscripted (an out-of-range objIdx
    // used to read off the end of the ball list).
    if (!idxOk(cueIdx_, balls_.size())) { s.feasible = false; s.note = "bad cue index"; return s; }
    if (!idxOk(objIdx, balls_.size())) { s.feasible = false; s.note = "bad object index"; return s; }
    if (objIdx == cueIdx_) { s.feasible = false; s.note = "object is the cue ball"; return s; }
    if (!idxOk(pocketIdx, t_.pockets.size())) { s.feasible = false; s.note = "bad pocket index"; return s; }

    const Vec2 C = balls_[cueIdx_].pos;
    const Vec2 T = balls_[objIdx].pos;
    const Vec2 P = t_.pockets[pocketIdx].pos;
    const double R = t_.ballR;

    Vec2 dir = (P - T).norm();              // object departure direction
    Vec2 ghost = T - dir * (2 * R);         // ghost ball center
    s.ghost = ghost;
    s.objPath = {T, P};
    s.cuePath = {C, ghost};

    if (!inField(ghost)) { s.feasible = false; s.note = "ghost outside field"; return s; }

    Vec2 aim = (ghost - C).norm();
    double cut = degBetween(aim, dir);
    s.cutDeg = cut;
    if (cut > opt_.maxCutDeg) { s.feasible = false; s.note = "cut too thin"; return s; }

    if (!pathClear(C, ghost, cueIdx_, objIdx)) { s.feasible = false; s.note = "cue path blocked"; return s; }
    if (!pathClear(T, P, objIdx, cueIdx_)) { s.feasible = false; s.note = "object path blocked"; return s; }

    double dCG = C.dist(ghost), dTP = T.dist(P);
    s.confidence = clamp01(0.45 * (1 - cut / 90.0) +
                           0.30 * (1 - dCG / (t_.w + t_.h)) +
                           0.25 * (1 - dTP / (t_.w + t_.h)));
    // 90-degree rule: cue departs along the tangent of the line of centers.
    s.tangentDir = dir.rot90();
    return s;
}

// --------------------------------------------------------------------------
// BANK: cue -> object ball, which then bounces off `rails` into the pocket.
Shot Solver::solveBank(int objIdx, int pocketIdx,
                       const std::vector<int>& rails) const {
    Shot s;
    s.type = Shot::Type::Bank;
    s.typeName = "bank";
    s.objectIdx = objIdx;
    s.pocketIdx = pocketIdx;
    if (cueIdx_ < 0) { s.feasible = false; s.note = "no cue ball"; return s; }
    if (!idxOk(cueIdx_, balls_.size())) { s.feasible = false; s.note = "bad cue index"; return s; }
    if (!idxOk(objIdx, balls_.size())) { s.feasible = false; s.note = "bad object index"; return s; }
    if (objIdx == cueIdx_) { s.feasible = false; s.note = "object is the cue ball"; return s; }
    if (!idxOk(pocketIdx, t_.pockets.size())) { s.feasible = false; s.note = "bad pocket index"; return s; }
    if (!railsOk(rails)) { s.feasible = false; s.note = "bad rail index"; return s; }

    const Vec2 C = balls_[cueIdx_].pos;
    const Vec2 T = balls_[objIdx].pos;
    const Vec2 P = t_.pockets[pocketIdx].pos;
    const double R = t_.ballR;
    const int N = static_cast<int>(rails.size());

    // Fold the pocket image; the object ball must depart toward the folded
    // pocket so that after unfolding it reaches the real pocket.
    std::vector<Vec2> imgs = foldImages(P, rails);  // imgs[0]=P .. imgs[N]=folded
    Vec2 folded = imgs.back();
    Vec2 dep = (folded - T).norm();                 // departure direction
    Vec2 ghost = T - dep * (2 * R);
    s.ghost = ghost;

    if (!inField(ghost)) { s.feasible = false; s.note = "ghost outside field"; return s; }

    Vec2 aim = (ghost - C).norm();
    double cut = degBetween(aim, dep);
    s.cutDeg = cut;
    if (cut > opt_.maxCutDeg) { s.feasible = false; s.note = "cut too thin"; return s; }

    if (!pathClear(C, ghost, cueIdx_, objIdx)) { s.feasible = false; s.note = "cue path blocked"; return s; }

    // Unfold the object path: T -> bounce(s) -> P.
    std::vector<Vec2> hits;
    std::string err;
    if (!unfoldPath(T, imgs, rails, hits, err)) { s.feasible = false; s.note = err; return s; }
    s.objPath.push_back(T);
    for (auto& h : hits) s.objPath.push_back(h);
    s.objPath.push_back(P);

    for (size_t i = 0; i + 1 < s.objPath.size(); ++i) {
        if (!pathClear(s.objPath[i], s.objPath[i + 1], objIdx, cueIdx_)) {
            s.feasible = false; s.note = "object path blocked"; return s;
        }
    }

    double objLen = 0, cueLen = C.dist(ghost);
    for (size_t i = 0; i + 1 < s.objPath.size(); ++i)
        objLen += s.objPath[i].dist(s.objPath[i + 1]);
    s.confidence = clamp01(0.40 * (1 - cut / 90.0) +
                           0.35 * (1 - objLen / (t_.w + t_.h)) +
                           0.25 * (1 - cueLen / (t_.w + t_.h)) -
                           0.08 * (N - 1));
    s.tangentDir = dep.rot90();
    return s;
}

// --------------------------------------------------------------------------
// KICK: cue bounces off `rails` and then hits the object ball.
Shot Solver::solveKick(int objIdx, const std::vector<int>& rails) const {
    Shot s;
    s.type = Shot::Type::Kick;
    s.typeName = "kick";
    s.objectIdx = objIdx;
    s.pocketIdx = -1;
    if (cueIdx_ < 0) { s.feasible = false; s.note = "no cue ball"; return s; }
    if (!idxOk(cueIdx_, balls_.size())) { s.feasible = false; s.note = "bad cue index"; return s; }
    if (!idxOk(objIdx, balls_.size())) { s.feasible = false; s.note = "bad object index"; return s; }
    if (objIdx == cueIdx_) { s.feasible = false; s.note = "object is the cue ball"; return s; }
    if (!railsOk(rails)) { s.feasible = false; s.note = "bad rail index"; return s; }
    // A kick with no rail is not a kick: unfoldPath() would return no bounce
    // points and hits.back() below dereferenced an empty vector (SEGV).
    if (rails.empty()) { s.feasible = false; s.note = "kick needs a rail"; return s; }

    const Vec2 C = balls_[cueIdx_].pos;
    const Vec2 T = balls_[objIdx].pos;
    const int N = static_cast<int>(rails.size());

    std::vector<Vec2> imgs = foldImages(T, rails);
    std::vector<Vec2> hits;
    std::string err;
    if (!unfoldPath(C, imgs, rails, hits, err)) { s.feasible = false; s.note = err; return s; }
    if (hits.empty()) { s.feasible = false; s.note = "no bounce point"; return s; }

    // The cue center stops at the contact point (ghost ball), 2R short of
    // the object center along the final approach direction — same convention
    // as direct/bank shots.
    Vec2 approach = (T - hits.back()).norm();
    Vec2 ghost = T - approach * (2 * t_.ballR);
    s.cuePath.push_back(C);
    for (auto& h : hits) s.cuePath.push_back(h);
    s.cuePath.push_back(ghost);
    s.ghost = ghost;

    for (size_t i = 0; i + 1 < s.cuePath.size(); ++i) {
        if (!pathClear(s.cuePath[i], s.cuePath[i + 1], cueIdx_, objIdx)) {
            s.feasible = false; s.note = "cue path blocked"; return s;
        }
    }

    double pathLen = 0;
    for (size_t i = 0; i + 1 < s.cuePath.size(); ++i)
        pathLen += s.cuePath[i].dist(s.cuePath[i + 1]);
    s.cutDeg = 0;
    s.confidence = clamp01(0.75 * (1 - pathLen / (1.8 * (t_.w + t_.h))) *
                           std::pow(0.85, N - 1));
    s.tangentDir = (T - s.cuePath[s.cuePath.size() - 2]).norm().rot90();
    return s;
}

// --------------------------------------------------------------------------
std::vector<std::vector<int>> railSequences(int maxRails) {
    std::vector<std::vector<int>> out;
    if (maxRails >= 1) {
        for (int a = 0; a < 4; ++a) out.push_back({a});
    }
    if (maxRails >= 2) {
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b)
                if (a != b) out.push_back({a, b});
    }
    if (maxRails >= 3) {
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b) {
                if (a == b) continue;
                for (int c = 0; c < 4; ++c)
                    if (b != c) out.push_back({a, b, c});
            }
    }
    return out;
}

std::vector<Shot> Solver::allShots() const {
    std::vector<Shot> out;
    for (int obj = 0; obj < static_cast<int>(balls_.size()); ++obj) {
        if (obj == cueIdx_) continue;
        for (int pk = 0; pk < static_cast<int>(t_.pockets.size()); ++pk) {
            Shot d = solveDirect(obj, pk);
            if (d.feasible) out.push_back(d);
            for (const auto& rails : railSequences(opt_.maxRails)) {
                Shot b = solveBank(obj, pk, rails);
                if (b.feasible) out.push_back(b);
            }
        }
        for (const auto& rails : railSequences(opt_.maxRails)) {
            Shot k = solveKick(obj, rails);
            if (k.feasible) out.push_back(k);
        }
    }
    std::sort(out.begin(), out.end(), [](const Shot& a, const Shot& b) {
        return a.confidence > b.confidence;
    });
    return out;
}

int firstBallOnRay(const std::vector<Ball>& balls, const Vec2& origin,
                   const Vec2& dir, int skipIdx) {
    if (balls.empty()) return -1;
    Vec2 d = dir.norm();
    // norm() maps a degenerate vector to (0,0); the negated comparison also
    // catches NaN, so neither a zero nor a poisoned direction can divide by 0.
    if (!(d.len2() > 0.5)) d = Vec2{1, 0};
    const bool skipOk = skipIdx >= 0 && skipIdx < static_cast<int>(balls.size());
    const double moverR = skipOk ? std::max(0.0, balls[skipIdx].r) : 0.0;
    int best = -1;
    double bestHit = 0;
    for (int i = 0; i < static_cast<int>(balls.size()); ++i) {
        if (i == skipIdx) continue;
        const double r = std::max(0.0, balls[i].r) + moverR;
        if (r <= 0) continue;
        Vec2 rel = balls[i].pos - origin;
        double t = rel.dot(d);            // along the ray
        double perp = std::fabs(rel.cross(d));  // distance from the ray
        if (perp > r) continue;           // passes wide of it
        // A ball behind the origin counts only when the origin already sits
        // inside it (frozen balls); otherwise the ray travels away from it.
        if (t < 0 && rel.len2() > r * r) continue;
        // Entry point along the ray, clamped to 0 for a ball already overlapping
        // the origin: that contact is happening now, so it is the nearest one.
        double hit = t - std::sqrt(std::max(0.0, r * r - perp * perp));
        if (hit < 0) hit = 0;
        if (best < 0 || hit < bestHit) {
            best = i;
            bestHit = hit;
        }
    }
    return best;
}

}  // namespace pool
