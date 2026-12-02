// menu_ui.hpp — pure ImGui-2019-style settings menu model.
// No platform headers: geometry, hit-testing, value mutation and ini text
// are plain C++ so they are unit-testable anywhere; the Win32 renderer in
// pool_overlay.cpp only draws the rects this model computes and feeds mouse
// events in. Layout mirrors the reference "Settings" window: title bar with
// a close X, left tab column, right content rows (checkbox / slider / combo
// / button) with the label to the right of each control.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace mui {

enum CtrlType { CT_Check, CT_Slider, CT_Combo, CT_Button, CT_Label };

struct Ctrl {
    CtrlType type = CT_Label;
    const char* label = "";
    bool* bval = nullptr;                 // CT_Check
    float* fval = nullptr;                // CT_Slider
    int* ival = nullptr;                  // CT_Combo index / CT_Button id
    float fmin = 0, fmax = 1;
    const char* const* options = nullptr; // CT_Combo
    int nopt = 0;
    const char* fmt = "%.2f";
};

struct Tab {
    const char* name;
    std::vector<Ctrl> ctrls;
};

struct Metrics {
    float w = 640;
    float titleH = 30, tabW = 116, rowH = 27, pad = 12;
    float tabRowH = 30;
    float contentX(float px) const { return px + tabW + 8; }
    float contentY(float py) const { return py + titleH + pad; }
    float contentW() const { return w - tabW - 2 * pad - 4; }
    float panelH(const Tab& t) const {
        float rows = static_cast<float>(t.ctrls.size());
        float h = titleH + pad + rows * rowH + pad;
        float minH = titleH + pad + 6 * tabRowH + pad;  // tab column height
        return h > minH ? h : minH;
    }
};

struct State {
    int activeTab = 0;
    bool open = true;
    float px = 16, py = 36;  // panel top-left within the overlay window
    bool draggingPanel = false;
    float dragOffX = 0, dragOffY = 0;
    bool dragSlider = false;
    int dragTab = -1, dragCtrl = -1;
    int comboTab = -1, comboCtrl = -1;  // open dropdown
};

struct Rect {
    float x = 0, y = 0, w = 0, h = 0;
    bool contains(float px, float py) const {
        return px >= x && px <= x + w && py >= y && py <= y + h;
    }
};

inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

inline Rect panelRect(const Metrics& m, const State& s, const Tab& t) {
    return {s.px, s.py, m.w, m.panelH(t)};
}
inline Rect titleRect(const Metrics& m, const State& s) {
    return {s.px, s.py, m.w, m.titleH};
}
inline Rect closeRect(const Metrics& m, const State& s) {
    return {s.px + m.w - 34, s.py + 2, 32, m.titleH - 4};
}
inline Rect tabRect(const Metrics& m, const State& s, int i) {
    return {s.px + 8, s.py + m.titleH + 6 + i * m.tabRowH, m.tabW - 16,
            m.tabRowH - 4};
}
inline Rect rowRect(const Metrics& m, const State& s, int row) {
    return {m.contentX(s.px), m.contentY(s.py) + row * m.rowH, m.contentW(),
            m.rowH};
}
// Track (the interactive bar) occupies ~72% of the row; label sits to its
// right, matching the reference layout.
inline Rect trackRect(const Metrics& m, const State& s, int row) {
    Rect r = rowRect(m, s, row);
    return {r.x, r.y + 4, r.w * 0.72f, r.h - 8};
}
// Dropdown popup for an open combo: listed right under its row.
inline Rect popRect(const Metrics& m, const State& s, int row, int nopt) {
    Rect r = rowRect(m, s, row);
    return {r.x + 4, r.y + r.h, r.w * 0.72f - 8, nopt * m.rowH};
}

enum Hit { H_None, H_Title, H_Close, H_Tab, H_Ctrl, H_Option, H_Panel };

struct HitResult {
    Hit hit = H_None;
    int tab = -1, ctrl = -1, option = -1;
    Rect rect;
};

inline HitResult hitTest(const Metrics& m, const State& s,
                         const std::vector<Tab>& tabs, float mx, float my) {
    HitResult hr;
    if (s.activeTab < 0 || s.activeTab >= static_cast<int>(tabs.size()))
        return hr;
    const Tab& t = tabs[static_cast<size_t>(s.activeTab)];
    // Open dropdown option first (it may overflow the panel).
    if (s.comboTab == s.activeTab && s.comboCtrl >= 0 &&
        s.comboCtrl < static_cast<int>(t.ctrls.size())) {
        const Ctrl& c = t.ctrls[static_cast<size_t>(s.comboCtrl)];
        Rect pr = popRect(m, s, s.comboCtrl, c.nopt);
        if (pr.contains(mx, my)) {
            hr.hit = H_Option;
            hr.tab = s.comboTab;
            hr.ctrl = s.comboCtrl;
            hr.option = static_cast<int>((my - pr.y) / m.rowH);
            hr.rect = pr;
            return hr;
        }
    }
    if (closeRect(m, s).contains(mx, my)) {
        hr.hit = H_Close;
        return hr;
    }
    if (titleRect(m, s).contains(mx, my)) {
        hr.hit = H_Title;
        return hr;
    }
    for (int i = 0; i < static_cast<int>(tabs.size()); ++i)
        if (tabRect(m, s, i).contains(mx, my)) {
            hr.hit = H_Tab;
            hr.tab = i;
            return hr;
        }
    for (int i = 0; i < static_cast<int>(t.ctrls.size()); ++i) {
        Rect r = rowRect(m, s, i);
        if (r.contains(mx, my)) {
            hr.hit = H_Ctrl;
            hr.ctrl = i;
            hr.rect = r;
            return hr;
        }
    }
    if (panelRect(m, s, t).contains(mx, my)) hr.hit = H_Panel;
    return hr;
}

// Mouse press: toggles checks, fires buttons, picks options, starts panel /
// slider drags. Returns true when the click is consumed by the menu.
inline bool press(const Metrics& m, State& s, std::vector<Tab>& tabs,
                  float mx, float my) {
    if (s.activeTab < 0 || s.activeTab >= static_cast<int>(tabs.size()))
        return false;
    Tab& t = tabs[static_cast<size_t>(s.activeTab)];
    HitResult hr = hitTest(m, s, tabs, mx, my);
    switch (hr.hit) {
        case H_Close:
            s.open = false;
            return true;
        case H_Title:
            s.draggingPanel = true;
            s.dragOffX = mx - s.px;
            s.dragOffY = my - s.py;
            return true;
        case H_Tab:
            s.activeTab = hr.tab;
            s.comboTab = s.comboCtrl = -1;
            return true;
        case H_Option: {
            if (hr.tab >= 0 && hr.ctrl >= 0) {
                Ctrl& c = tabs[static_cast<size_t>(hr.tab)]
                              .ctrls[static_cast<size_t>(hr.ctrl)];
                if (c.ival && hr.option >= 0 && hr.option < c.nopt)
                    *c.ival = hr.option;
                s.comboTab = s.comboCtrl = -1;
            }
            return true;
        }
        case H_Ctrl: {
            if (hr.ctrl < 0 ||
                hr.ctrl >= static_cast<int>(t.ctrls.size()))
                return true;
            Ctrl& c = t.ctrls[static_cast<size_t>(hr.ctrl)];
            s.comboTab = s.comboCtrl = -1;
            if (c.type == CT_Check && c.bval) {
                *c.bval = !*c.bval;
                return true;
            }
            if (c.type == CT_Button) return true;  // value read via ival poll
            if (c.type == CT_Combo && c.ival) {
                s.comboTab = s.activeTab;
                s.comboCtrl = hr.ctrl;
                return true;
            }
            if (c.type == CT_Slider && c.fval) {
                Rect tr = trackRect(m, s, hr.ctrl);
                float frac = clampf((mx - tr.x) / tr.w, 0.f, 1.f);
                *c.fval = c.fmin + frac * (c.fmax - c.fmin);
                s.dragSlider = true;
                s.dragTab = s.activeTab;
                s.dragCtrl = hr.ctrl;
                return true;
            }
            return true;  // labels swallow clicks inside the panel
        }
        case H_Panel:
            s.comboTab = s.comboCtrl = -1;
            return true;
        default:
            return false;  // outside the panel: let the game have it
    }
}

inline void release(State& s) {
    s.draggingPanel = false;
    s.dragSlider = false;
    s.dragTab = s.dragCtrl = -1;
}

// Mouse move with the button held: drags the panel or retargets sliders.
inline bool drag(const Metrics& m, State& s, std::vector<Tab>& tabs,
                 float mx, float my) {
    if (s.draggingPanel) {
        s.px = mx - s.dragOffX;
        s.py = my - s.dragOffY;
        return true;
    }
    if (s.dragSlider && s.dragTab >= 0 && s.dragTab < (int)tabs.size() &&
        s.dragCtrl >= 0) {
        Tab& t = tabs[static_cast<size_t>(s.dragTab)];
        if (s.dragCtrl < static_cast<int>(t.ctrls.size())) {
            Ctrl& c = t.ctrls[static_cast<size_t>(s.dragCtrl)];
            if (c.fval) {
                Rect tr = trackRect(m, s, s.dragCtrl);
                float frac = clampf((mx - tr.x) / tr.w, 0.f, 1.f);
                *c.fval = c.fmin + frac * (c.fmax - c.fmin);
                return true;
            }
        }
    }
    return false;
}

// ---- settings mirrors: the Args <-> menu glue ---------------------------
// The menu model only understands float*/bool*/int*, while the overlay's real
// configuration is doubles and ints, so every tunable has a float MIRROR. Both
// directions of that copy live here — platform free, therefore unit-testable —
// because their ORDER is the whole bug class: pulling the mirrors from the
// arguments AFTER the mouse has been read throws the drag away, and pushing the
// stale mirrors back into the arguments makes every slider inert (which is
// exactly what the overlay used to do).
struct Tuning {
    float ballR = 0;                 // px, 0 = auto
    float tolS = 0.20f, tolV = 0.30f;  // dominant-surface match windows
    float rx0 = 0, ry0 = 0, rx1 = 1, ry1 = 1;  // manual rect, client fractions
    float fps = 12, rails = 2, shots = 1;
    float tableW = 900, tableH = 530;  // logical field
};

// The argument side: what the analysis loop actually reads.
struct TuningArgs {
    double ballR = 0;
    double feltTolS = 0.20, feltTolV = 0.30;
    double rectX0 = 0, rectY0 = 0, rectX1 = 1, rectY1 = 1;
    int fps = 12, rails = 2, shots = 1;
    double tw = 900, th = 530;
};

// Arguments -> mirrors. Call BEFORE reading mouse input, so hotkey/ini changes
// made since the last frame show up in the panel.
inline void syncTuning(Tuning& m, const TuningArgs& a) {
    m.ballR = static_cast<float>(a.ballR);
    m.tolS = static_cast<float>(a.feltTolS);
    m.tolV = static_cast<float>(a.feltTolV);
    m.rx0 = static_cast<float>(a.rectX0);
    m.ry0 = static_cast<float>(a.rectY0);
    m.rx1 = static_cast<float>(a.rectX1);
    m.ry1 = static_cast<float>(a.rectY1);
    m.fps = static_cast<float>(a.fps);
    m.rails = static_cast<float>(a.rails);
    m.shots = static_cast<float>(a.shots);
    m.tableW = static_cast<float>(a.tw);
    m.tableH = static_cast<float>(a.th);
}

// Mirrors -> arguments. Call AFTER the input block. Returns true when the
// logical table size changed, which means the caller must rebuild its
// TableSpec (pockets included) before the next analysis frame.
inline bool applyTuning(const Tuning& m, TuningArgs& a) {
    // Tolerance, not !=: the mirrors are float and the args are double, so an
    // exact comparison reports a change on EVERY frame for a size that float
    // cannot represent (e.g. --table 900.5x530.25), rebuilding the TableSpec
    // in a hot loop. 1e-3 is far below the slider's resolution.
    const bool tableChanged = std::fabs(a.tw - m.tableW) > 1e-3 ||
                              std::fabs(a.th - m.tableH) > 1e-3;
    a.ballR = m.ballR;
    a.feltTolS = m.tolS;
    a.feltTolV = m.tolV;
    a.rectX0 = m.rx0;
    a.rectY0 = m.ry0;
    a.rectX1 = m.rx1;
    a.rectY1 = m.ry1;
    a.fps = static_cast<int>(m.fps);
    a.rails = static_cast<int>(m.rails);
    a.shots = static_cast<int>(m.shots);
    a.tw = m.tableW;
    a.th = m.tableH;
    return tableChanged;
}

// The TABLE tab's preset combo, as logical field sizes. Index 0 is 8 Ball
// Pool's felt aspect; anything out of range falls back to it.
inline void presetSize(int preset, float& w, float& h) {
    switch (preset) {
        case 1: w = 1000; h = 500; break;   // generic 2:1
        case 2: w = 800;  h = 400; break;   // compact
        case 3: w = 1000; h = 480; break;   // snooker-ish
        default: w = 900; h = 530; break;   // 8 Ball Pool
    }
}

// ---- tiny ini text (k=v lines, # comments) ----
struct IniEntry { std::string key, val; };

inline std::string iniSerialize(const std::vector<IniEntry>& es) {
    std::string out;
    for (const auto& e : es)
        out += e.key + "=" + e.val + "\n";
    return out;
}

inline std::vector<IniEntry> iniParse(const std::string& text) {
    std::vector<IniEntry> es;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t eol = text.find('\n', pos);
        std::string line =
            text.substr(pos, eol == std::string::npos ? std::string::npos
                                                      : eol - pos);
        pos = eol == std::string::npos ? text.size() : eol + 1;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        size_t h = line.find('#');
        if (h != std::string::npos) line = line.substr(0, h);
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        IniEntry e;
        e.key = line.substr(0, eq);
        e.val = line.substr(eq + 1);
        while (!e.key.empty() && e.key.back() == ' ') e.key.pop_back();
        while (!e.val.empty() && (e.val.back() == ' ' || e.val.back() == '\t'))
            e.val.pop_back();
        es.push_back(e);
    }
    return es;
}

// Exact-key lookup: the LAST occurrence wins, so a hand-edited file that
// repeats a key behaves the way ini files usually do.
inline bool iniGet(const std::vector<IniEntry>& es, const char* key,
                   std::string& out) {
    bool found = false;
    for (const auto& e : es)
        if (e.key == key) { out = e.val; found = true; }
    return found;
}

// ---- the overlay's persistent settings (pool-overlay.ini) ---------------
// Kept here, platform free, because both of the overlay's ini bugs lived in
// untestable Win32 code:
//   * reading scanned the raw file buffer with strstr and then converted from
//     the match to the next NUL — for `window`, the first key in the file,
//     that swallowed EVERY REMAINING LINE into the window title, so a saved
//     title never matched a window again;
//   * writing formatted into a fixed 1024-byte buffer and passed snprintf's
//     WOULD-BE length to WriteFile, so a long window title wrote past the end
//     of the buffer.
struct Settings {
    std::string window = "8 Ball Pool";  // "auto" or "" = any pool game
    double tableW = 900, tableH = 530;
    int rails = 2, shots = 1, fps = 12;
    bool guides = true, aimPreview = true, trainer = true, stripLines = true;
    double ballR = 0, feltTolS = 0.20, feltTolV = 0.30;
    bool manualRect = false;
    double rectX0 = 0, rectY0 = 0, rectX1 = 1, rectY1 = 1;
};

inline bool iniWindowIsAuto(const std::string& w) {
    return w.empty() || w == "auto";
}

inline std::string iniD(const char* fmt, double v) {
    char b[64];
    std::snprintf(b, sizeof(b), fmt, v);
    return b;
}
inline std::string iniI(long long v) {
    char b[32];
    std::snprintf(b, sizeof(b), "%lld", v);
    return b;
}

// File text -> settings. Keys that are absent keep whatever `s` already held,
// so a partial ini only overrides what it lists (this is what lets the command
// line win: the caller fills `s` from the parsed arguments first).
inline void iniApply(Settings& s, const std::string& text) {
    const std::vector<IniEntry> es = iniParse(text);
    std::string v;
    if (iniGet(es, "window", v)) s.window = v;
    if (iniGet(es, "tableW", v)) s.tableW = std::atof(v.c_str());
    if (iniGet(es, "tableH", v)) s.tableH = std::atof(v.c_str());
    if (iniGet(es, "rails", v)) s.rails = std::atoi(v.c_str());
    if (iniGet(es, "shots", v)) s.shots = std::atoi(v.c_str());
    if (iniGet(es, "fps", v)) s.fps = std::atoi(v.c_str());
    if (iniGet(es, "guides", v)) s.guides = std::atoi(v.c_str()) != 0;
    if (iniGet(es, "aimPreview", v)) s.aimPreview = std::atoi(v.c_str()) != 0;
    if (iniGet(es, "trainer", v)) s.trainer = std::atoi(v.c_str()) != 0;
    if (iniGet(es, "stripLines", v)) s.stripLines = std::atoi(v.c_str()) != 0;
    if (iniGet(es, "ballR", v)) s.ballR = std::atof(v.c_str());
    if (iniGet(es, "feltTolS", v)) s.feltTolS = std::atof(v.c_str());
    if (iniGet(es, "feltTolV", v)) s.feltTolV = std::atof(v.c_str());
    if (iniGet(es, "rectX0", v)) s.rectX0 = std::atof(v.c_str());
    if (iniGet(es, "rectY0", v)) s.rectY0 = std::atof(v.c_str());
    if (iniGet(es, "rectX1", v)) s.rectX1 = std::atof(v.c_str());
    if (iniGet(es, "rectY1", v)) s.rectY1 = std::atof(v.c_str());
    // `manualRect` is written but deliberately NOT restored: a rect marked on
    // a previous screen would force itself onto the new one and misalign every
    // guide. Reading it would resurrect exactly that.
}

// Settings -> file text. Never truncates and never needs a size cap.
inline std::string iniWrite(const Settings& s) {
    std::vector<IniEntry> es;
    auto add = [&](const char* k, const std::string& v) {
        IniEntry e; e.key = k; e.val = v; es.push_back(e);
    };
    add("window", s.window.empty() ? std::string("auto") : s.window);
    add("tableW", iniD("%.0f", s.tableW));
    add("tableH", iniD("%.0f", s.tableH));
    add("rails", iniI(s.rails));
    add("shots", iniI(s.shots));
    add("fps", iniI(s.fps));
    add("guides", iniI(s.guides ? 1 : 0));
    add("aimPreview", iniI(s.aimPreview ? 1 : 0));
    add("trainer", iniI(s.trainer ? 1 : 0));
    add("ballR", iniD("%.1f", s.ballR));
    add("feltTolS", iniD("%.2f", s.feltTolS));
    add("feltTolV", iniD("%.2f", s.feltTolV));
    add("stripLines", iniI(s.stripLines ? 1 : 0));
    add("manualRect", iniI(s.manualRect ? 1 : 0));
    add("rectX0", iniD("%.4f", s.rectX0));
    add("rectY0", iniD("%.4f", s.rectY0));
    add("rectX1", iniD("%.4f", s.rectX1));
    add("rectY1", iniD("%.4f", s.rectY1));
    return iniSerialize(es);
}

// Keep the settings panel inside the overlay window.
//
// The overlay is resized to match the game window (SetWindowPos in the frame
// loop), which can be far narrower than the panel's 640px default, and nothing
// ever clamped `px`/`py` or `m.w`: on a small capture the tab column and the
// close button ended up off-screen, so the menu could be opened but neither used
// nor closed except by the global hotkey. Called once per frame before the
// hit-testing and the drawing, so both see the same rect.
//
// `t` is optional: with it the real panel height is used, without it only the
// title bar plus three tab rows are guaranteed to stay reachable.
inline void fitPanel(Metrics& m, State& s, float winW, float winH,
                     const Tab* t = nullptr) {
    // A zero/NaN window size (before the first resize, or a minimized capture)
    // must not poison the panel: leave everything as it is.
    if (!(winW >= 60.f) || !(winH >= 40.f)) return;

    const float kDefW = 640.f, kMinW = 240.f;  // kMinW: below it rows are unusable
    float w = kDefW;
    if (winW - 8.f < w) w = winW - 8.f;  // shrink to fit a narrow capture
    if (w < kMinW) w = kMinW;
    // Assigned, not only clamped down: the panel grows back when the game window
    // does, and a NaN width cannot survive the frame.
    m.w = w;

    float h = m.titleH + m.pad + 3.f * m.tabRowH;
    if (t) h = m.panelH(*t);
    if (!(h > 0.f)) h = m.titleH;
    if (h > winH) h = winH;   // taller than the window: pin what fits on screen

    // Normalize first: clampf() passes a NaN straight through.
    if (!(s.px >= 0.f)) s.px = 0.f;
    if (!(s.py >= 0.f)) s.py = 0.f;
    const float maxX = winW - m.w > 0.f ? winW - m.w : 0.f;
    const float maxY = winH - h > 0.f ? winH - h : 0.f;
    s.px = clampf(s.px, 0.f, maxX);
    s.py = clampf(s.py, 0.f, maxY);
}

// Clamp the loaded settings into the ranges the overlay accepts. Kept next to
// the parser so the CLI clamps and the ini clamps cannot drift apart.
inline void iniClamp(Settings& s) {
    if (s.rails < 0) s.rails = 0;
    if (s.rails > 3) s.rails = 3;
    if (s.shots < 1) s.shots = 1;
    if (s.shots > 5) s.shots = 5;
    if (s.fps < 2) s.fps = 2;
    if (s.fps > 30) s.fps = 30;
    if (!(s.tableW >= 200)) s.tableW = 900;
    if (!(s.tableH >= 100)) s.tableH = 530;
    if (!(s.ballR >= 0)) s.ballR = 0;
    if (s.ballR > 200) s.ballR = 200;
    if (!(s.feltTolS > 0)) s.feltTolS = 0.20;
    if (!(s.feltTolV > 0)) s.feltTolV = 0.30;
}

}  // namespace mui
