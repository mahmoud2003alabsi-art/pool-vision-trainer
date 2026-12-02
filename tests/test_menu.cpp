// test_menu.cpp — unit tests for the pure settings-menu model
// (overlay/menu_ui.hpp): layout bounds, hit-testing, checkbox toggles,
// slider press/drag math, combo dropdown, panel drag, close button and the
// tiny ini text round trip.
#include "menu_ui.hpp"
#include "attach_policy.hpp"

#include <cmath>
#include <cstdio>

static int gFail = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);      \
            ++gFail;                                                         \
        }                                                                    \
    } while (0)

#define CHECK_NEAR(a, b, eps)                                                \
    do {                                                                     \
        if (std::fabs((a) - (b)) > (eps)) {                                  \
            std::printf("FAIL %s:%d  %.4f != %.4f\n", __FILE__, __LINE__,    \
                        static_cast<double>(a), static_cast<double>(b));     \
            ++gFail;                                                         \
        }                                                                    \
    } while (0)

using namespace mui;

static bool showGuides = true, aimPreview = true, stripLines = true,
            manualRect = false;
static float ballR = 0, tolS = 0.20f, tolV = 0.30f, rx0 = 0, ry0 = 0, rx1 = 1,
             ry1 = 1, fps = 12;
static float rails = 2, shots = 3;  // sliders bind float mirrors
static int winIdx = 0, preset = 0, saveClicks = 0;

static const char* kWindows[] = {"Auto-detect", "8 Ball Pool", "Pool Live Tour"};
static const char* kPresets[] = {"8 Ball Pool 900x530", "Generic 2:1",
                                 "Compact 800x400"};

static std::vector<Tab> buildTabs() {
    std::vector<Tab> tabs;
    tabs.push_back({"AIM",
                    {{CT_Check, "Show guides", &showGuides},
                     {CT_Check, "Aim preview", &aimPreview},
                     {CT_Slider, "Rails", nullptr, &rails, nullptr, 0.f, 3.f},
                     {CT_Slider, "Shots", nullptr, &shots, nullptr, 1.f, 5.f}}});
    tabs.push_back({"DETECT",
                    {{CT_Check, "Strip aim line", &stripLines},
                     {CT_Slider, "Ball radius", nullptr, &ballR, nullptr, 0.f,
                      30.f},
                     {CT_Slider, "Felt tol S", nullptr, &tolS, nullptr, 0.05f,
                      0.6f},
                     {CT_Slider, "Felt tol V", nullptr, &tolV, nullptr, 0.05f,
                      0.6f}}});
    tabs.push_back({"TABLE",
                    {{CT_Combo, "Preset", nullptr, nullptr, &preset, 0, 0,
                      kPresets, 3},
                     {CT_Check, "Manual rect", &manualRect},
                     {CT_Slider, "Rect X0", nullptr, &rx0, nullptr, 0.f, 1.f},
                     {CT_Slider, "Rect Y0", nullptr, &ry0, nullptr, 0.f, 1.f},
                     {CT_Slider, "Rect X1", nullptr, &rx1, nullptr, 0.f, 1.f},
                     {CT_Slider, "Rect Y1", nullptr, &ry1, nullptr, 0.f, 1.f}}});
    tabs.push_back({"GAME",
                    {{CT_Combo, "Window", nullptr, nullptr, &winIdx, 0, 0,
                      kWindows, 3}}});
    tabs.push_back({"MISC",
                    {{CT_Slider, "FPS", nullptr, &fps, nullptr, 4.f, 30.f},
                     {CT_Button, "Save settings", nullptr, nullptr,
                      &saveClicks}}});
    return tabs;
}

int main() {
    std::vector<Tab> tabs = buildTabs();
    Metrics m;
    State s;

    // 1. Layout: every tab's rows fit inside the panel; tabs fit too.
    for (size_t ti = 0; ti < tabs.size(); ++ti) {
        Rect pr = panelRect(m, s, tabs[ti]);
        for (size_t i = 0; i < tabs[ti].ctrls.size(); ++i) {
            Rect r = rowRect(m, s, static_cast<int>(i));
            CHECK(r.x >= pr.x && r.x + r.w <= pr.x + pr.w + 0.5f);
            CHECK(r.y >= pr.y && r.y + r.h <= pr.y + pr.h + 0.5f);
        }
        Rect tr = tabRect(m, s, static_cast<int>(tabs.size()) - 1);
        CHECK(tr.y + tr.h <= pr.y + pr.h + 0.5f);
    }

    // 2. Checkbox toggle via click on the row.
    showGuides = true;
    CHECK(press(m, s, tabs, rowRect(m, s, 0).x + 30,
                rowRect(m, s, 0).y + 13));
    CHECK(!showGuides);
    press(m, s, tabs, rowRect(m, s, 0).x + 30, rowRect(m, s, 0).y + 13);
    CHECK(showGuides);

    // 3. Slider press sets the value from the click fraction.
    s.activeTab = 1;
    Rect tr = trackRect(m, s, 1);  // ball radius row
    ballR = -1;
    press(m, s, tabs, tr.x + tr.w * 0.25f, tr.y + tr.h / 2);
    CHECK_NEAR(ballR, 0.25f * 30.f, 1e-3);
    // Drag continues to move the value.
    drag(m, s, tabs, tr.x + tr.w * 0.75f, tr.y);
    release(s);
    CHECK_NEAR(ballR, 0.75f * 30.f, 1e-3);
    // After release the drag no longer moves it.
    drag(m, s, tabs, tr.x, tr.y);
    CHECK_NEAR(ballR, 0.75f * 30.f, 1e-3);

    // 4. Combo opens a dropdown; picking an option applies and closes it.
    s.activeTab = 3;
    winIdx = -1;
    Rect wr = rowRect(m, s, 0);
    CHECK(press(m, s, tabs, wr.x + 40, wr.y + 13));
    Rect pr = popRect(m, s, 0, 3);
    CHECK(press(m, s, tabs, pr.x + 20, pr.y + 2 * 27 + 10));  // option 2
    CHECK(winIdx == 2);
    // popup closed: a click at the same spot now lands on the panel itself
    // (swallowed) and must not change the selection
    press(m, s, tabs, pr.x + 20, pr.y + 2 * 27 + 10);
    CHECK(winIdx == 2);

    // 5. Close button hides the menu.
    Rect cr = closeRect(m, s);
    CHECK(press(m, s, tabs, cr.x + 8, cr.y + 8));
    CHECK(!s.open);
    s.open = true;

    // 6. Tab switch.
    s.activeTab = 0;
    Rect t2 = tabRect(m, s, 2);
    press(m, s, tabs, t2.x + 10, t2.y + 10);
    CHECK(s.activeTab == 2);

    // 7. Title-bar drag moves the panel.
    Rect tr2 = titleRect(m, s);
    float oldPx = s.px, oldPy = s.py;
    press(m, s, tabs, tr2.x + 40, tr2.y + 10);
    drag(m, s, tabs, oldPx + 90, oldPy + 60);
    release(s);
    CHECK_NEAR(s.px, oldPx + 50, 1e-3);
    CHECK_NEAR(s.py, oldPy + 50, 1e-3);

    // 8. Click outside the panel is not consumed.
    Rect prNow = panelRect(m, s, tabs[static_cast<size_t>(s.activeTab)]);
    CHECK(!press(m, s, tabs, prNow.x + prNow.w + 100,
                 prNow.y + prNow.h + 100));

    // 9. Manual-rect checkbox in TABLE tab toggles from a fresh scan.
    s.activeTab = 2;
    manualRect = false;
    press(m, s, tabs, rowRect(m, s, 1).x + 20, rowRect(m, s, 1).y + 13);
    CHECK(manualRect);

    // 10. ini round trip through the tiny serializer/parser.
    std::vector<IniEntry> es = {
        {"tableW", "900"}, {"feltTolV", "0.30"}, {"manualRect", "1"},
        {"window", "8 Ball Pool"}};
    std::string text = iniSerialize(es);
    text = "# comment line\n" + text + "\nbroken line without equals\n";
    auto back = iniParse(text);
    CHECK(back.size() == es.size());
    bool ok = true;
    for (size_t i = 0; i < es.size() && i < back.size(); ++i)
        ok = ok && back[i].key == es[i].key && back[i].val == es[i].val;
    CHECK(ok);

    // 11. Slider clamping stays inside [fmin, fmax].
    s.activeTab = 1;
    tr = trackRect(m, s, 2);  // tolS
    press(m, s, tabs, tr.x - 500, tr.y);  // far left
    CHECK(tolS >= 0.05f);
    drag(m, s, tabs, tr.x + tr.w + 500, tr.y);
    release(s);
    CHECK(tolS <= 0.6f);

    // 12. The Args <-> mirror glue (syncTuning / applyTuning). This is the
    //     seam that made every slider in the real overlay inert: the frame
    //     pulled the mirrors from the arguments AFTER the mouse had written to
    //     them, then pushed the stale mirrors back. Both orders are exercised
    //     here so the regression cannot come back silently.
    {
        TuningArgs args;
        args.ballR = 13.5;
        args.feltTolS = 0.25;
        args.feltTolV = 0.45;
        args.rectX0 = 0.1; args.rectY0 = 0.2;
        args.rectX1 = 0.8; args.rectY1 = 0.9;
        args.fps = 15; args.rails = 3; args.shots = 4;
        args.tw = 1000; args.th = 500;

        Tuning mir;
        syncTuning(mir, args);
        CHECK_NEAR(mir.ballR, 13.5, 1e-4);
        CHECK_NEAR(mir.tolS, 0.25, 1e-5);
        CHECK_NEAR(mir.tolV, 0.45, 1e-5);
        CHECK_NEAR(mir.rx0, 0.1, 1e-5);
        CHECK_NEAR(mir.ry0, 0.2, 1e-5);
        CHECK_NEAR(mir.rx1, 0.8, 1e-5);
        CHECK_NEAR(mir.ry1, 0.9, 1e-5);
        CHECK_NEAR(mir.fps, 15, 1e-5);
        CHECK_NEAR(mir.rails, 3, 1e-5);
        CHECK_NEAR(mir.shots, 4, 1e-5);
        CHECK_NEAR(mir.tableW, 1000, 1e-2);
        CHECK_NEAR(mir.tableH, 500, 1e-2);

        // Round trip with no edit changes nothing and reports no table change.
        TuningArgs back = args;
        CHECK(!applyTuning(mir, back));
        CHECK_NEAR(back.ballR, args.ballR, 1e-4);
        CHECK_NEAR(back.fps, args.fps, 1e-9);
        CHECK_NEAR(back.tw, args.tw, 1e-3);

        // applyTuning must copy EVERY field, not just the ones a slider happens
        // to touch: a field missing here is a setting the panel silently cannot
        // change.
        {
            Tuning full;
            full.ballR = 7.5f; full.tolS = 0.11f; full.tolV = 0.22f;
            full.rx0 = 0.125f; full.ry0 = 0.25f;
            full.rx1 = 0.75f; full.ry1 = 0.875f;
            full.fps = 24; full.rails = 1; full.shots = 5;
            full.tableW = 1234; full.tableH = 678;
            TuningArgs zero;
            CHECK(applyTuning(full, zero));  // table size differs from defaults
            CHECK_NEAR(zero.ballR, 7.5, 1e-4);
            CHECK_NEAR(zero.feltTolS, 0.11, 1e-5);
            CHECK_NEAR(zero.feltTolV, 0.22, 1e-5);
            CHECK_NEAR(zero.rectX0, 0.125, 1e-5);
            CHECK_NEAR(zero.rectY0, 0.25, 1e-5);
            CHECK_NEAR(zero.rectX1, 0.75, 1e-5);
            CHECK_NEAR(zero.rectY1, 0.875, 1e-5);
            CHECK(zero.fps == 24);
            CHECK(zero.rails == 1);
            CHECK(zero.shots == 5);
            CHECK_NEAR(zero.tw, 1234, 1e-2);
            CHECK_NEAR(zero.th, 678, 1e-2);
        }

        // A float size the mirrors cannot represent exactly must NOT look like
        // a table change on every frame.
        TuningArgs odd;
        odd.tw = 900.5; odd.th = 530.25;
        Tuning mirOdd;
        syncTuning(mirOdd, odd);
        TuningArgs oddBack = odd;
        CHECK(!applyTuning(mirOdd, oddBack));

        // A real slider drag: a frame is sync -> input -> apply.
        std::vector<Tab> gtabs;
        gtabs.push_back({"DETECT",
                         {{CT_Slider, "Ball radius", nullptr, &mir.ballR,
                           nullptr, 0.f, 30.f}}});
        Metrics gm;
        State gs;
        syncTuning(mir, args);                 // pull
        Rect tr = trackRect(gm, gs, 0);
        press(gm, gs, gtabs, tr.x + tr.w * 0.5f, tr.y + 5);  // drag to 50%
        release(gs);
        CHECK_NEAR(mir.ballR, 15.0, 0.01);     // the model moved the mirror
        TuningArgs edited = args;
        applyTuning(mir, edited);              // push
        CHECK_NEAR(edited.ballR, 15.0, 0.01);  // ...and it reached the args

        // The OLD order (input -> sync -> apply) loses the edit. Asserting the
        // failure mode keeps the fix honest.
        Tuning mir2;
        syncTuning(mir2, args);
        std::vector<Tab> gtabs2 = gtabs;
        gtabs2[0].ctrls[0].fval = &mir2.ballR;
        State gs2;
        press(gm, gs2, gtabs2, tr.x + tr.w * 0.5f, tr.y + 5);
        release(gs2);
        syncTuning(mir2, args);   // <-- the bug: pull AFTER the input
        TuningArgs lost = args;
        applyTuning(mir2, lost);
        CHECK_NEAR(lost.ballR, args.ballR, 1e-4);  // the drag vanished
    }

    // 13. The table preset combo values.
    {
        float w = 0, h = 0;
        presetSize(0, w, h);
        CHECK_NEAR(w, 900, 1e-3);
        CHECK_NEAR(h, 530, 1e-3);
        presetSize(1, w, h);
        CHECK_NEAR(w, 1000, 1e-3);
        CHECK_NEAR(h, 500, 1e-3);
        presetSize(2, w, h);
        CHECK_NEAR(w, 800, 1e-3);
        CHECK_NEAR(h, 400, 1e-3);
        presetSize(3, w, h);
        CHECK_NEAR(w, 1000, 1e-3);
        CHECK_NEAR(h, 480, 1e-3);
        presetSize(99, w, h);   // out of range falls back to the default
        CHECK_NEAR(w, 900, 1e-3);
        CHECK_NEAR(h, 530, 1e-3);
        presetSize(-1, w, h);
        CHECK_NEAR(w, 900, 1e-3);
    }

    // 14. pool-overlay.ini: exact-key parsing, the window-title bug, the
    //     no-truncation writer and the range clamps. The overlay used to scan
    //     the raw file with strstr and convert from the match to the next NUL,
    //     so `window` (the first key) swallowed every remaining line.
    {
        Settings s;
        s.window = "8 Ball Pool";
        const std::string text = iniWrite(s);
        CHECK(text.find("window=8 Ball Pool\n") == 0);
        CHECK(text.find("tableW=900\n") != std::string::npos);
        CHECK(text.find("manualRect=0\n") != std::string::npos);

        Settings back;
        iniApply(back, text);
        CHECK(back.window == "8 Ball Pool");
        CHECK_NEAR(back.tableW, 900, 1e-9);
        CHECK_NEAR(back.tableH, 530, 1e-9);
        CHECK(back.rails == 2 && back.shots == 1 && back.fps == 12);
        CHECK(back.guides && back.aimPreview && back.trainer && back.stripLines);
        CHECK_NEAR(back.feltTolS, 0.20, 1e-9);
        CHECK_NEAR(back.feltTolV, 0.30, 1e-9);

        // A partial file only overrides the keys it lists.
        Settings partial;
        partial.fps = 20;
        partial.window = "Pool Live Tour";
        iniApply(partial, "# a comment\r\nrails=3\r\nshots=5\r\n");
        CHECK(partial.rails == 3);
        CHECK(partial.shots == 5);
        CHECK(partial.fps == 20);                 // untouched
        CHECK(partial.window == "Pool Live Tour");  // untouched

        // Exact keys only: substrings must not match.
        Settings exact;
        iniApply(exact, "maxrails=9\ntableWidth=1\nshotsx=7\nmywindow=nope\n");
        CHECK(exact.rails == 2);
        CHECK_NEAR(exact.tableW, 900, 1e-9);
        CHECK(exact.shots == 1);
        CHECK(exact.window == "8 Ball Pool");

        // The window value stops at the end of its line.
        Settings win;
        iniApply(win, "window=Some Game\ntableW=1234\nfps=9\n");
        CHECK(win.window == "Some Game");
        CHECK_NEAR(win.tableW, 1234, 1e-9);

        // "auto" and an empty value both mean "any pool game".
        CHECK(iniWindowIsAuto("auto"));
        CHECK(iniWindowIsAuto(""));
        CHECK(!iniWindowIsAuto("8 Ball Pool"));

        // manualRect is written but never restored.
        Settings mr;
        mr.manualRect = true;
        const std::string mrText = iniWrite(mr);
        CHECK(mrText.find("manualRect=1\n") != std::string::npos);
        Settings mrBack;
        iniApply(mrBack, mrText);
        CHECK(!mrBack.manualRect);

        // A long window title round-trips in full: the old char buf[1024] plus
        // a would-be length passed to WriteFile truncated and over-read here.
        Settings big;
        big.window = std::string(1200, 'W');
        Settings bigBack;
        iniApply(bigBack, iniWrite(big));
        CHECK(bigBack.window.size() == 1200);
        CHECK(bigBack.window == big.window);

        // The last occurrence of a repeated key wins.
        Settings dup;
        iniApply(dup, "fps=5\nfps=25\n");
        CHECK(dup.fps == 25);

        // iniClamp brings hostile values back into the accepted ranges.
        Settings wild;
        iniApply(wild, "rails=99\nshots=-3\nfps=1000\ntableW=1\ntableH=-5\n"
                       "ballR=-2\nfeltTolS=0\nfeltTolV=abc\n");
        iniClamp(wild);
        CHECK(wild.rails == 3);
        CHECK(wild.shots == 1);
        CHECK(wild.fps == 30);
        CHECK_NEAR(wild.tableW, 900, 1e-9);
        CHECK_NEAR(wild.tableH, 530, 1e-9);
        CHECK_NEAR(wild.ballR, 0, 1e-9);
        CHECK_NEAR(wild.feltTolS, 0.20, 1e-9);
        CHECK_NEAR(wild.feltTolV, 0.30, 1e-9);
        Settings ok;
        iniApply(ok, "rails=2\nshots=3\nfps=12\ntableW=1000\ntableH=500\n");
        iniClamp(ok);
        CHECK(ok.rails == 2 && ok.shots == 3 && ok.fps == 12);
        CHECK_NEAR(ok.tableW, 1000, 1e-9);
    }

    // 15. The settings panel stays inside the overlay window. The overlay is
    // resized to match the game window (SetWindowPos), which can be much
    // narrower than the panel's 640px default, and nothing clamped px/py or the
    // width: the tab column and the close button ended up off-screen, so the
    // menu could be opened but neither used nor closed.
    {
        std::vector<Tab> tabs = buildTabs();
        const Tab& t = tabs[0];

        // A window bigger than the panel changes nothing.
        Metrics m;
        State s;  // px=16, py=36, w=640
        fitPanel(m, s, 1920, 1080, &t);
        CHECK_NEAR(m.w, 640, 1e-4);
        CHECK_NEAR(s.px, 16, 1e-4);
        CHECK_NEAR(s.py, 36, 1e-4);

        // Narrow window, panel dragged mostly off-screen.
        Metrics m2;
        State s2;
        s2.px = 500;
        s2.py = 400;
        fitPanel(m2, s2, 400, 300, &t);
        CHECK(m2.w <= 400 - 8 + 1e-4);
        CHECK(s2.px >= 0 && s2.px + m2.w <= 400 + 1e-4);
        const Rect pr = panelRect(m2, s2, t);
        CHECK(pr.x + pr.w <= 400 + 1e-4);
        CHECK(pr.y >= 0 && pr.y <= 300);  // the title bar stays reachable
        // The close button lives in the title bar, so it is clickable too.
        const Rect cr = closeRect(m2, s2);
        CHECK(cr.x >= 0 && cr.x + cr.w <= 400 + 1e-4);

        // A window narrower than the minimum panel width pins the panel to the
        // left edge instead of pushing it off-screen.
        Metrics m3;
        State s3;
        fitPanel(m3, s3, 120, 80, &t);
        CHECK_NEAR(m3.w, 240, 1e-4);
        CHECK_NEAR(s3.px, 0, 1e-4);
        CHECK_NEAR(s3.py, 0, 1e-4);

        // Hostile positions must not turn into NaN geometry.
        Metrics m4;
        State s4;
        s4.px = std::nanf("");
        s4.py = -50;
        fitPanel(m4, s4, 800, 600, &t);
        CHECK(s4.px == s4.px && s4.py == s4.py);  // both finite
        CHECK(s4.py >= 0);
        CHECK_NEAR(s4.px, 0, 1e-4);

        // A zero/NaN window size (minimized, or before the first resize) leaves
        // the panel alone rather than collapsing it.
        Metrics m5;
        State s5;
        s5.px = 30;
        s5.py = 40;
        fitPanel(m5, s5, 0, 0, &t);
        CHECK_NEAR(m5.w, 640, 1e-4);
        CHECK_NEAR(s5.px, 30, 1e-4);
        CHECK_NEAR(s5.py, 40, 1e-4);
        fitPanel(m5, s5, std::nanf(""), std::nanf(""), &t);
        CHECK_NEAR(m5.w, 640, 1e-4);
        CHECK_NEAR(s5.px, 30, 1e-4);

        // Shrinking is not one-way: when the window grows again the panel takes
        // its default width back instead of staying squeezed.
        Metrics m7;
        State s7;
        fitPanel(m7, s7, 300, 400, &t);
        CHECK_NEAR(m7.w, 292, 1e-4);
        fitPanel(m7, s7, 1600, 900, &t);
        CHECK_NEAR(m7.w, 640, 1e-4);

        // Without a tab the height falls back to the title bar plus three rows,
        // which still keeps the close button on screen.
        Metrics m6;
        State s6;
        s6.py = 5000;
        fitPanel(m6, s6, 900, 500);
        CHECK(s6.py >= 0 && s6.py + m6.titleH <= 500 + 1e-4);
    }

    // Attach policy: the overlay works only once a pool game is found, and
    // lets go of a window that stops showing a table (main menu, full-screen
    // ad) without flickering off during shot animations.
    {
        att::Policy p;
        CHECK(p.step(att::Signal{true, false, false}) == att::State::Scanning);
        CHECK(p.step(att::Signal{true, true, false}) == att::State::Attached);
        // covered window = no evidence, streak untouched
        for (int i = 0; i < att::kFailStreak; ++i)
            CHECK(p.step(att::Signal{true, false, true}) ==
                  att::State::Attached);
        // one frame short of the streak keeps the attach...
        for (int i = 0; i < att::kFailStreak - 1; ++i)
            CHECK(p.step(att::Signal{true, false, false}) ==
                  att::State::Attached);
        CHECK(p.step(att::Signal{true, true, false}) == att::State::Attached);
        // ...and the full streak detaches
        for (int i = 0; i < att::kFailStreak - 1; ++i)
            CHECK(p.step(att::Signal{true, false, false}) ==
                  att::State::Attached);
        CHECK(p.step(att::Signal{true, false, false}) == att::State::Scanning);
        // a dead window detaches immediately
        CHECK(p.step(att::Signal{true, true, false}) == att::State::Attached);
        CHECK(p.step(att::Signal{false, false, false}) == att::State::Scanning);
    }

    if (gFail == 0) {
        std::printf("ALL MENU TESTS PASSED\n");
        return 0;
    }
    std::printf("%d MENU TEST FAILURES\n", gFail);
    return 1;
}
