// overlay/pool_overlay.cpp — live aim overlay for 8 Ball Pool (Google Play
// Games on PC). Win32 + GDI only; reuses the dependency-free pool vision and
// solver. A transparent, click-through, always-on-top window follows the game
// client, captures it with PrintWindow, detects table + balls (adaptive to
// the dark felt) and draws the best solved shot guides over the game.
//
// Usage:
//   pool-overlay.exe [--window "8 Ball Pool"] [--table 900x530]
//                    [--rails 2] [--shots 1] [--fps 12]
// Hotkeys. GetAsyncKeyState reports the key state for the WHOLE desktop, so
// every key below is split in two groups: the four that are meant to work from
// anywhere, and the ones that only fire while the game window is in the
// foreground (GetForegroundWindow() == the tracked window). Without that guard
// an 'x' typed into a browser saved the settings and quit the overlay, and the
// arrow keys moved the manual rect from inside any other application.
//   global:  Insert  hide/show the settings panel and the HUD (guides stay)
//            X       save settings and quit
//            F7/F8   ball radius -/+ (F7 below 3.5 px resets to 0 = auto)
//            F10     save settings to pool-overlay.ini
//   game in front:
//            A       toggle the live aim preview
//            R       toggle the manual table rect   arrows  nudge it
//            1-5     number of shots drawn          [ / ]  felt tolerance V -/+
//            D       dump every tunable to pool-overlay.log
// There is no F9 and no F12: "show guides" is the AIM tab checkbox.
//
// This is a training / analysis aid. Using overlays during online matches
// violates the game's terms of service and can lead to account bans.
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#define UNICODE
#define _UNICODE
#include <windows.h>
#include <shellapi.h>
#include "pool/vision.hpp"
#include "pool/solver.hpp"
#include "pool/stabilize.hpp"
#include "pool/physics.hpp"
#include "pool/advice.hpp"
#include <algorithm>
#include <chrono>
#include <map>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "menu_ui.hpp"
#include "attach_policy.hpp"
#include <cwctype>
#include <exception>
#include <string>
#include <vector>

#ifndef PW_RENDERFULLCONTENT
#define PW_RENDERFULLCONTENT 0x00000002  // Win 8.1+, needed for GPU windows
#endif

namespace {

constexpr COLORREF kKey = RGB(255, 0, 255);  // transparent color key

struct Args {
    std::wstring window = L"8 Ball Pool";
    double tw = 900, th = 530;  // logical table matching 8BP felt aspect
    int rails = 2;
    int shots = 1;
    int fps = 12;
    // "edit anything" tunables (pool-overlay.ini + live hotkeys)
    double ballR = 0;        // px, 0 = auto
    double feltTolS = 0.20;  // dominant-surface match windows
    double feltTolV = 0.30;
    bool stripLines = true;
    bool aimPreview = true;
    bool trainer = true;       // classic trainer look: guide lines for every ball
    bool manualRect = false;
    double rectX0 = 0, rectY0 = 0, rectX1 = 1, rectY1 = 1;  // client fractions
};

Args g_args;
HWND g_ov = nullptr;
bool g_visible = true;
bool g_menuHidden = false;  // Insert: hide panel + HUD, keep only the guides

// Temporal stabilization state (anti-jitter).
static pool::BallStabilizer g_ballStab;
// Frames the best-shot guides may linger while the stick is briefly not
// visible (one missed frame between aims). Cleared whenever the scene
// churns — stale guides from before a shot are exactly the "arrow that
// doesn't follow the ball" bug.
static int g_guideHold = 0;
static pool::Rect g_stabRect;
static pool::Quad g_stabQuad;
static double g_stabRPx = 0;
static bool g_stabHasQuad = false, g_stabValid = false;
static HWND g_stabGame = nullptr;

// ---- Locked table boundary ------------------------------------------------
// Calibrate-once policy (the same philosophy as manual-rect and the way
// proven pool-analysis tools work): the felt is detected ONCE, then kept
// FIXED for the whole session. Re-fitting every frame lets the aim line,
// stick and ghost disc perturb the felt mask, so the boundary drifts
// exactly while the player drags the cue. Unlock on a client resize or
// after 5 consecutive bad detections (scene changed).
static bool g_lockValid = false;
static pool::Rect g_lockRect{0, 0, 0, 0};
static int g_lockW = 0, g_lockH = 0, g_lockFail = 0;

// Consecutive bad detections on the bound window. A window that keeps
// producing implausible tables (e.g. the overlay bound to a browser
// page ABOUT the game) is the WRONG window: after several failures the
// binding is released so the probe can pick the real game window.
static int g_badFrames = 0;
// Adaptive half-resolution detection: a 1080p window costs ~140 ms per
// full-res detect (measured with `pool-trainer bench`), so the 12 fps analysis
// loop can never keep up and the guides visibly lag. When the detect EMA says
// full-res cannot sustain the loop, detection runs on a 2x2 box-downscaled
// copy and the pixel results are scaled back; every consumer (guides, aim
// preview, stick search) then keeps working in full-res coordinates.
static bool g_halfDet = false;
static double g_detEmaMs = 0.0;

// Memory double buffer: the whole frame is composed off-screen and blitted
// once per tick. Drawing straight onto the color-key layered window with
// several GetDC/ReleaseDC passes makes every intermediate state visible —
// the overlay would flicker nonstop.
static HDC g_memDC = nullptr;
static HBITMAP g_memBmp = nullptr, g_memOldBmp = nullptr;
static int g_memW = 0, g_memH = 0;

void fillKey(HDC dc, const RECT& rc);  // defined below (forward decl)

static HDC beginFrame(const RECT& rc) {
    int w = rc.right - rc.left, h = rc.bottom - rc.top;
    if (w <= 0 || h <= 0) return nullptr;
    if (!g_memDC) {
        g_memDC = CreateCompatibleDC(nullptr);
        if (!g_memDC) return nullptr;
    }
    if (g_memW != w || g_memH != h) {
        if (g_memBmp) {
            SelectObject(g_memDC, g_memOldBmp);
            DeleteObject(g_memBmp);
            g_memBmp = nullptr;
        }
        HDC wdc = GetDC(g_ov);
        g_memBmp = CreateCompatibleBitmap(wdc, w, h);
        ReleaseDC(g_ov, wdc);
        if (!g_memBmp) return nullptr;
        g_memOldBmp = static_cast<HBITMAP>(
            SelectObject(g_memDC, g_memBmp));
        g_memW = w;
        g_memH = h;
    }
    fillKey(g_memDC, rc);
    return g_memDC;
}

static void presentFrame(const RECT& rc) {
    if (!g_memDC || !g_ov) return;
    HDC wdc = GetDC(g_ov);
    BitBlt(wdc, rc.left, rc.top, rc.right - rc.left, rc.bottom - rc.top,
           g_memDC, 0, 0, SRCCOPY);
    ReleaseDC(g_ov, wdc);
}

static void LOGF(const char* fmt, ...);  // defined below (after capture)

// A WIN32-subsystem executable has no console, so std::printf alone made
// --help invisible: every line also goes to pool-overlay.log (g_logPath is set
// before parseArgs() runs).
void printUsage() {
    static const char* const kLines[] = {
        "pool-overlay - live aim overlay for 8 Ball Pool (Google Play Games on PC)",
        "usage: pool-overlay.exe [options]",
        "  --window TITLE   game window title substring (default: \"8 Ball Pool\")",
        "  --table WxH      logical table size (default 900x530, matches 8BP felt)",
        "  --rails N        max cushion bounces for bank/kick shots (0-3, default 2)",
        "  --shots N        draw the best N shots (1-5, default 1)",
        "  --fps N          analysis frames per second (2-30, default 12)",
        "  --ballr PX       force the ball radius in px (0 = auto)",
        "  --tols / --tolv  felt match tolerance S / V",
        "  --rect X0,Y0,X1,Y1  manual table rect in client fractions",
        "  --no-strip / --no-aim / --no-trainer / --manual-rect",
        "  --help           this text (also written to pool-overlay.log)",
        "hotkeys (work anywhere): Insert = hide/show panel+HUD,",
        "         X = save and quit, F7/F8 = ball size -/+ (0 = auto),",
        "         F10 = save settings",
        "hotkeys (only while the game window is in front, so typing in a",
        "         browser cannot move your rect or quit the overlay):",
        "         A = aim preview, R = manual rect, arrows = move rect,",
        "         1-5 = shots count, [ / ] = felt tolerance, D = dump settings",
        "         (there is no F9 and no F12 - guides are the AIM tab checkbox)",
        "settings load from pool-overlay.ini next to the exe (command line wins);",
        "pool-trainer tune <screenshot> --save generates it",
    };
    for (const char* line : kLines) {
        if (stdout) std::printf("%s\n", line);
        LOGF("%s", line);  // the log file is the reachable channel here
    }
}

std::wstring lower(std::wstring s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](wchar_t c) { return static_cast<wchar_t>(::towlower(c)); });
    return s;
}

static std::wstring iniPath() {
    wchar_t exe[MAX_PATH] = {};
    GetModuleFileNameW(nullptr, exe, MAX_PATH);
    std::wstring dir(exe);
    size_t slash = dir.find_last_of(L'\\');
    if (slash != std::wstring::npos) dir.resize(slash);
    return dir + L"\\pool-overlay.ini";
}

// UTF-8 <-> UTF-16 helpers for the settings file (both directions are
// length-checked: the old code converted from a mid-buffer pointer to the next
// NUL, which for `window` swallowed every remaining line of the file).
std::string narrowW(const std::wstring& w) {
    if (w.empty()) return std::string();
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, nullptr, 0, nullptr,
                                nullptr);
    std::string s(n > 1 ? static_cast<size_t>(n) - 1 : 0, 0);
    if (n > 1)
        WideCharToMultiByte(CP_UTF8, 0, w.c_str(), -1, &s[0], n, nullptr,
                            nullptr);
    return s;
}

std::wstring wideN(const std::string& s) {
    if (s.empty()) return std::wstring();
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w(n > 1 ? static_cast<size_t>(n) - 1 : 0, 0);
    if (n > 1) MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, &w[0], n);
    return w;
}

// The overlay's Args <-> the platform-free settings model in menu_ui.hpp. All
// parsing, serialization and range clamping lives there, so it is unit-tested
// on Linux CI instead of only existing inside Win32 file I/O.
mui::Settings settingsFromArgs(const Args& a, bool guides) {
    mui::Settings s;
    s.window = a.window.empty() ? std::string("auto") : narrowW(a.window);
    s.tableW = a.tw;
    s.tableH = a.th;
    s.rails = a.rails;
    s.shots = a.shots;
    s.fps = a.fps;
    s.guides = guides;
    s.aimPreview = a.aimPreview;
    s.trainer = a.trainer;
    s.stripLines = a.stripLines;
    s.ballR = a.ballR;
    s.feltTolS = a.feltTolS;
    s.feltTolV = a.feltTolV;
    s.manualRect = a.manualRect;
    s.rectX0 = a.rectX0;
    s.rectY0 = a.rectY0;
    s.rectX1 = a.rectX1;
    s.rectY1 = a.rectY1;
    return s;
}

void argsFromSettings(Args& a, bool& guides, const mui::Settings& s) {
    a.window = mui::iniWindowIsAuto(s.window) ? std::wstring() : wideN(s.window);
    a.tw = s.tableW;
    a.th = s.tableH;
    a.rails = s.rails;
    a.shots = s.shots;
    a.fps = s.fps;
    guides = s.guides;
    a.aimPreview = s.aimPreview;
    a.trainer = s.trainer;
    a.stripLines = s.stripLines;
    a.ballR = s.ballR;
    a.feltTolS = s.feltTolS;
    a.feltTolV = s.feltTolV;
    // a.manualRect is deliberately NOT restored across sessions: a rect marked
    // on the previous screen would force itself onto the new one and misalign
    // every guide. The rect values themselves are restored so F10 round-trips.
    a.rectX0 = s.rectX0;
    a.rectY0 = s.rectY0;
    a.rectX1 = s.rectX1;
    a.rectY1 = s.rectY1;
}

// "edit anything" persistence: key=value lines consumed at startup,
// rewritten by F10 after live hotkey tuning.
void applyIni(Args& a, const std::wstring& path) {
    HANDLE f = CreateFileW(path.c_str(), GENERIC_READ, FILE_SHARE_READ, nullptr,
                           OPEN_EXISTING, 0, nullptr);
    if (f == INVALID_HANDLE_VALUE) return;
    // Read the whole file. The old fixed 4096-byte buffer silently dropped
    // everything past it, and because `window` is the first key its value ran
    // to the next NUL — i.e. the REST OF THE FILE — so any saved window title
    // came back as multi-line garbage that matched no window.
    std::string text;
    // GetFileSize, not GetFileSizeEx: LARGE_INTEGER is a union, so a
    // value-initialised one has LowPart as its ACTIVE member and reading
    // QuadPart afterwards is type punning (undefined behaviour in C++, and what
    // the static analysis flags here). The file is capped at 4 MiB, so the high
    // DWORD only has to be zero.
    DWORD hi = 0;
    const DWORD lo = GetFileSize(f, &hi);
    if (lo != INVALID_FILE_SIZE && hi == 0 && lo > 0 && lo < (4u << 20)) {
        text.resize(lo);
        DWORD got = 0;
        if (!ReadFile(f, &text[0], lo, &got, nullptr))
            text.clear();
        else
            text.resize(got);
    }
    CloseHandle(f);
    if (text.empty()) return;

    // Seed from the current args so keys the file does not list keep them.
    mui::Settings s = settingsFromArgs(a, g_visible);
    mui::iniApply(s, text);
    mui::iniClamp(s);
    argsFromSettings(a, g_visible, s);
}

void saveIni() {
    std::wstring path = iniPath();
    HANDLE f = CreateFileW(path.c_str(), GENERIC_WRITE, 0, nullptr,
                           CREATE_ALWAYS, 0, nullptr);
    if (f == INVALID_HANDLE_VALUE) {
        LOGF("[!] cannot write ini");
        return;
    }
    // Built as a std::string, so a long window title cannot overflow anything:
    // the old code formatted into char buf[1024] and then handed snprintf's
    // WOULD-BE length to WriteFile, reading past the end of the buffer.
    const std::string text = mui::iniWrite(settingsFromArgs(g_args, g_visible));
    DWORD wrote = 0;
    if (!WriteFile(f, text.data(), static_cast<DWORD>(text.size()), &wrote,
                   nullptr) ||
        wrote != static_cast<DWORD>(text.size()))
        LOGF("[!] incomplete ini write");
    CloseHandle(f);
    LOGF("[i] settings saved");
}

Args parseArgs() {
    Args a;
    // Settings file FIRST: it provides the session defaults. The command line
    // is then applied on top, so an explicit flag always wins over
    // pool-overlay.ini. applyIni() used to run LAST, which silently discarded
    // every flag the user typed.
    applyIni(a, iniPath());
    int n = 0;
    LPWSTR* v = CommandLineToArgvW(GetCommandLineW(), &n);
    if (!v) return a;
    for (int i = 1; i < n; ++i) {
        std::wstring s = v[i];
        auto next = [&]() -> std::wstring { return (i + 1 < n) ? v[++i] : L""; };
        if (s == L"--window") a.window = next();
        else if (s == L"--table") swscanf(next().c_str(), L"%lfx%lf", &a.tw, &a.th);
        else if (s == L"--rails") a.rails = _wtoi(next().c_str());
        else if (s == L"--shots") a.shots = _wtoi(next().c_str());
        else if (s == L"--fps") a.fps = _wtoi(next().c_str());
        else if (s == L"--ballr") a.ballR = _wtof(next().c_str());
        else if (s == L"--tols") a.feltTolS = _wtof(next().c_str());
        else if (s == L"--tolv") a.feltTolV = _wtof(next().c_str());
        else if (s == L"--no-strip") a.stripLines = false;
        else if (s == L"--no-aim") a.aimPreview = false;
        else if (s == L"--no-trainer") a.trainer = false;
        else if (s == L"--manual-rect") a.manualRect = true;
        else if (s == L"--rect") {
            std::wstring v = next();
            swscanf(v.c_str(), L"%lf,%lf,%lf,%lf", &a.rectX0, &a.rectY0,
                    &a.rectX1, &a.rectY1);
            a.manualRect = true;
        }
        else if (s == L"--help" || s == L"-h") { printUsage(); ExitProcess(0); }
    }
    LocalFree(v);
    a.rails = std::min(std::max(a.rails, 0), 3);
    a.shots = std::min(std::max(a.shots, 1), 5);
    a.fps = std::min(std::max(a.fps, 2), 30);
    if (a.tw < 200) a.tw = 900;
    if (a.th < 100) a.th = 530;
    return a;
}

HWND findGameWindow(const std::wstring& needleLower) {
    struct Ctx { const std::wstring* needle; HWND best; } ctx{&needleLower, nullptr};
    EnumWindows([](HWND h, LPARAM lp) -> BOOL {
        auto* c = reinterpret_cast<Ctx*>(lp);
        if (!IsWindowVisible(h) || IsIconic(h)) return TRUE;
        wchar_t buf[512] = {};
        if (GetWindowTextW(h, buf, 512) <= 0) return TRUE;
        if (lower(buf).find(*c->needle) != std::wstring::npos) {
            c->best = h;
            return FALSE;
        }
        return TRUE;
    }, reinterpret_cast<LPARAM>(&ctx));
    return ctx.best;
}

// Capture the game client into a pool::Image (RGB8). Prefers PrintWindow
// (captures the window surface itself, so our overlay never appears in it);
// falls back to a screen blit of the client rect, hiding the overlay first.
bool captureClient(HWND hwnd, pool::Image& out) {
    RECT rc;
    if (!GetClientRect(hwnd, &rc)) return false;
    int w = rc.right - rc.left, h = rc.bottom - rc.top;
    if (w < 64 || h < 48) return false;

    HDC wdc = GetWindowDC(hwnd);
    HDC mem = CreateCompatibleDC(wdc);
    HBITMAP bmp = CreateCompatibleBitmap(wdc, w, h);
    HGDIOBJ oldBmp = SelectObject(mem, bmp);

    BOOL ok = PrintWindow(hwnd, mem, PW_CLIENTONLY | PW_RENDERFULLCONTENT);
    if (!ok) {
        ShowWindow(g_ov, SW_HIDE);
        POINT pt{};
        ClientToScreen(hwnd, &pt);
        HDC sdc = GetDC(nullptr);
        ok = BitBlt(mem, 0, 0, w, h, sdc, pt.x, pt.y, SRCCOPY | CAPTUREBLT);
        ReleaseDC(nullptr, sdc);
        ShowWindow(g_ov, SW_SHOWNOACTIVATE);
    }

    if (ok) {
        BITMAPINFO bi{};
        bi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
        bi.bmiHeader.biWidth = w;
        bi.bmiHeader.biHeight = -h;  // top-down rows
        bi.bmiHeader.biPlanes = 1;
        bi.bmiHeader.biBitCount = 24;
        bi.bmiHeader.biCompression = BI_RGB;
        const int stride = ((w * 3 + 3) / 4) * 4;  // 24bpp rows are padded
        std::vector<unsigned char> buf(static_cast<size_t>(stride) * h);
        auto convertBits = [&]() {
            out.w = w;
            out.h = h;
            out.px.resize(static_cast<size_t>(w) * h * 3);
            for (int y = 0; y < h; ++y) {
                const unsigned char* row = &buf[static_cast<size_t>(y) * stride];
                unsigned char* dst = &out.px[static_cast<size_t>(y) * w * 3];
                for (int x = 0; x < w; ++x) {  // BGR -> RGB
                    dst[x * 3 + 0] = row[x * 3 + 2];
                    dst[x * 3 + 1] = row[x * 3 + 1];
                    dst[x * 3 + 2] = row[x * 3 + 0];
                }
            }
        };
        if (GetDIBits(mem, bmp, 0, h, buf.data(), &bi, DIB_RGB_COLORS)) {
            convertBits();
        } else {
            ok = FALSE;
        }
        // GPU-protected windows can render PrintWindow as a black frame:
        // detect it and fall back to a screen blit of the client rect.
        if (ok) {
            long sum = 0;
            long samples = 0;
            // Sample every 16th pixel, all three channels. The old loop kept a
            // 48-byte stride (which lands on the SAME channel every time) and
            // never incremented `samples`, so `samples > 0` was always false
            // and this whole GPU fallback was dead code — a black capture was
            // happily fed to the detector instead.
            for (size_t i = 0; i + 2 < out.px.size(); i += 48) {
                sum += out.px[i] + out.px[i + 1] + out.px[i + 2];
                samples += 3;
            }
            if (samples > 0 && sum / samples < 6) {
                ShowWindow(g_ov, SW_HIDE);
                POINT pt{};
                ClientToScreen(hwnd, &pt);
                HDC sdc = GetDC(nullptr);
                ok = BitBlt(mem, 0, 0, w, h, sdc, pt.x, pt.y, SRCCOPY | CAPTUREBLT);
                ReleaseDC(nullptr, sdc);
                if (ok) {
                    GetDIBits(mem, bmp, 0, h, buf.data(), &bi, DIB_RGB_COLORS);
                    convertBits();
                }
                ShowWindow(g_ov, SW_SHOWNOACTIVATE);
            }
        }
    }

    SelectObject(mem, oldBmp);
    DeleteObject(bmp);
    DeleteDC(mem);
    ReleaseDC(hwnd, wdc);
    return ok != FALSE;
}

// ---- diagnostics: everything goes to pool-overlay.log (no console) ----
static std::wstring g_logPath;

static void LOGF(const char* fmt, ...) {
    // Echo to stdout as well: a console build (or one run from a terminal)
    // shows the diagnostics live, while pool-overlay.log stays the only channel
    // in the normal windowed build. `stdout` can be NULL in a GUI-subsystem
    // process, so it is checked rather than assumed.
    va_list ap;
    if (stdout) {
        va_start(ap, fmt);
        std::vfprintf(stdout, fmt, ap);
        va_end(ap);
        fputc('\n', stdout);
        std::fflush(stdout);
    }
    if (g_logPath.empty()) return;
    FILE* f = _wfopen(g_logPath.c_str(), L"ab");
    if (!f) return;
    va_start(ap, fmt);
    std::vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

// ---- game discovery that works with ANY pool game ----
// A fixed title (menu/ini) does a substring match; auto mode scores every
// 2x2 box downscale. A box average (not point sampling) keeps thin aim lines
// and ball edges visible at half resolution; point sampling aliases them away
// and detection then loses the very features the gates look for.
static pool::Image halfScale(const pool::Image& in) {
    pool::Image out;
    out.w = std::max(64, in.w / 2);
    out.h = std::max(64, in.h / 2);
    out.px.assign(static_cast<size_t>(out.w) * out.h * 3, 0);
    for (int y = 0; y < out.h; ++y) {
        for (int x = 0; x < out.w; ++x) {
            const int sx = std::min(in.w - 1, x * 2);
            const int sy = std::min(in.h - 1, y * 2);
            for (int c = 0; c < 3; ++c) {
                int sum = 0, cnt = 0;
                for (int dy = 0; dy < 2; ++dy)
                    for (int dx = 0; dx < 2; ++dx) {
                        const int px = sx + dx, py = sy + dy;
                        if (px >= in.w || py >= in.h) continue;
                        sum += in.px[(static_cast<size_t>(py) * in.w + px) * 3 + c];
                        ++cnt;
                    }
                out.px[(static_cast<size_t>(y) * out.w + x) * 3 + c] =
                    static_cast<unsigned char>(sum / cnt);
            }
        }
    }
    return out;
}

// Scale every PIXEL-space field of a detection result back to full-res so
// downstream drawing/aim code never knows detection ran downscaled. Logical
// coordinates are scale-free and stay untouched.
static void scaleDetectPx(pool::DetectResult& d, double k) {
    d.feltRect.x0 *= k;
    d.feltRect.y0 *= k;
    d.feltRect.x1 *= k;
    d.feltRect.y1 *= k;
    d.quadPx.tl.x *= k;
    d.quadPx.tl.y *= k;
    d.quadPx.tr.x *= k;
    d.quadPx.tr.y *= k;
    d.quadPx.br.x *= k;
    d.quadPx.br.y *= k;
    d.quadPx.bl.x *= k;
    d.quadPx.bl.y *= k;
    d.ballRPx *= k;
    for (auto& b : d.balls) {
        b.px.x *= k;
        b.px.y *= k;
        b.rPx *= k;
    }
}

// visible window (pool/billiard/snooker keywords first) and capture-probes
// candidates one at a time until a plausible table is found.
static std::vector<std::wstring> g_scanTitles;
static std::vector<HWND> g_scanHwnds;
static std::vector<int> g_scanOrder;  // probe order (score-desc)
static int g_probeCursor = 0;
static HWND g_game = nullptr;
static bool g_running = true;
static bool g_forceScan = false;

static bool excludedWindow(HWND h) {
    wchar_t cls[64] = {};
    GetClassNameW(h, cls, 64);
    if (!wcscmp(cls, L"Progman") || !wcscmp(cls, L"WorkerW") ||
        !wcscmp(cls, L"Shell_TrayWnd") || !wcscmp(cls, L"Shell_SecondaryTrayWnd") ||
        !wcscmp(cls, L"ConsoleWindowClass"))
        return true;
    return (GetWindowLongW(h, GWL_EXSTYLE) & WS_EX_TOOLWINDOW) != 0;
}

static void scanWindows() {
    struct ScanOut { std::vector<std::wstring> titles; std::vector<HWND> hwnds; };
    ScanOut out;
    EnumWindows([](HWND h, LPARAM lp) -> BOOL {
        auto* o = reinterpret_cast<ScanOut*>(lp);
        if (!IsWindowVisible(h) || IsIconic(h)) return TRUE;
        if (h == g_ov) return TRUE;
        if (excludedWindow(h)) return TRUE;
        wchar_t buf[512] = {};
        if (GetWindowTextW(h, buf, 512) <= 0) return TRUE;
        RECT rc{};
        if (!GetClientRect(h, &rc) || rc.right - rc.left < 150 ||
            rc.bottom - rc.top < 100)
            return TRUE;
        o->titles.push_back(buf);
        o->hwnds.push_back(h);
        return TRUE;
    }, reinterpret_cast<LPARAM>(&out));
    if (out.titles.size() > 60) {
        out.titles.resize(60);
        out.hwnds.resize(60);
    }
    g_scanTitles = std::move(out.titles);
    g_scanHwnds = std::move(out.hwnds);
    // probe order: pool-keyword titles first
    std::vector<std::pair<int, int>> scored;  // (index, score)
    for (size_t i = 0; i < g_scanTitles.size(); ++i) {
        std::wstring lt = lower(g_scanTitles[i]);
        int score = 0;
        // The real 8BP client window is titled "8 Ball Pool - <user>".
        // A browser tab whose PAGE TITLE merely mentions the game (a
        // Google search for "8 ball pool" used to score the same and,
        // enumerating first, won the probe — the overlay then bound to
        // Chrome and drew guides over the address bar). The exact client
        // prefix outranks generic keyword containment.
        if (lt.rfind(L"8 ball pool - ", 0) == 0 ||
            lt.rfind(L"8 ball pool-", 0) == 0)
            score = 10;
        else if (lt.find(L"pool") != std::wstring::npos ||
                 lt.find(L"billiard") != std::wstring::npos ||
                 lt.find(L"billar") != std::wstring::npos ||
                 lt.find(L"biliar") != std::wstring::npos ||
                 lt.find(L"8 ball") != std::wstring::npos ||
                 lt.find(L"snooker") != std::wstring::npos ||
                 lt.find(L"بليارد") != std::wstring::npos)
            score = 6;
        else if (lt.find(L"game") != std::wstring::npos ||
                 lt.find(L"لعبة") != std::wstring::npos)
            score = 3;
        scored.push_back({static_cast<int>(i), score});
    }
    std::stable_sort(scored.begin(), scored.end(),
                     [](const auto& a, const auto& b) {
                         return a.second > b.second;
                     });
    g_scanOrder.clear();
    for (const auto& e : scored) g_scanOrder.push_back(e.first);
    g_probeCursor = 0;
}

// Does a capture of this window contain a plausible pool table?
bool probeWindow(HWND h) {
    pool::Image cap;
    if (!captureClient(h, cap)) return false;
    if (cap.w < 220 || cap.h < 130) return false;
    pool::TableSpec t = pool::TableSpec::standard();
    try {
        pool::DetectResult det = pool::detectBalls(cap, {}, t);
        // A live game frame holds many balls and the felt fills most of
        // the window. A browser window showing a page ABOUT the game
        // (search results with the game inset in a screenshot) used to
        // pass with a small inset felt — reject both shapes.
        double capArea = static_cast<double>(cap.w) * cap.h;
        double feltFrac = (det.feltRect.w() * det.feltRect.h()) / capArea;
        if (det.balls.size() < 3) return false;
        if (feltFrac < 0.30) return false;
        return true;
    } catch (...) {
        return false;
    }
}

static HWND findGameWindowAuto() {
    for (int tries = 0; tries < 2; ++tries) {
        if (g_scanHwnds.empty() || g_probeCursor >= (int)g_scanOrder.size()) {
            g_probeCursor = 0;
            return nullptr;  // scan exhausted; caller re-scans periodically
        }
        int idx = g_scanOrder[g_probeCursor++];
        if (idx < 0 || idx >= (int)g_scanHwnds.size()) continue;
        HWND h = g_scanHwnds[idx];
        if (!IsWindow(h)) continue;
        if (probeWindow(h)) return h;
    }
    return nullptr;
}

// ---- settings menu (ImGui-style) bound to the live configuration ----
// Float mirrors bind the pure menu model to the overlay's double/int args;
// sync/apply run once per frame so slider edits act immediately.
static mui::Metrics g_m;
static mui::State g_menu;
static att::Policy g_attach;  // "only work once the game is found" state
static std::vector<mui::Tab> g_tabs;
// Float mirrors of every tunable, bound to the pure menu model. The two-way
// copy against g_args lives in menu_ui.hpp (mui::syncTuning / mui::applyTuning)
// so the ORDER of the copies is unit-tested on every platform — getting it
// wrong is what made every slider in this panel inert.
static mui::Tuning mT;
static int mWinIdx = 0, mPreset = 0;
static int mSaveClicks = 0, mRescanClicks = 0, mExitClicks = 0;
static int g_lastWinIdx = 0, g_lastPreset = 0;
static std::string g_gameLabel = "(no game found yet)";
static const char* kPresets[] = {"8 Ball Pool (900x530)",
                                 "Generic 2:1 (1000x500)",
                                 "Compact (800x400)",
                                 "Snooker-ish (1000x480)"};

static pool::TableSpec g_tbl;

static void rebuildTable() {
    // TableSpec::make re-lays the six pockets for the new field, so a resized
    // table never keeps pockets at the 900x530 positions.
    g_tbl = pool::TableSpec::make(g_args.tw, g_args.th);
}

// Fingerprint of everything a shot recipe depends on: the ball layout
// (positions quantized to a quarter logical unit so detector jitter does not
// invalidate it), the table size, the rail limit and the shot count. The whole
// solver -> advice -> Monte-Carlo chain is deterministic, so an identical
// fingerprint means an identical recipe and the cached one can be reused.
uint64_t recipeKey(const pool::TableSpec& t,
                   const std::vector<pool::Ball>& balls, int cueIdx, int rails,
                   size_t shotCount) {
    auto mix = [](uint64_t h, uint64_t v) {
        return h ^ (v + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2));
    };
    uint64_t h = 1469598103934665603ull;
    h = mix(h, static_cast<uint64_t>(balls.size()));
    h = mix(h, static_cast<uint64_t>(cueIdx));
    h = mix(h, static_cast<uint64_t>(rails));
    h = mix(h, static_cast<uint64_t>(shotCount));
    h = mix(h, static_cast<uint64_t>(std::llround(t.w * 4)));
    h = mix(h, static_cast<uint64_t>(std::llround(t.h * 4)));
    for (const auto& b : balls) {
        h = mix(h, static_cast<uint64_t>(b.id));
        h = mix(h, static_cast<uint64_t>(std::llround(b.pos.x * 4)));
        h = mix(h, static_cast<uint64_t>(std::llround(b.pos.y * 4)));
    }
    return h;
}

static std::vector<std::string> g_winNames;
static std::vector<std::wstring> g_winTitles;
static std::vector<const char*> g_winOpts;

static void rebuildTabs() {
    int keep = g_menu.activeTab;
    g_tabs.clear();
    mui::Tab aim;
    aim.name = "AIM";
    aim.ctrls.push_back({mui::CT_Check, "Show guides", &g_visible});
    aim.ctrls.push_back(
        {mui::CT_Check, "Aim preview while aiming", &g_args.aimPreview});
    aim.ctrls.push_back(
        {mui::CT_Check, "Trainer lines (all balls)", &g_args.trainer});
    aim.ctrls.push_back(
        {mui::CT_Slider, "Rails", nullptr, &mT.rails, nullptr, 0.f, 3.f, nullptr,
         0, "%.0f"});
    aim.ctrls.push_back(
        {mui::CT_Slider, "Shots", nullptr, &mT.shots, nullptr, 1.f, 5.f, nullptr,
         0, "%.0f"});
    g_tabs.push_back(aim);

    mui::Tab det;
    det.name = "DETECT";
    det.ctrls.push_back({mui::CT_Check, "Strip aim line", &g_args.stripLines});
    det.ctrls.push_back({mui::CT_Slider, "Ball radius (0 = auto)", nullptr,
                         &mT.ballR, nullptr, 0.f, 30.f, nullptr, 0, "%.1f"});
    det.ctrls.push_back({mui::CT_Slider, "Felt tolerance S", nullptr, &mT.tolS,
                         nullptr, 0.05f, 0.6f});
    det.ctrls.push_back({mui::CT_Slider, "Felt tolerance V", nullptr, &mT.tolV,
                         nullptr, 0.05f, 0.6f});
    g_tabs.push_back(det);

    mui::Tab tab3;
    tab3.name = "TABLE";
    tab3.ctrls.push_back({mui::CT_Combo, "Preset", nullptr, nullptr, &mPreset,
                          0, 0, kPresets, 4});
    tab3.ctrls.push_back({mui::CT_Check, "Manual table rect", &g_args.manualRect});
    tab3.ctrls.push_back(
        {mui::CT_Slider, "Rect X0", nullptr, &mT.rx0, nullptr, 0.f, 1.f, nullptr,
         0, "%.3f"});
    tab3.ctrls.push_back(
        {mui::CT_Slider, "Rect Y0", nullptr, &mT.ry0, nullptr, 0.f, 1.f, nullptr,
         0, "%.3f"});
    tab3.ctrls.push_back(
        {mui::CT_Slider, "Rect X1", nullptr, &mT.rx1, nullptr, 0.f, 1.f, nullptr,
         0, "%.3f"});
    tab3.ctrls.push_back(
        {mui::CT_Slider, "Rect Y1", nullptr, &mT.ry1, nullptr, 0.f, 1.f, nullptr,
         0, "%.3f"});
    tab3.ctrls.push_back({mui::CT_Slider, "Table width", nullptr, &mT.tableW, nullptr,
                          400.f, 2000.f, nullptr, 0, "%.0f"});
    tab3.ctrls.push_back({mui::CT_Slider, "Table height", nullptr, &mT.tableH,
                          nullptr, 200.f, 1200.f, nullptr, 0, "%.0f"});
    g_tabs.push_back(tab3);

    mui::Tab game;
    game.name = "GAME";
    game.ctrls.push_back({mui::CT_Combo, "Window", nullptr, nullptr, &mWinIdx,
                          0, 0, g_winOpts.data(),
                          static_cast<int>(g_winOpts.size())});
    game.ctrls.push_back({mui::CT_Button, "Refresh window list", nullptr,
                          nullptr, &mRescanClicks});
    game.ctrls.push_back({mui::CT_Label, g_gameLabel.c_str()});
    g_tabs.push_back(game);

    mui::Tab misc;
    misc.name = "MISC";
    misc.ctrls.push_back(
        {mui::CT_Slider, "FPS", nullptr, &mT.fps, nullptr, 4.f, 30.f, nullptr, 0,
         "%.0f"});
    misc.ctrls.push_back({mui::CT_Button, "Save settings", nullptr, nullptr,
                          &mSaveClicks});
    misc.ctrls.push_back(
        {mui::CT_Button, "Exit", nullptr, nullptr, &mExitClicks});
    g_tabs.push_back(misc);

    g_menu.activeTab = keep >= 0 && keep < static_cast<int>(g_tabs.size())
                           ? keep
                           : 0;
}

static void rebuildWindowCombo() {
    g_winNames.clear();
    g_winTitles.clear();
    g_winOpts.clear();
    g_winNames.push_back("Auto-detect (any game)");
    for (const auto& t : g_scanTitles) {
        int wl = WideCharToMultiByte(CP_UTF8, 0, t.c_str(), -1, nullptr, 0,
                                     nullptr, nullptr);
        std::string n(wl > 1 ? wl - 1 : 0, 0);
        if (wl > 1)
            WideCharToMultiByte(CP_UTF8, 0, t.c_str(), -1, n.data(), wl,
                                nullptr, nullptr);
        if (n.size() > 46) n = n.substr(0, 46) + "...";
        g_winTitles.push_back(t);
        g_winNames.push_back(n);
    }
    // The combo box holds `const char*` into g_winNames, so those pointers may
    // only be taken once the vector is COMPLETE. Collecting them during the
    // push_back loop (as before) dangled: growing the vector reallocates and
    // MOVES the strings, and a short title keeps its characters inside the
    // string object (SSO), so the earlier c_str() pointed into freed memory.
    // Every window list with more than a couple of titles hit this.
    g_winOpts.reserve(g_winNames.size());
    for (const auto& n : g_winNames) g_winOpts.push_back(n.c_str());
    // reflect the current selection
    if (g_args.window.empty()) {
        mWinIdx = 0;
    } else {
        mWinIdx = 0;
        for (size_t i = 0; i < g_winTitles.size(); ++i)
            if (g_winTitles[i] == g_args.window) mWinIdx = static_cast<int>(i) + 1;
    }
    g_lastWinIdx = mWinIdx;
    // current-game label (narrowed)
    const std::wstring cur = g_args.window.empty() ? std::wstring(L"(auto-detect)")
                                                   : g_args.window;
    int wl = WideCharToMultiByte(CP_UTF8, 0, cur.c_str(), -1, nullptr, 0,
                                 nullptr, nullptr);
    g_gameLabel = "Current: ";
    if (wl > 1) {
        std::string n(static_cast<size_t>(wl) - 1, 0);
        WideCharToMultiByte(CP_UTF8, 0, cur.c_str(), -1, n.data(), wl, nullptr,
                            nullptr);
        g_gameLabel += n;
    }
    rebuildTabs();
}

// g_args <-> the platform-free mirror model (menu_ui.hpp does the copying).
static mui::TuningArgs tuningFromArgs() {
    mui::TuningArgs t;
    t.ballR = g_args.ballR;
    t.feltTolS = g_args.feltTolS;
    t.feltTolV = g_args.feltTolV;
    t.rectX0 = g_args.rectX0;
    t.rectY0 = g_args.rectY0;
    t.rectX1 = g_args.rectX1;
    t.rectY1 = g_args.rectY1;
    t.fps = g_args.fps;
    t.rails = g_args.rails;
    t.shots = g_args.shots;
    t.tw = g_args.tw;
    t.th = g_args.th;
    return t;
}

static void argsFromTuning(const mui::TuningArgs& t) {
    g_args.ballR = t.ballR;
    g_args.feltTolS = t.feltTolS;
    g_args.feltTolV = t.feltTolV;
    g_args.rectX0 = t.rectX0;
    g_args.rectY0 = t.rectY0;
    g_args.rectX1 = t.rectX1;
    g_args.rectY1 = t.rectY1;
    g_args.fps = t.fps;
    g_args.rails = t.rails;
    g_args.shots = t.shots;
    g_args.tw = t.tw;
    g_args.th = t.th;
}

static void syncMenuFromArgs() { mui::syncTuning(mT, tuningFromArgs()); }

static void applyMenuToArgs() {
    // The preset combo overrides the two table sliders whenever it changes.
    if (mPreset != g_lastPreset) {
        g_lastPreset = mPreset;
        mui::presetSize(mPreset, mT.tableW, mT.tableH);
    }
    mui::TuningArgs t = tuningFromArgs();
    const bool tableChanged = mui::applyTuning(mT, t);
    argsFromTuning(t);
    if (tableChanged) rebuildTable();
    if (mWinIdx != g_lastWinIdx) {
        g_lastWinIdx = mWinIdx;
        if (mWinIdx <= 0 || mWinIdx > static_cast<int>(g_winTitles.size()))
            g_args.window.clear();  // auto
        else
            g_args.window = g_winTitles[static_cast<size_t>(mWinIdx) - 1];
        g_game = nullptr;  // re-resolve the target window
        g_forceScan = true;
    }
}

// GDI renderer of the pure menu model (dark ImGui-2019 look).
static COLORREF kPanel = RGB(26, 28, 33), kTitleBar = RGB(45, 91, 142),
                kTabActive = RGB(55, 90, 127), kTrack = RGB(42, 46, 54),
                kFill = RGB(62, 110, 170), kBox = RGB(18, 20, 24),
                kCheckC = RGB(66, 133, 244), kTextC = RGB(240, 240, 245),
                kDim = RGB(185, 190, 200), kBorder = RGB(70, 75, 85),
                kPop = RGB(32, 35, 41);

static void fillR(HDC dc, const mui::Rect& r, COLORREF c) {
    RECT rc = {static_cast<LONG>(r.x), static_cast<LONG>(r.y),
               static_cast<LONG>(r.x + r.w), static_cast<LONG>(r.y + r.h)};
    HBRUSH b = CreateSolidBrush(c);
    FillRect(dc, &rc, b);
    DeleteObject(b);
}

static void frameR(HDC dc, const mui::Rect& r, COLORREF c) {
    RECT rc = {static_cast<LONG>(r.x), static_cast<LONG>(r.y),
               static_cast<LONG>(r.x + r.w - 1), static_cast<LONG>(r.y + r.h - 1)};
    HBRUSH b = CreateSolidBrush(c);
    FrameRect(dc, &rc, b);
    DeleteObject(b);
}

static void textR(HDC dc, const mui::Rect& r, const wchar_t* t, COLORREF c,
                  UINT flags = DT_SINGLELINE | DT_LEFT | DT_VCENTER) {
    RECT rc = {static_cast<LONG>(r.x), static_cast<LONG>(r.y),
               static_cast<LONG>(r.x + r.w), static_cast<LONG>(r.y + r.h)};
    SetTextColor(dc, c);
    DrawTextW(dc, t, -1, &rc, flags);
}

// UTF-8 -> wide, always NUL-terminated and never past either buffer.
//
// The old one-liner passed the DESTINATION capacity to MultiByteToWideChar with
// a null-terminated source: for any label longer than the buffer the call fails
// and leaves `buf` completely untouched, and every caller here draws straight
// out of a stack array (wlabel[160], wtmp[96], wname[64]) - uninitialized memory
// on screen with no NUL for DrawTextW to stop at. A long window title in the
// GAME combo or a long status line was enough to trigger it.
static wchar_t* widen(const char* s, wchar_t* buf, int cap) {
    if (cap <= 0) return buf;
    buf[0] = 0;
    if (!s) return buf;
    const int need = MultiByteToWideChar(CP_UTF8, 0, s, -1, nullptr, 0);
    if (need <= 0) return buf;  // invalid UTF-8: stay empty rather than guess
    if (need <= cap) {
        MultiByteToWideChar(CP_UTF8, 0, s, -1, buf, cap);
        buf[need - 1] = 0;  // need counts the terminator
        return buf;
    }
    // Too long for buf: convert the whole string, then keep the prefix that
    // fits. (Asking MultiByteToWideChar for only cap-1 SOURCE bytes would read
    // past the end of a short string literal instead.)
    std::wstring w(static_cast<size_t>(need), L'\0');
    if (MultiByteToWideChar(CP_UTF8, 0, s, -1, &w[0], need) <= 0) return buf;
    for (int i = 0; i < cap - 1; ++i) buf[i] = w[static_cast<size_t>(i)];
    buf[cap - 1] = 0;
    return buf;
}

static void drawMenu(HDC dc) {
    if (!g_menu.open || g_tabs.empty()) return;
    static HFONT fUi = CreateFontW(-15, 0, 0, 0, FW_NORMAL, 0, 0, 0,
                                   DEFAULT_CHARSET, OUT_DEFAULT_PRECIS,
                                   CLIP_DEFAULT_PRECIS, CLEARTYPE_QUALITY,
                                   DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
    const mui::Tab& t = g_tabs[static_cast<size_t>(g_menu.activeTab)];
    mui::Rect pr = mui::panelRect(g_m, g_menu, t);
    fillR(dc, pr, kPanel);
    frameR(dc, pr, kBorder);

    mui::Rect tr = mui::titleRect(g_m, g_menu);
    fillR(dc, tr, kTitleBar);
    textR(dc, {tr.x + 12, tr.y, tr.w - 50, tr.h}, L"Settings",
          RGB(255, 255, 255));
    mui::Rect cr = mui::closeRect(g_m, g_menu);
    fillR(dc, cr, RGB(35, 42, 55));
    textR(dc, cr, L"X", RGB(255, 255, 255),
          DT_SINGLELINE | DT_CENTER | DT_VCENTER);

    wchar_t wname[64];
    for (int i = 0; i < static_cast<int>(g_tabs.size()); ++i) {
        mui::Rect r = mui::tabRect(g_m, g_menu, i);
        bool act = i == g_menu.activeTab;
        fillR(dc, r, act ? kTabActive : RGB(36, 39, 46));
        widen(g_tabs[static_cast<size_t>(i)].name, wname, 64);
        textR(dc, r, wname, act ? RGB(255, 255, 255) : kDim,
              DT_SINGLELINE | DT_CENTER | DT_VCENTER);
    }

    HGDIOBJ oldFont = SelectObject(dc, fUi);
    SetBkMode(dc, TRANSPARENT);
    wchar_t wlabel[160], wtmp[96];
    for (int i = 0; i < static_cast<int>(t.ctrls.size()); ++i) {
        const mui::Ctrl& c = t.ctrls[static_cast<size_t>(i)];
        mui::Rect rr = mui::rowRect(g_m, g_menu, i);
        widen(c.label, wlabel, 160);
        if (c.type == mui::CT_Check) {
            mui::Rect box = {rr.x + 2, rr.y + (rr.h - 16) / 2, 16, 16};
            fillR(dc, box, kBox);
            frameR(dc, box, kBorder);
            if (c.bval && *c.bval) {
                HPEN pen = CreatePen(PS_SOLID, 2, kCheckC);
                HGDIOBJ op = SelectObject(dc, pen);
                MoveToEx(dc, static_cast<int>(box.x) + 3,
                         static_cast<int>(box.y) + 8, nullptr);
                LineTo(dc, static_cast<int>(box.x) + 6,
                       static_cast<int>(box.y) + 12);
                LineTo(dc, static_cast<int>(box.x) + 13,
                       static_cast<int>(box.y) + 4);
                SelectObject(dc, op);
                DeleteObject(pen);
            }
            textR(dc, {rr.x + 28, rr.y, rr.w - 30, rr.h}, wlabel, kTextC);
        } else if (c.type == mui::CT_Slider) {
            mui::Rect trk = mui::trackRect(g_m, g_menu, i);
            fillR(dc, trk, kTrack);
            float frac =
                c.fval ? mui::clampf((*c.fval - c.fmin) / (c.fmax - c.fmin),
                                     0.f, 1.f)
                       : 0.f;
            fillR(dc, {trk.x, trk.y, trk.w * frac, trk.h}, kFill);
            char vb[32] = {};
            if (c.fval) std::snprintf(vb, 32, c.fmt, *c.fval);
            textR(dc, trk, widen(vb, wtmp, 96), RGB(255, 255, 255),
                  DT_SINGLELINE | DT_CENTER | DT_VCENTER);
            textR(dc, {trk.x + trk.w + 10, rr.y, rr.w - trk.w - 12, rr.h},
                  wlabel, kDim);
        } else if (c.type == mui::CT_Combo) {
            mui::Rect trk = mui::trackRect(g_m, g_menu, i);
            fillR(dc, trk, kTrack);
            int idx = c.ival ? *c.ival : 0;
            if (idx < 0 || idx >= c.nopt) idx = 0;
            const char* curTxt = c.nopt > 0 ? c.options[idx] : "";
            textR(dc, {trk.x + 8, trk.y, trk.w - 26, trk.h},
                  widen(curTxt, wtmp, 96), kTextC);
            POINT tri[3] = {
                {static_cast<LONG>(trk.x + trk.w - 15),
                 static_cast<LONG>(trk.y + trk.h / 2 - 3)},
                {static_cast<LONG>(trk.x + trk.w - 6),
                 static_cast<LONG>(trk.y + trk.h / 2 - 3)},
                {static_cast<LONG>(trk.x + trk.w - 10.5f),
                 static_cast<LONG>(trk.y + trk.h / 2 + 4)}};
            HBRUSH b = CreateSolidBrush(RGB(215, 220, 230));
            HPEN pn = CreatePen(PS_SOLID, 1, RGB(215, 220, 230));
            HGDIOBJ ob = SelectObject(dc, b);
            HGDIOBJ opn = SelectObject(dc, pn);
            Polygon(dc, tri, 3);
            SelectObject(dc, ob);
            SelectObject(dc, opn);
            DeleteObject(b);
            DeleteObject(pn);
            textR(dc, {trk.x + trk.w + 10, rr.y, rr.w - trk.w - 12, rr.h},
                  wlabel, kDim);
            if (g_menu.comboTab == g_menu.activeTab && g_menu.comboCtrl == i) {
                mui::Rect pop = mui::popRect(g_m, g_menu, i, c.nopt);
                fillR(dc, pop, kPop);
                frameR(dc, pop, kBorder);
                for (int o = 0; o < c.nopt; ++o) {
                    mui::Rect orow = {pop.x, pop.y + o * g_m.rowH, pop.w,
                                      g_m.rowH};
                    textR(dc, {orow.x + 10, orow.y, orow.w - 10, orow.h},
                          widen(c.options[o], wtmp, 96),
                          o == idx ? RGB(120, 180, 255) : kTextC);
                }
            }
        } else if (c.type == mui::CT_Button) {
            mui::Rect br = {rr.x + 2, rr.y + 3, rr.w * 0.72f, rr.h - 6};
            fillR(dc, br, kTabActive);
            textR(dc, br, wlabel, RGB(255, 255, 255),
                  DT_SINGLELINE | DT_CENTER | DT_VCENTER);
        } else {
            textR(dc, {rr.x + 4, rr.y, rr.w, rr.h}, wlabel, kDim);
        }
    }
    SelectObject(dc, oldFont);
}

void fillKey(HDC dc, const RECT& rc) {
    HBRUSH bg = CreateSolidBrush(kKey);
    FillRect(dc, &rc, bg);
    DeleteObject(bg);
}

// Fit the settings panel to the overlay's current client size (see
// mui::fitPanel). Called once per frame, before the mouse hit-testing and the
// drawing, so both work with the same rect.
static void fitMenuToWindow() {
    if (!g_ov || g_tabs.empty()) return;
    RECT rc{};
    if (!GetClientRect(g_ov, &rc)) return;
    const size_t ti = static_cast<size_t>(g_menu.activeTab);
    const mui::Tab* t = ti < g_tabs.size() ? &g_tabs[ti] : nullptr;
    mui::fitPanel(g_m, g_menu, static_cast<float>(rc.right - rc.left),
                  static_cast<float>(rc.bottom - rc.top), t);
}

void clearOverlay() {
    if (!g_ov) return;
    RECT rc;
    GetClientRect(g_ov, &rc);
    HDC dc = beginFrame(rc);
    if (dc) presentFrame(rc);
}

// Draw the best shots' guides in client pixel coordinates. The overlay is
// exactly the game client size, so client coords map 1:1.
static void drawArrow(HDC dc, POINT a, POINT b, COLORREF col, int wdt) {
    HPEN pen = CreatePen(PS_SOLID, wdt, col);
    HGDIOBJ old = SelectObject(dc, pen);
    MoveToEx(dc, a.x, a.y, nullptr);
    LineTo(dc, b.x, b.y);
    double ang = std::atan2(static_cast<double>(b.y - a.y),
                            static_cast<double>(b.x - a.x));
    const double len = std::max(7.0, wdt * 5.0);
    const double spread = 0.42;
    for (double sg : {-spread, spread}) {
        double ex = b.x - len * std::cos(ang + sg);
        double ey = b.y - len * std::sin(ang + sg);
        MoveToEx(dc, b.x, b.y, nullptr);
        LineTo(dc, static_cast<LONG>(ex), static_cast<LONG>(ey));
    }
    SelectObject(dc, old);
    DeleteObject(pen);
}

// Trainer-style drawing (the classic 8BP trainer look):
//   - table border + ball circles,
//   - thin guide lines for EVERY ball's best shot (cue->ghost, ghost->pocket
//     with an arrowhead), ghost rings,
//   - the best 3 shots drawn thick: full cue path incl. cushion bounces,
//     ghost circle, object path, pocket ring and a tangent arrow.
// All mapping goes through the perspective quad when the felt was fitted as
// a trapezoid, so lines land on the drawn table.
void drawGuides(const pool::DetectResult& det, const std::vector<pool::Shot>& shots,
                int topN, HDC dc) {
    if (!g_ov || !dc) return;

    pool::Rect f = det.feltRect;  // same +/-2 shrink detection mapped with
    f.x0 += 2; f.y0 += 2; f.x1 -= 2; f.y1 -= 2;
    const pool::TableSpec& tbl = det.table;
    auto toPx = [&](pool::Vec2 l) -> POINT {
        if (det.hasQuad) {
            pool::Vec2 p = pool::quadLogicalToPx(det.quadPx, l, tbl.w, tbl.h);
            return POINT{static_cast<LONG>(p.x), static_cast<LONG>(p.y)};
        }
        return POINT{static_cast<LONG>(f.x0 + l.x / tbl.w * f.w()),
                     static_cast<LONG>(f.y0 + l.y / tbl.h * f.h())};
    };
    auto scaleW = [&]() {
        return det.hasQuad
                   ? ((det.quadPx.tr.x - det.quadPx.tl.x) +
                      (det.quadPx.br.x - det.quadPx.bl.x)) / 2
                   : f.w();
    };
    const int ballPx = std::max(3, static_cast<int>(tbl.ballR * scaleW() / tbl.w));

    // Every guide pixel stays INSIDE the detected table: with a broken
    // mapping (wrong quad, a forced rect off the felt, a garbage ini value)
    // the trajectory polylines used to run past the game-window edge and
    // across the desktop (real user capture, 8 Ball Pool). The clip is the
    // felt rect - or the quad hull - plus two ball radii so cushion-edge ball
    // circles survive; SaveDC/RestoreDC leave the caller's frame DC state
    // exactly as beginFrame() set it up.
    const int clipSave = SaveDC(dc);
    {
        double cx0 = f.x0, cy0 = f.y0, cx1 = f.x1, cy1 = f.y1;
        if (det.hasQuad) {
            cx0 = std::min(det.quadPx.tl.x, det.quadPx.bl.x);
            cy0 = std::min(det.quadPx.tl.y, det.quadPx.tr.y);
            cx1 = std::max(det.quadPx.tr.x, det.quadPx.br.x);
            cy1 = std::max(det.quadPx.bl.y, det.quadPx.br.y);
        }
        const int cm = 2 * ballPx;
        IntersectClipRect(dc, static_cast<int>(cx0) - cm,
                          static_cast<int>(cy0) - cm,
                          static_cast<int>(cx1) + cm,
                          static_cast<int>(cy1) + cm);
    }

    // Table border (detected felt outline, perspective-corrected).
    {
        HPEN pen = CreatePen(PS_SOLID, 2, RGB(110, 195, 255));
        HGDIOBJ oldPen = SelectObject(dc, pen);
        HGDIOBJ oldBr = SelectObject(dc, GetStockObject(NULL_BRUSH));
        if (det.hasQuad) {
            POINT q[4] = {toPx({0, 0}), toPx({tbl.w, 0}), toPx({tbl.w, tbl.h}),
                          toPx({0, tbl.h})};
            Polygon(dc, q, 4);
        } else {
            Rectangle(dc, static_cast<LONG>(f.x0), static_cast<LONG>(f.y0),
                      static_cast<LONG>(f.x1), static_cast<LONG>(f.y1));
        }
        SelectObject(dc, oldBr);
        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }
    // Ball circles at the detected positions with the detected sizes.
    // Merged cluster blobs report an inflated blob radius, so cap it at the
    // table-scaled ball radius to keep every circle on the actual balls.
    for (const auto& d : det.balls) {
        double rCap = det.ballRPx * 1.30;
        int r = std::max(3, static_cast<int>(std::min(d.rPx, rCap)));
        HPEN pen = CreatePen(
            PS_SOLID, 1, d.kind == "cue" ? RGB(255, 255, 255) : RGB(165, 205, 235));
        HGDIOBJ oldPen = SelectObject(dc, pen);
        HGDIOBJ oldBr = SelectObject(dc, GetStockObject(NULL_BRUSH));
        Ellipse(dc, static_cast<LONG>(d.px.x - r), static_cast<LONG>(d.px.y - r),
                static_cast<LONG>(d.px.x + r), static_cast<LONG>(d.px.y + r));
        SelectObject(dc, oldBr);
        SelectObject(dc, oldPen);
        DeleteObject(pen);
    }

    // Classic trainer lines: the best shot for EVERY object ball, thin.
    // Direct shots preferred over banks, banks over kicks; shots arrive
    // sorted by confidence so the first seen per ball is its best.
    if (g_args.trainer && g_visible && shots.size() >= 1 &&
        det.balls.size() >= 2) {
        auto typeRank = [](const pool::Shot& x) {
            return x.typeName == "direct" ? 0 : (x.typeName == "bank" ? 1 : 2);
        };
        std::map<int, const pool::Shot*> perBall;
        for (const auto& s : shots) {
            auto it = perBall.find(s.objectIdx);
            if (it == perBall.end()) {
                perBall[s.objectIdx] = &s;
                continue;
            }
            if (typeRank(s) < typeRank(*it->second)) it->second = &s;
        }
        const COLORREF cueThin = RGB(205, 230, 255);
        const COLORREF objThin = RGB(255, 215, 80);
        const COLORREF kickThin = RGB(95, 220, 255);
        const COLORREF ringDim = RGB(150, 180, 210);
        for (const auto& kv : perBall) {
            const pool::Shot& s = *kv.second;
            // Cue -> ghost (thin; cyan for kicks).
            for (size_t k = 0; k + 1 < s.cuePath.size(); ++k)
                drawArrow(dc, toPx(s.cuePath[k]), toPx(s.cuePath[k + 1]),
                          s.typeName == "kick" ? kickThin : cueThin, 1);
            // Ghost ring (thin, dim).
            if (s.typeName != "kick") {
                POINT g = toPx(s.ghost);
                HPEN pen = CreatePen(PS_SOLID, 1, ringDim);
                HGDIOBJ oldPen = SelectObject(dc, pen);
                HGDIOBJ oldBr = SelectObject(dc, GetStockObject(NULL_BRUSH));
                Ellipse(dc, g.x - ballPx, g.y - ballPx, g.x + ballPx,
                        g.y + ballPx);
                SelectObject(dc, oldBr);
                SelectObject(dc, oldPen);
                DeleteObject(pen);
            }
            // Ghost -> pocket, arrowhead at the pocket end (thin yellow).
            for (size_t k = 0; k + 1 < s.objPath.size(); ++k) {
                POINT a = toPx(s.objPath[k]), b = toPx(s.objPath[k + 1]);
                if (k + 2 == s.objPath.size()) {
                    drawArrow(dc, a, b, objThin, 1);
                } else {
                    HPEN pen = CreatePen(PS_SOLID, 1, objThin);
                    HGDIOBJ oldPen = SelectObject(dc, pen);
                    MoveToEx(dc, a.x, a.y, nullptr);
                    LineTo(dc, b.x, b.y);
                    SelectObject(dc, oldPen);
                    DeleteObject(pen);
                }
            }
        }
    }

    if (g_visible && shots.size() >= 1 && det.balls.size() >= 1) {
        const int nDraw =
            std::min<int>({topN, 3, static_cast<int>(shots.size())});
        const COLORREF cueCol[3] = {RGB(255, 255, 255), RGB(190, 190, 190),
                                    RGB(130, 130, 130)};
        for (int rank = nDraw - 1; rank >= 0; --rank) {
            const pool::Shot& s = shots[rank];
            const COLORREF col = rank < 3 ? cueCol[rank] : RGB(90, 90, 90);
            const int wdt = rank == 0 ? 3 : 2;
            HPEN pen = CreatePen(PS_SOLID, wdt, col);
            HGDIOBJ oldPen = SelectObject(dc, pen);
            // Cue ball path (through any bounces) to the ghost position.
            for (size_t k = 0; k + 1 < s.cuePath.size(); ++k) {
                POINT a = toPx(s.cuePath[k]), b = toPx(s.cuePath[k + 1]);
                MoveToEx(dc, a.x, a.y, nullptr);
                LineTo(dc, b.x, b.y);
            }
            // Ghost ball outline at contact.
            if (s.typeName != "kick") {
                POINT g = toPx(s.ghost);
                Ellipse(dc, g.x - ballPx, g.y - ballPx, g.x + ballPx, g.y + ballPx);
            }
            // Object ball path to the pocket (yellow).
            HPEN ypen = CreatePen(PS_SOLID, wdt, RGB(255, 255, 0));
            SelectObject(dc, ypen);
            for (size_t k = 0; k + 1 < s.objPath.size(); ++k) {
                POINT a = toPx(s.objPath[k]), b = toPx(s.objPath[k + 1]);
                MoveToEx(dc, a.x, a.y, nullptr);
                LineTo(dc, b.x, b.y);
            }
            if (s.pocketIdx >= 0 && s.pocketIdx < static_cast<int>(tbl.pockets.size())) {
                POINT p = toPx(tbl.pockets[s.pocketIdx].pos);
                HGDIOBJ oldBr = SelectObject(dc, GetStockObject(NULL_BRUSH));
                HPEN rpen = CreatePen(PS_SOLID, 2, RGB(255, 70, 70));
                HGDIOBJ oldPen2 = SelectObject(dc, rpen);
                Ellipse(dc, p.x - 7, p.y - 7, p.x + 7, p.y + 7);
                SelectObject(dc, oldPen2);
                DeleteObject(rpen);
                HBRUSH yb = CreateSolidBrush(RGB(255, 255, 0));
                oldBr = SelectObject(dc, yb);
                Ellipse(dc, p.x - 3, p.y - 3, p.x + 3, p.y + 3);
                SelectObject(dc, oldBr);
                DeleteObject(yb);  // per-shot brush: leaking it exhausts the
                                   // ~10k GDI object budget in minutes
            }
            // Tangent arrow: where the cue ball departs after contact.
            if (s.typeName == "direct") {
                POINT g = toPx(s.ghost);
                const double len = ballPx * 2.6;
                POINT t{g.x + static_cast<LONG>(s.tangentDir.x * len),
                        g.y + static_cast<LONG>(s.tangentDir.y * len)};
                drawArrow(dc, g, t, RGB(220, 235, 255), 1);
            }
            SelectObject(dc, oldPen);
            DeleteObject(pen);
            DeleteObject(ypen);
        }
    }
    RestoreDC(dc, clipSave);
    // NOTE: `dc` is the caller's off-screen memory DC from beginFrame(); it is
    // NOT released here. ReleaseDC() only applies to a DC obtained with
    // GetDC()/GetWindowDC() on that window, so the old ReleaseDC(g_ov, dc)
    // returned a handle it never owned and corrupted the window-DC count every
    // frame (the classic "overlay goes black / GDI handles climb" failure).
}

std::wstring g_status;  // one-line HUD text, updated by the analysis loop

void drawHud(HDC dc, const RECT& crc) {
    if (!g_visible || g_status.empty() || !dc) return;
    RECT rc = crc;
    rc.bottom = rc.top + 22;
    RECT bg = {0, 0, rc.right, rc.bottom};
    HBRUSH br = CreateSolidBrush(RGB(0, 0, 0));
    FillRect(dc, &bg, br);
    DeleteObject(br);
    SetBkMode(dc, TRANSPARENT);
    SetTextColor(dc, RGB(255, 255, 120));
    DrawTextW(dc, g_status.c_str(), -1, &rc,
              DT_SINGLELINE | DT_LEFT | DT_VCENTER);
}

// Live simulation preview: the game's own aim guideline was detected, so show
// what the CURRENT aim will do — every ball's predicted path, the rest
// positions and a pocket flash (yellow = object potted, red = scratch).
void drawSimPreview(const pool::DetectResult& det, const std::vector<pool::Ball>& balls,
                    const pool::SimResult& sim, pool::Vec2 dirPx, HDC dc) {
    if (!g_ov || !dc) return;
    if (g_visible && !sim.final.empty() && balls.size() == sim.final.size()) {
        pool::Rect f = det.feltRect;  // same +/-2 shrink detection mapped with
        f.x0 += 2; f.y0 += 2; f.x1 -= 2; f.y1 -= 2;
        const pool::TableSpec& tbl = det.table;
        auto toPx = [&](pool::Vec2 l) {
            if (det.hasQuad) {
                pool::Vec2 p =
                    pool::quadLogicalToPx(det.quadPx, l, tbl.w, tbl.h);
                return POINT{static_cast<LONG>(p.x), static_cast<LONG>(p.y)};
            }
            return POINT{static_cast<LONG>(f.x0 + l.x / tbl.w * f.w()),
                         static_cast<LONG>(f.y0 + l.y / tbl.h * f.h())};
        };
        const int ballPx =
            std::max(3, static_cast<int>(tbl.ballR * f.w() / tbl.w));
        // Clip to the table like drawGuides(): the aim ray below is
        // deliberately over-long (it must reach any cushion) and without a
        // clip region it paints across the desktop past the game window.
        const int clipSave = SaveDC(dc);
        {
            double cx0 = f.x0, cy0 = f.y0, cx1 = f.x1, cy1 = f.y1;
            if (det.hasQuad) {
                cx0 = std::min(det.quadPx.tl.x, det.quadPx.bl.x);
                cy0 = std::min(det.quadPx.tl.y, det.quadPx.tr.y);
                cx1 = std::max(det.quadPx.tr.x, det.quadPx.br.x);
                cy1 = std::max(det.quadPx.bl.y, det.quadPx.br.y);
            }
            const int cm = 2 * ballPx;
            IntersectClipRect(dc, static_cast<int>(cx0) - cm,
                              static_cast<int>(cy0) - cm,
                              static_cast<int>(cx1) + cm,
                              static_cast<int>(cy1) + cm);
        }
        // Extend the aim ray from the cue ball in pixel space.
        for (size_t i = 0; i < balls.size(); ++i) {
            if (balls[i].id != 0) continue;
            POINT c{static_cast<LONG>(det.balls[i].px.x),
                    static_cast<LONG>(det.balls[i].px.y)};
            const double len = std::hypot(f.w(), f.h());
            HPEN pen = CreatePen(PS_SOLID, 2, RGB(255, 255, 255));
            HGDIOBJ old = SelectObject(dc, pen);
            MoveToEx(dc, c.x, c.y, nullptr);
            LineTo(dc, c.x + static_cast<LONG>(dirPx.x * len),
                   c.y + static_cast<LONG>(dirPx.y * len));
            SelectObject(dc, old);
            DeleteObject(pen);
            break;
        }
        // Predicted paths (thin) + rest positions (hollow rings).
        const COLORREF pal[6] = {RGB(255, 255, 255), RGB(255, 210, 40),
                                 RGB(60, 200, 255),  RGB(120, 255, 120),
                                 RGB(255, 120, 80),  RGB(230, 120, 255)};
        for (size_t i = 0; i < sim.paths.size(); ++i) {
            const COLORREF col = pal[i % 6];
            HPEN pen = CreatePen(PS_SOLID, 1, col);
            HGDIOBJ old = SelectObject(dc, pen);
            for (size_t k = 0; k + 1 < sim.paths[i].size(); ++k) {
                POINT a = toPx(sim.paths[i][k]), b = toPx(sim.paths[i][k + 1]);
                MoveToEx(dc, a.x, a.y, nullptr);
                LineTo(dc, b.x, b.y);
            }
            SelectObject(dc, old);
            DeleteObject(pen);
            if (sim.final[i].active) {
                POINT p = toPx(sim.final[i].pos);
                HPEN ring = CreatePen(PS_SOLID, 1, col);
                HGDIOBJ o2 = SelectObject(dc, ring);
                HGDIOBJ ob = SelectObject(dc, GetStockObject(NULL_BRUSH));
                Ellipse(dc, p.x - 6, p.y - 6, p.x + 6, p.y + 6);
                SelectObject(dc, ob);
                SelectObject(dc, o2);
                DeleteObject(ring);  // one per ball per frame: must be freed
            }
        }
        // Pocket flashes for potted balls.
        for (const auto& e : sim.events) {
            if (e.kind != "pot") continue;
            if (e.other < 0 || e.other >= static_cast<int>(tbl.pockets.size()))
                continue;
            POINT p = toPx(tbl.pockets[e.other].pos);
            HBRUSH br = CreateSolidBrush(e.ball == 0 ? RGB(255, 60, 60)
                                                     : RGB(255, 255, 0));
            HGDIOBJ ob = SelectObject(dc, br);
            Ellipse(dc, p.x - 7, p.y - 7, p.x + 7, p.y + 7);
            SelectObject(dc, ob);
            DeleteObject(br);
        }
        RestoreDC(dc, clipSave);
    }
    // `dc` belongs to the caller's frame (beginFrame), see drawGuides().
}

}  // namespace

int main() {
    // Per-monitor v2: physical pixels on EVERY monitor. Plain
    // SetProcessDPIAware is system-aware — when the game window moves to
    // a monitor with a different scale factor the coordinates get
    // virtualized and the guides draw shifted off the table. Resolved
    // dynamically with explicit types: older MinGW headers lack
    // DPI_AWARENESS_CONTEXT and the function declaration.
    {
        using Ctx = void*;                       // DPI_AWARENESS_CONTEXT
        using SetCtxFn = BOOL(WINAPI*)(Ctx);
        // C casts: MinGW forbids static_cast between integer/pointer and
        // FARPROC, and the FARPROC->function-pointer cast is the classic
        // GetProcAddress idiom.
        Ctx kCtxPerMonitorV2 = (Ctx)(void*)(intptr_t)(-4);  // PER_MONITOR_V2
        SetCtxFn setCtx = (SetCtxFn)(void*)GetProcAddress(
            GetModuleHandleW(L"user32.dll"),
            "SetProcessDpiAwarenessContext");
        if (setCtx && setCtx(kCtxPerMonitorV2)) {
            // per-monitor v2 active
        } else {
            SetProcessDPIAware();
        }
    }
    g_logPath = iniPath();
    g_args = parseArgs();
    if (!g_args.window.empty() && g_args.window.size() > 200) g_args.window.resize(200);

    WNDCLASSW wc{};
    wc.lpfnWndProc = DefWindowProcW;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = L"PoolVisionOverlay";
    wc.hbrBackground = CreateSolidBrush(kKey);
    RegisterClassW(&wc);

    // No WS_EX_TRANSPARENT: the settings menu needs clicks. Click-through
    // elsewhere is restored dynamically every frame (see loop) so the game
    // keeps receiving input unless the cursor is over the panel.
    g_ov = CreateWindowExW(
        WS_EX_LAYERED | WS_EX_TOPMOST | WS_EX_TOOLWINDOW | WS_EX_NOACTIVATE,
        wc.lpszClassName, L"", WS_POPUP, 0, 0, 100, 100, nullptr, nullptr,
        wc.hInstance, nullptr);
    if (!g_ov) {
        MessageBoxW(nullptr, L"Cannot create the overlay window.",
                    L"pool-overlay", MB_ICONERROR);
        return 1;
    }
    SetLayeredWindowAttributes(g_ov, kKey, 0, LWA_COLORKEY);
    ShowWindow(g_ov, SW_SHOWNOACTIVATE);

    // Logical table: pockets follow the (menu-adjustable) custom size.
    rebuildTable();
    rebuildWindowCombo();

    {
        char wbuf[512] = {};
        WideCharToMultiByte(CP_UTF8, 0,
                            g_args.window.empty() ? L"(auto)" : g_args.window.c_str(),
                            -1, wbuf, 512, nullptr, nullptr);
        LOGF("pool-overlay started. window=\"%s\" table=%.0fx%.0f rails=%d "
             "shots=%d fps=%d",
             wbuf, g_args.tw, g_args.th, g_args.rails, g_args.shots,
             g_args.fps);
    }

    int frame = 0;
    bool prevDown = false;
    // Cached shot recipe plus the fingerprint it was computed for. The recipe
    // is the most expensive thing in a frame (a preset sweep plus a 200-shot
    // Monte-Carlo: ~30-70 ms here, and 3 s before the advisor stopped
    // simulating hopeless layouts), so recomputing it on every tick left the
    // message pump stalled long enough for GetAsyncKeyState's & 1 edge bit to
    // be missed — hotkeys were silently dropped. While the player aims the
    // layout is static, so the cache hits and the frame is nearly free.
    uint64_t s_recipeKey = 0;
    bool s_recipeDone = false, s_haveRecipe = false;
    pool::ShotAdvice s_recipe;
    for (;;) {
        MSG msg;
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) return 0;
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        // ---- settings menu, fully mouse-driven (no hotkeys) ----
        if (g_forceScan || frame % 60 == 0) {
            g_forceScan = false;
            scanWindows();
            rebuildWindowCombo();
        }
        {
            // Pull the previous frame's results into the menu mirrors BEFORE
            // reading the mouse. The mirrors are what the sliders write to, so
            // syncing them AFTER the input block (as before) overwrote every
            // drag with the stale g_args value and applyMenuToArgs() then wrote
            // that stale value back — which is why no slider in the panel ever
            // moved anything. Hotkeys below still show up one frame later.
            // Before the mouse is read: a panel that has been clamped into the
            // window is the one the hit test and the drawing will use.
            fitMenuToWindow();
            syncMenuFromArgs();
            bool down = (GetAsyncKeyState(VK_LBUTTON) & 0x8000) != 0;
            POINT mp{};
            GetCursorPos(&mp);
            if (g_ov) ScreenToClient(g_ov, &mp);
            float mx = static_cast<float>(mp.x), my = static_cast<float>(mp.y);
            // The menu exists to tune the game overlay: never hover-capture
            // or take clicks while a known game window exists and is NOT in
            // front (otherwise the panel floats over Explorer/desktop).
            bool menuBlocked =
                (g_game != nullptr && GetForegroundWindow() != g_game);
            // Click-through everywhere except when the cursor hovers the
            // panel (sticky while dragging): the game keeps its input.
            bool sticky = g_menu.draggingPanel || g_menu.dragSlider;
            bool overPanel = false;
            if (!menuBlocked && g_menu.open && !g_menuHidden &&
                !g_tabs.empty()) {
                mui::Rect pr = mui::panelRect(
                    g_m, g_menu, g_tabs[static_cast<size_t>(g_menu.activeTab)]);
                overPanel = pr.contains(mx - 4, my - 4) ||
                            pr.contains(mx + 4, my + 4);
            }
            LONG ex = GetWindowLongW(g_ov, GWL_EXSTYLE);
            LONG want = (overPanel || sticky)
                            ? (ex & ~WS_EX_TRANSPARENT)
                            : (ex | WS_EX_TRANSPARENT);
            if (want != ex) SetWindowLongW(g_ov, GWL_EXSTYLE, want);
            if (down && !prevDown && !g_menuHidden && !menuBlocked) {
                mui::HitResult hr = mui::hitTest(g_m, g_menu, g_tabs, mx, my);
                if (mui::press(g_m, g_menu, g_tabs, mx, my) &&
                    hr.hit == mui::H_Ctrl && hr.ctrl >= 0 &&
                    hr.ctrl < static_cast<int>(
                                  g_tabs[static_cast<size_t>(g_menu.activeTab)]
                                      .ctrls.size())) {
                    const mui::Ctrl& c =
                        g_tabs[static_cast<size_t>(g_menu.activeTab)]
                            .ctrls[static_cast<size_t>(hr.ctrl)];
                    if (c.type == mui::CT_Button) {
                        if (c.ival == &mSaveClicks) saveIni();
                        else if (c.ival == &mRescanClicks) g_forceScan = true;
                        else if (c.ival == &mExitClicks) g_running = false;
                    }
                }
            } else if (down && prevDown) {
                mui::drag(g_m, g_menu, g_tabs, mx, my);
            } else {
                mui::release(g_menu);
            }
            prevDown = down;
            applyMenuToArgs();  // mirrors -> Args (the user's edits land here)
        }
        if (!g_running) break;
        // Live tuning hotkeys ("edit anything"). GetAsyncKeyState is GLOBAL, so
        // these used to fire while the user typed in ANY other window: an "x" in
        // a browser quit the overlay, arrows moved the manual rect, "d" dumped
        // settings. The letter / digit / arrow / bracket keys are now honoured
        // only while the bound game window is in the foreground (which is also
        // the only time the panel is clickable — the overlay is NOACTIVATE, so
        // hovering it does not steal the foreground). Insert, X, F7, F8 and F10
        // stay global so the overlay can always be hidden, configured or quit.
        const bool gameFront = g_game && GetForegroundWindow() == g_game;
        if (GetAsyncKeyState(VK_F10) & 1) saveIni();
        if (GetAsyncKeyState(VK_F7) & 1) {
            g_args.ballR = g_args.ballR > 3.5 ? g_args.ballR - 0.5 : 0;
            g_args.manualRect = false;
            LOGF("[i] ballR=%.1f (0=auto)", g_args.ballR);
        }
        if (GetAsyncKeyState(VK_F8) & 1) {
            g_args.ballR += 0.5;
            LOGF("[i] ballR=%.1f", g_args.ballR);
        }
        if (gameFront) {
            if (GetAsyncKeyState(VK_OEM_4) & 1) {  // '['
                g_args.feltTolV = std::max(0.05, g_args.feltTolV - 0.02);
                LOGF("[i] feltTolV=%.2f", g_args.feltTolV);
            }
            if (GetAsyncKeyState(VK_OEM_6) & 1) {  // ']'
                g_args.feltTolV = std::min(0.60, g_args.feltTolV + 0.02);
                LOGF("[i] feltTolV=%.2f", g_args.feltTolV);
            }
            if (GetAsyncKeyState('A') & 1) {
                g_args.aimPreview = !g_args.aimPreview;
                LOGF("[i] aim preview %s", g_args.aimPreview ? "ON" : "OFF");
            }
            if (GetAsyncKeyState('R') & 1) {
                g_args.manualRect = !g_args.manualRect;
                LOGF("[i] manual rect %s", g_args.manualRect ? "ON" : "OFF");
            }
            if (GetAsyncKeyState(VK_LEFT) & 1) g_args.rectX0 += 0.005;
            if (GetAsyncKeyState(VK_RIGHT) & 1) g_args.rectX0 -= 0.005;
            if (GetAsyncKeyState(VK_UP) & 1) g_args.rectY0 += 0.005;
            if (GetAsyncKeyState(VK_DOWN) & 1) g_args.rectY0 -= 0.005;
            for (int n = '1'; n <= '5'; ++n)
                if (GetAsyncKeyState(n) & 1) {
                    g_args.shots = n - '0';
                    LOGF("[i] shots=%d", g_args.shots);
                }
            if (GetAsyncKeyState('D') & 1) {
                LOGF("[i] dump: ballR=%.1f tolS=%.2f tolV=%.2f strip=%d "
                     "manual=%d rect=[%.3f,%.3f,%.3f,%.3f]",
                     g_args.ballR, g_args.feltTolS, g_args.feltTolV,
                     g_args.stripLines ? 1 : 0, g_args.manualRect ? 1 : 0,
                     g_args.rectX0, g_args.rectY0, g_args.rectX1,
                     g_args.rectY1);
            }
        }
        if (GetAsyncKeyState(VK_INSERT) & 1) {
            g_menuHidden = !g_menuHidden;
            LOGF("[i] UI %s (Insert)", g_menuHidden ? "hidden" : "shown");
        }
        if (GetAsyncKeyState('X') & 1) {
            LOGF("[x] exit (X pressed)");
            saveIni();
            g_running = false;
        }

        if (!g_game || !IsWindow(g_game) || IsIconic(g_game)) {
            g_game = nullptr;
            g_attach = att::Policy{};  // window died: forget the fail streak
            if (!g_args.window.empty()) {
                g_game = findGameWindow(lower(g_args.window));
            } else if (frame % 2 == 0) {
                g_game = findGameWindowAuto();  // one capture probe per tick
            }
            if (g_game)  // the scan probe already said "pool table here"
                g_attach.step(att::Signal{true, true, false});
        }
        // "Only work once the game is found": with no accepted window the
        // layered overlay keeps its creation-origin position and its menu /
        // HUD paint over whatever sits at (0,0) - a file explorer, say, which
        // is exactly the bug report this rule came from. Hide it completely
        // while scanning; the scan above keeps running every other tick.
        static bool s_ovHidden = false;
        if (!g_game && !s_ovHidden) {
            ShowWindow(g_ov, SW_HIDE);
            s_ovHidden = true;
        } else if (g_game && s_ovHidden) {
            ShowWindow(g_ov, SW_SHOWNOACTIVATE);
            s_ovHidden = false;
        }
        // Compose the entire frame in memory, present once (no flicker).
        RECT orc{};
        HDC fdc = nullptr;
        if (g_ov && g_game) {
            GetClientRect(g_ov, &orc);
            fdc = beginFrame(orc);
        }
        HWND game = g_game;
        if (game) {
            RECT rc;
            GetClientRect(game, &rc);
            POINT pt{};
            ClientToScreen(game, &pt);
            // Reposition only when the game rect really changed: a per-frame
            // SetWindowPos churns the DWM and reads as shaking.
            static RECT s_tgt = {};
            static bool s_tgtValid = false;
            RECT tgt = {pt.x, pt.y, pt.x + (rc.right - rc.left),
                        pt.y + (rc.bottom - rc.top)};
            if (!s_tgtValid || tgt.left != s_tgt.left || tgt.top != s_tgt.top ||
                tgt.right != s_tgt.right || tgt.bottom != s_tgt.bottom) {
                SetWindowPos(g_ov, HWND_TOPMOST, tgt.left, tgt.top,
                             tgt.right - tgt.left, tgt.bottom - tgt.top,
                             SWP_NOACTIVATE | SWP_SHOWWINDOW);
                s_tgt = tgt;
                s_tgtValid = true;
            }

            pool::Image cap;
            bool analyzed = false;
            if (GetForegroundWindow() != game) {
                // A BitBlt of an occluded window captures whatever covers
                // it — analysis hallucinated balls out of browser pixels
                // and drew guides over GitHub. Pause while covered.
                g_status = L"game window covered - click it to front";
                g_attach.step(att::Signal{true, false, true});  // no evidence
                if (!g_menu.open && !g_menuHidden) drawHud(fdc, orc);
            } else if (captureClient(game, cap)) {
                try {
                    pool::DetectOptions dopt;
                    dopt.feltTolS = g_args.feltTolS;
                    dopt.feltTolV = g_args.feltTolV;
                    dopt.stripLines = g_args.stripLines;
                    pool::Image work = cap;
                    double ds = 1.0;
                    if (g_halfDet) {
                        work = halfScale(cap);
                        ds = static_cast<double>(cap.w) /
                             static_cast<double>(work.w);
                    }
                    if (g_args.ballR > 1) dopt.forceBallR = g_args.ballR / ds;
                    if (g_args.manualRect && g_args.rectX1 > g_args.rectX0 &&
                        g_args.rectY1 > g_args.rectY0) {
                        dopt.forceRect = pool::Rect{
                            g_args.rectX0 * cap.w / ds, g_args.rectY0 * cap.h / ds,
                            g_args.rectX1 * cap.w / ds, g_args.rectY1 * cap.h / ds};
                        g_lockValid = false;  // manual rect wins over the lock
                    } else if (g_lockValid) {
                        if (cap.w != g_lockW || cap.h != g_lockH) {
                            g_lockValid = false;  // window was resized
                        } else {
                            dopt.forceRect = pool::Rect{
                                g_lockRect.x0 / ds, g_lockRect.y0 / ds,
                                g_lockRect.x1 / ds, g_lockRect.y1 / ds};
                        }
                    }
                    const auto t0 = std::chrono::steady_clock::now();
                    pool::DetectResult det = pool::detectBalls(work, dopt, g_tbl);
                    const double dms = std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() -
                                           t0)
                                           .count();
                    g_detEmaMs = g_detEmaMs <= 0.0
                                     ? dms
                                     : 0.8 * g_detEmaMs + 0.2 * dms;
                    if (!g_halfDet && g_detEmaMs > 45.0)
                        g_halfDet = true;   // full-res cannot sustain the loop
                    else if (g_halfDet && g_detEmaMs < 14.0)
                        g_halfDet = false;  // headroom for full quality again
                    if (ds != 1.0) scaleDetectPx(det, ds);

                    // Lock bookkeeping: adopt the first good felt, keep it,
                    // and only give up after 5 consecutive bad detections.
                    {
                        bool hasCue = false;
                        for (const auto& b : det.balls)
                            if (b.kind == "cue") hasCue = true;
                        bool good = hasCue && det.balls.size() >= 2;
                        // Wrong-window gate: a real game frame has the felt
                        // covering a large fraction of its window. A browser
                        // page about the game yields a small inset felt —
                        // treat it as a failed detection and, after 10 in a
                        // row, drop the binding so the probe re-picks.
                        double capArea =
                            static_cast<double>(cap.w) * cap.h;
                        double feltFrac =
                            (det.feltRect.w() * det.feltRect.h()) / capArea;
                        if (good && feltFrac < 0.30) good = false;
                        // Feed the attach policy from the frame we already
                        // paid for: ~3 s of "no table in sight" (game main
                        // menu, full-screen ad) detaches, so the overlay
                        // hides instead of parking stale guides.
                        if (g_attach.step(att::Signal{true, good, false}) ==
                            att::State::Scanning) {
                            LOGF("[bind] no table for %d frames - detaching",
                                 att::kFailStreak);
                            g_game = nullptr;
                        }
                        if (!good && ++g_badFrames >= 10) {
                            g_badFrames = 0;
                            if (g_game) {
                                LOGF("[bind] release window: implausible "
                                     "table for 10 frames");
                                g_game = nullptr;
                            }
                        } else if (good) {
                            g_badFrames = 0;
                        }
                        if (good && !g_args.manualRect) {
                            if (!g_lockValid) {
                                g_lockRect = det.feltRect;
                                g_lockW = cap.w;
                                g_lockH = cap.h;
                                g_lockFail = 0;
                                g_lockValid = true;
                                LOGF("[lock] table boundary locked: "
                                     "(%.0f,%.0f)-(%.0f,%.0f)",
                                     g_lockRect.x0, g_lockRect.y0,
                                     g_lockRect.x1, g_lockRect.y1);
                            } else {
                                g_lockFail = 0;
                            }
                        } else if (g_lockValid && !good) {
                            if (++g_lockFail >= 5) {
                                g_lockValid = false;
                                LOGF("[lock] boundary unlocked (scene change)");
                            }
                        }
                    }

                    // Temporal stabilization: glide the felt geometry and the
                    // ball positions so the guides stop trembling between
                    // frames. Real moves snap instantly (smooth* helpers).
                    if (game != g_stabGame) {
                        g_stabGame = game;
                        g_stabValid = false;
                        g_stabHasQuad = false;
                        g_stabRPx = 0;
                        g_ballStab.reset();
                    }
                    if (g_stabValid) {
                        det.feltRect = pool::smoothRect(g_stabRect, det.feltRect,
                                                        0.45, 0.03);
                        if (det.hasQuad && g_stabHasQuad)
                            det.quadPx = pool::smoothQuad(g_stabQuad, det.quadPx,
                                                          0.45, 0.03);
                        det.ballRPx = pool::smoothScalar(g_stabRPx, det.ballRPx,
                                                         0.30);
                    }
                    g_stabRect = det.feltRect;
                    if (det.hasQuad) {
                        g_stabQuad = det.quadPx;
                        g_stabHasQuad = true;
                    }
                    g_stabRPx = det.ballRPx;
                    g_stabValid = true;
                    g_ballStab.apply(det.balls, det.ballRPx);
                    std::vector<pool::Ball> balls;
                    int cueIdx = -1;
                    for (size_t i = 0; i < det.balls.size(); ++i) {
                        const auto& d = det.balls[i];
                        pool::Ball b;
                        b.id = d.number;
                        b.kind = d.kind;
                        b.color = d.color;
                        b.pos = d.logical;
                        b.r = det.table.ballR;
                        if (d.kind == "cue" && cueIdx < 0) cueIdx = static_cast<int>(i);
                        balls.push_back(b);
                    }

                    // Live cue stick (angle + pull power) and the 8BP power
                    // slider — both work while the player DRAGS, before any
                    // ball moves.
                    pool::CueStick stick;
                    double powSlider = -1.0;
                    if (cueIdx >= 0)
                        stick = pool::findCueStick(cap, det.balls[cueIdx].px,
                                                   det.ballRPx, det.feltRect);
                    powSlider = pool::findPowerSlider(cap, det.feltRect,
                                                      det.ballRPx);
                    // Aim-aware preview: while the player drags, the game draws
                    // its white guideline — predict the CURRENT aim's outcome
                    // with the physics sim. Idle frames show best-shot guides.
                    bool drewSim = false;
                    int aimPotted = 0;
                    bool aimScratch = false;
                    if (g_args.aimPreview && cueIdx >= 0 && balls.size() >= 2) {
                        std::vector<pool::Vec2> otherPx;
                        for (size_t i = 0; i < det.balls.size(); ++i)
                            if (static_cast<int>(i) != cueIdx)
                                otherPx.push_back(det.balls[i].px);
                        pool::Vec2 dirPx;
                        bool haveDir = pool::estimateAimDirPx(
                            cap, det.balls[cueIdx].px, det.ballRPx, otherPx,
                            dirPx);
                        if (!haveDir && stick.found) {
                            // No game guideline visible: the physical stick
                            // angle is the aim.
                            dirPx = stick.dir;
                            haveDir = true;
                        }
                        if (haveDir) {
                            pool::Vec2 dirL{dirPx.x, dirPx.y};
                            {
                                // Logical aim direction: map two pixel
                                // points through the felt quad (or the rect
                                // affine) and normalize the difference.
                                pool::Vec2 cuePx = det.balls[cueIdx].px;
                                pool::Vec2 tipPx{cuePx.x + dirPx.x * 40.0,
                                                 cuePx.y + dirPx.y * 40.0};
                                auto toLog = [&](pool::Vec2 p) {
                                    if (det.hasQuad)
                                        return pool::quadPxToLogical(
                                            det.quadPx, p, det.table.w,
                                            det.table.h);
                                    pool::Rect fr = det.feltRect;
                                    // Same guard as the trainer: a felt rect a
                                    // few pixels wide would be emptied by the
                                    // shrink and divide by zero below.
                                    if (fr.w() > 4 && fr.h() > 4) {
                                        fr.x0 += 2; fr.y0 += 2;
                                        fr.x1 -= 2; fr.y1 -= 2;
                                    }
                                    if (!(fr.w() > 0) || !(fr.h() > 0))
                                        fr = pool::Rect{
                                            0, 0,
                                            static_cast<double>(cap.w),
                                            static_cast<double>(cap.h)};
                                    return pool::Vec2{
                                        (p.x - fr.x0) / fr.w() * det.table.w,
                                        (p.y - fr.y0) / fr.h() * det.table.h};
                                };
                                dirL = toLog(tipPx) - toLog(cuePx);
                            }
                            dirL = dirL.len() > 1e-12 ? dirL.norm()
                                                      : pool::Vec2{1, 0};
                            // The aim line came from the player (guideline or
                            // cue stick), so the target has to be read off the
                            // line: minPotPower() without a target returns the
                            // lowest power that pots ANY ball, which quoted a
                            // power for a ball the player is not shooting at.
                            const int aimIdx = pool::firstBallOnRay(
                                balls, balls[cueIdx].pos, dirL, cueIdx);
                            const int aimTarget =
                                aimIdx >= 0 ? balls[aimIdx].id : -1;
                            double power = pool::minPotPower(
                                det.table, balls, dirL, 0, 0, aimTarget);
                            if (power < 0) power = 1.0;
                            pool::SimResult sim = pool::simulate(
                                det.table, balls,
                                dirL * (pool::PhysicsParams{}.maxShotSpeed * power),
                                0, 0);
                            drawSimPreview(det, balls, sim, dirPx, fdc);
                            aimPotted = static_cast<int>(sim.potted.size());
                            aimScratch = sim.cueScratch;
                            drewSim = true;
                            if (frame % 24 == 0)
                                LOGF("[aim] deg=%.0f power=%.2f potted=%d "
                                     "scratch=%d",
                                     std::atan2(dirL.y, dirL.x) * 180.0 /
                                         pool::kPi,
                                     power, static_cast<int>(sim.potted.size()),
                                     sim.cueScratch ? 1 : 0);
                        }
                    }
                    std::vector<pool::Shot> shots;
                    pool::ShotAdvice recipe;
                    bool haveRecipe = false;
                    if (!drewSim && cueIdx >= 0 && balls.size() >= 2) {
                        pool::Solver solver(det.table, balls, cueIdx,
                                            pool::SolverOptions{g_args.rails, 80.0, 0.98});
                        shots = solver.allShots();
                        // Hacker recipe: the best EXECUTABLE shot — power,
                        // cue contact point, predicted outcome and the
                        // Monte-Carlo success probability. Recomputed only when
                        // the layout/table/settings fingerprint changes.
                        if (!shots.empty()) {
                            const uint64_t key =
                                recipeKey(det.table, balls, cueIdx,
                                          g_args.rails, shots.size());
                            if (key != s_recipeKey || !s_recipeDone) {
                                s_recipeKey = key;
                                s_recipeDone = true;
                                auto adv = pool::adviseShots(
                                    det.table, balls, shots, cueIdx, 1);
                                s_haveRecipe = !adv.empty();
                                s_recipe = s_haveRecipe ? adv[0]
                                                        : pool::ShotAdvice();
                                if (frame % 24 == 0)
                                    LOGF("[recipe] %s (key %llx)",
                                         s_haveRecipe ? "recomputed" : "none",
                                         static_cast<unsigned long long>(key));
                            }
                            if (s_haveRecipe) {
                                recipe = s_recipe;
                                haveRecipe = true;
                            }
                        }
                    }
                    if (stick.found && cueIdx >= 0) g_guideHold = 3;
                    else if (g_guideHold > 0) --g_guideHold;
                    if (!drewSim && g_visible &&
                        (stick.found ||
                         (g_guideHold > 0 && !g_ballStab.churned())))
                        drawGuides(det, shots, g_args.shots, fdc);
                    else if (!stick.found && g_ballStab.churned())
                        g_guideHold = 0;
                    // Recipe contact dot: WHERE to strike the cue ball.
                    // Side english shifts the dot along the aim
                    // perpendicular; follow/draw shifts it behind/ahead.
                    if (haveRecipe && recipe.shotIdx >= 0 &&
                        recipe.shotIdx < static_cast<int>(shots.size()) &&
                        cueIdx >= 0) {
                        const pool::Shot& rs = shots[recipe.shotIdx];
                        pool::Vec2 d = rs.ghost - det.balls[cueIdx].px;
                        d = d.len() > 1e-9 ? d.norm() : pool::Vec2{1, 0};
                        pool::Vec2 rt{-d.y, d.x};
                        pool::Vec2 cpx =
                            det.balls[cueIdx].px +
                            rt * (recipe.spinS * det.ballRPx) -
                            d * (recipe.spinF * det.ballRPx);
                        double rr = det.ballRPx * 0.35;
                        HBRUSH dot = CreateSolidBrush(RGB(255, 60, 60));
                        RECT rc{static_cast<LONG>(cpx.x - rr),
                                static_cast<LONG>(cpx.y - rr),
                                static_cast<LONG>(cpx.x + rr),
                                static_cast<LONG>(cpx.y + rr)};
                        FillRect(fdc, &rc, dot);
                        DeleteObject(dot);
                    }
                    if (g_visible && analyzed && cueIdx >= 0) {
                        // The table boundary, drawn so the player can SEE
                        // the locked field. While locked, det.feltRect IS
                        // the frozen rect: it never moves with the cue.
                        double fx0 = det.feltRect.x0, fy0 = det.feltRect.y0;
                        double fx1 = det.feltRect.x1, fy1 = det.feltRect.y1;
                        HPEN bpen = CreatePen(PS_SOLID, 2, RGB(255, 214, 64));
                        HPEN bold = static_cast<HPEN>(SelectObject(fdc, bpen));
                        MoveToEx(fdc, static_cast<LONG>(fx0),
                                 static_cast<LONG>(fy0), nullptr);
                        LineTo(fdc, static_cast<LONG>(fx1),
                               static_cast<LONG>(fy0));
                        LineTo(fdc, static_cast<LONG>(fx1),
                               static_cast<LONG>(fy1));
                        LineTo(fdc, static_cast<LONG>(fx0),
                               static_cast<LONG>(fy1));
                        LineTo(fdc, static_cast<LONG>(fx0),
                               static_cast<LONG>(fy0));
                        // corner ticks (12 px, outside each corner)
                        double t = det.ballRPx * 0.9;
                        MoveToEx(fdc, static_cast<LONG>(fx0 - t),
                                 static_cast<LONG>(fy0), nullptr);
                        LineTo(fdc, static_cast<LONG>(fx0),
                               static_cast<LONG>(fy0));
                        MoveToEx(fdc, static_cast<LONG>(fx0),
                                 static_cast<LONG>(fy0 - t), nullptr);
                        LineTo(fdc, static_cast<LONG>(fx0),
                               static_cast<LONG>(fy0));
                        MoveToEx(fdc, static_cast<LONG>(fx1 + t),
                                 static_cast<LONG>(fy1), nullptr);
                        LineTo(fdc, static_cast<LONG>(fx1),
                               static_cast<LONG>(fy1));
                        MoveToEx(fdc, static_cast<LONG>(fx1),
                                 static_cast<LONG>(fy1 + t), nullptr);
                        LineTo(fdc, static_cast<LONG>(fx1),
                               static_cast<LONG>(fy1));
                        SelectObject(fdc, bold);
                        DeleteObject(bpen);
                    }
                    if (stick.found && cueIdx >= 0) {
                        // Stick hint in client px: aim arrow (cyan) + the
                        // stick butt, so the angle reads even before the
                        // game draws its guideline.
                        // LIVE stick arrow, drawn every frame while the
                        // stick is visible: aim direction (cyan) + the
                        // stick butt, so the angle reads continuously
                        // while dragging, even with the sim preview on.
                        POINT cp{static_cast<LONG>(det.balls[cueIdx].px.x),
                                 static_cast<LONG>(det.balls[cueIdx].px.y)};
                        double rr = det.ballRPx;
                        POINT aim{static_cast<LONG>(cp.x + stick.dir.x * rr * 8),
                                  static_cast<LONG>(cp.y + stick.dir.y * rr * 8)};
                        POINT butt{static_cast<LONG>(cp.x - stick.dir.x * rr * 9),
                                   static_cast<LONG>(cp.y - stick.dir.y * rr * 9)};
                        HPEN spen = CreatePen(PS_SOLID, 3, RGB(110, 240, 255));
                        HPEN sold = static_cast<HPEN>(SelectObject(fdc, spen));
                        MoveToEx(fdc, butt.x, butt.y, nullptr);
                        LineTo(fdc, cp.x, cp.y);
                        LineTo(fdc, aim.x, aim.y);
                        double sang = std::atan2(stick.dir.y, stick.dir.x);
                        for (double sg : {-0.45, 0.45}) {
                            MoveToEx(fdc, aim.x, aim.y, nullptr);
                            LineTo(fdc, static_cast<LONG>(aim.x - rr * 2.8 *
                                                          std::cos(sang + sg)),
                                   static_cast<LONG>(aim.y - rr * 2.8 *
                                                     std::sin(sang + sg)));
                        }
                        SelectObject(fdc, sold);
                        DeleteObject(spen);
                    }
                    {
                        double powPct = powSlider >= 0.0
                                            ? powSlider * 100.0
                                            : (stick.found ? stick.power * 100.0
                                                           : -1.0);
                        // Every buffer here is explicitly NUL-terminated and
                        // the HUD line is assembled as a std::wstring.
                        // _snwprintf does NOT terminate when it truncates, and
                        // the old `wcsncat(buf, rbuf, 260 - wcslen(buf) - 1)`
                        // then measured past the end of buf and underflowed the
                        // count into an effectively UNBOUNDED copy (a long
                        // RECIPE tail after a full first line was enough).
                        wchar_t powTxt[16] = {};
                        if (powPct >= 0)
                            _snwprintf(powTxt, 15, L"pow=%.0f%%%s", powPct,
                                       stick.found ? L" S" : L"");
                        else
                            _snwprintf(powTxt, 15, L"pow=--");
                        powTxt[15] = 0;
                        wchar_t aimTxt[16] = {};
                        if (stick.found)
                            _snwprintf(aimTxt, 15, L"aim=%.0f\x00B0",
                                       std::atan2(stick.dir.y, stick.dir.x) *
                                               180.0 / pool::kPi);
                        else
                            _snwprintf(aimTxt, 15, L"aim=--");
                        aimTxt[15] = 0;
                        wchar_t buf[260] = {};
                        _snwprintf(buf, 259,
                                   L"balls=%d shots=%d sim=%s pot=%d%s "
                                   L"| %s %s | R=%.1f tolV=%.2f%s",
                                   static_cast<int>(balls.size()),
                                   static_cast<int>(shots.size()),
                                   drewSim ? L"ON" : L"-",
                                   drewSim ? aimPotted : 0,
                                   drewSim && aimScratch ? L" SCRATCH!" : L"",
                                   aimTxt, powTxt,
                                   g_args.ballR > 1 ? g_args.ballR : det.ballRPx,
                                   g_args.feltTolV,
                                   g_args.manualRect ? L" [MAN]" : L"");
                        buf[259] = 0;
                        std::wstring status(buf);
                        if (haveRecipe && recipe.objId >= 0) {
                            wchar_t rbuf[110] = {};
                            _snwprintf(rbuf, 109,
                                       L" | RECIPE b=%d pwr=%.0f%%%hs "
                                       L"PS=%.0f%%%s",
                                       recipe.objId, recipe.power * 100.0,
                                       recipe.spinLabel.c_str(),
                                       recipe.pSuccess * 100.0,
                                       recipe.scratch ? L" SCRATCH!" : L"");
                            rbuf[109] = 0;
                            status += rbuf;  // grows: the recipe is never cut
                        }
                        g_status = status;
                    }
                    if (!g_menu.open && !g_menuHidden) drawHud(fdc, orc);
                    analyzed = true;
                    if (frame % 24 == 0)
                        LOGF("[ok] balls=%d shots=%d best=%s",
                             static_cast<int>(balls.size()),
                             static_cast<int>(shots.size()),
                             shots.empty() ? "-" : shots[0].typeName.c_str());
                } catch (const std::exception& e) {
                    if (++g_badFrames >= 10) {
                        g_badFrames = 0;
                        if (g_game) {
                            LOGF("[bind] release window: detection keeps "
                                 "failing");
                            g_game = nullptr;
                        }
                    }
                    if (frame % 24 == 0) LOGF("[--] %s", e.what());
                    int wl = MultiByteToWideChar(CP_UTF8, 0, e.what(), -1,
                                                 nullptr, 0);
                    if (wl > 1) {
                        std::wstring w(wl - 1, 0);
                        MultiByteToWideChar(CP_UTF8, 0, e.what(), -1, w.data(), wl);
                        g_status = L"[!] " + w;
                    }
                    if (!g_menu.open && !g_menuHidden) drawHud(fdc, orc);
                }
            }
        } else {
            // No game: stay silent. Drawing here is what painted the menu
            // over an unrelated window before the hide-on-scan existed.
            g_status = L"waiting for the game window...";
            if (frame % 60 == 0) {
                char wbuf[512] = {};
                WideCharToMultiByte(
                    CP_UTF8, 0,
                    g_args.window.empty() ? L"(auto-detect any pool game)"
                                          : g_args.window.c_str(),
                    -1, wbuf, 512, nullptr, nullptr);
                LOGF("[--] game window not found (looking for \"%s\")", wbuf);
            }
        }
        // menu last so it draws above the guides — but never over unrelated
        // windows: only when the game window is not known to be covered.
        if (fdc && g_menu.open && !g_menuHidden &&
            !(g_game != nullptr && GetForegroundWindow() != g_game))
            drawMenu(fdc);
        if (fdc) presentFrame(orc);
        ++frame;
        Sleep(1000 / g_args.fps);
    }
    if (g_memBmp) {
        SelectObject(g_memDC, g_memOldBmp);
        DeleteObject(g_memBmp);
    }
    if (g_memDC) DeleteDC(g_memDC);
    LOGF("bye");
    return 0;
}
