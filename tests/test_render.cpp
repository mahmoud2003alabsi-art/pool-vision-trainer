// test_render.cpp — the annotation drawing layer: the 3x5 bitmap font (every
// letter and digit must have a glyph, because textSize() charges 4 columns for
// any character), text metrics and centering, lines, circles and rectangles,
// and out-of-image clipping.
#include "pool/render.hpp"

#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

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
            std::printf("FAIL %s:%d  %.4f != %.4f\n", __FILE__, __LINE__,   \
                        static_cast<double>(a), static_cast<double>(b));    \
            ++gFail;                                                        \
        }                                                                   \
    } while (0)

using namespace pool;

namespace {

Image blank(int w, int h) {
    Image img;
    img.w = w;
    img.h = h;
    img.px.assign(static_cast<size_t>(w) * h * 3, 0);
    return img;
}

// Number of LIT PIXELS (px is RGB8, three bytes per pixel).
long litCount(const Image& img) {
    long n = 0;
    for (size_t i = 0; i + 2 < img.px.size(); i += 3)
        if (img.px[i] || img.px[i + 1] || img.px[i + 2]) ++n;
    return n;
}

long countColor(const Image& img, const Rgb& c) {
    long n = 0;
    for (size_t i = 0; i + 2 < img.px.size(); i += 3)
        if (img.px[i] == c.r && img.px[i + 1] == c.g && img.px[i + 2] == c.b)
            ++n;
    return n;
}

bool at(const Image& img, int x, int y) {
    if (x < 0 || y < 0 || x >= img.w || y >= img.h) return false;
    size_t i = (static_cast<size_t>(y) * img.w + x) * 3;
    return img.px[i] || img.px[i + 1] || img.px[i + 2];
}

// The rendered bitmap of one character, as a 3x5 bit pattern (row-major).
std::string glyphBitmap(const Image& img, int ox, int oy) {
    std::string bits;
    for (int row = 0; row < 5; ++row)
        for (int col = 0; col < 3; ++col)
            bits += at(img, ox + col, oy + row) ? '1' : '0';
    return bits;
}

std::string renderChar(char c) {
    Image img = blank(8, 8);
    drawText(img, {1, 1}, std::string(1, c), Rgb{255, 255, 255}, 1);
    return glyphBitmap(img, 1, 1);
}

bool bbox(const Image& img, int& x0, int& y0, int& x1, int& y1) {
    x0 = img.w; y0 = img.h; x1 = -1; y1 = -1;
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x)
            if (at(img, x, y)) {
                if (x < x0) x0 = x;
                if (x > x1) x1 = x;
                if (y < y0) y0 = y;
                if (y > y1) y1 = y;
            }
    return x1 >= 0;
}

}  // namespace

int main() {
    const Rgb white{255, 255, 255};

    // 1. Font coverage. The alphabet is complete: J, Q and Z used to be
    //    missing, so a label containing them rendered with blank slots while
    //    textSize() still charged 4 columns for each — letters vanished and
    //    centered text drifted off-center.
    {
        std::set<std::string> seen;
        for (char c = 'A'; c <= 'Z'; ++c) {
            const std::string bits = renderChar(c);
            CHECK(bits.find('1') != std::string::npos);  // non-blank glyph
            seen.insert(bits);
        }
        CHECK(seen.size() == 26);  // no two letters share a bitmap
        for (char c = '0'; c <= '9'; ++c) {
            const std::string bits = renderChar(c);
            CHECK(bits.find('1') != std::string::npos);
            seen.insert(bits);
        }
        CHECK(seen.size() == 36);
        // Digits that appear in shot notes and HUD counters.
        CHECK(renderChar('1').find('1') != std::string::npos);
        CHECK(renderChar('8') == "111" "101" "111" "101" "111");
    }

    // 2. Lowercase folds onto the uppercase font; the space is blank.
    CHECK(renderChar('a') == renderChar('A'));
    CHECK(renderChar('z') == renderChar('Z'));
    CHECK(renderChar(' ').find('1') == std::string::npos);

    // 3. Characters outside the font render blank, never garbage, and never
    //    crash: the annotation layer draws arbitrary notes and labels.
    for (const char* s : {"~", "@", "`", "{", "}", "|", "?", "!", "%"}) {
        Image img = blank(12, 12);
        drawText(img, {1, 1}, s, white, 1);
        if (std::string(s) == "?" || std::string(s) == "!" ||
            std::string(s) == "%")
            CHECK(litCount(img) > 0);  // these ARE in the font
        else
            CHECK(litCount(img) == 0);
    }
    {
        Image img = blank(12, 12);
        drawText(img, {1, 1}, "~@`{}|", white, 1);
        CHECK(litCount(img) == 0);
        // A multi-byte UTF-8 sequence must not crash either (each byte is
        // looked up on its own and simply has no glyph).
        Image img2 = blank(20, 12);
        drawText(img2, {1, 1}, "\xd9\x85\xd8\xaa\xd8\xb1", white, 1);
        CHECK(litCount(img2) == 0);
    }

    // 4. Metrics match what drawText actually advances, so centering is exact.
    CHECK_NEAR(textSize("", 2).x, 0.0, 1e-9);
    CHECK_NEAR(textSize("A", 1).x, 3.0, 1e-9);       // 4 - 1 trailing space
    CHECK_NEAR(textSize("AB", 1).x, 7.0, 1e-9);      // 4*2 - 1
    CHECK_NEAR(textSize("ABC", 2).x, 22.0, 1e-9);    // (4*3-1)*2
    CHECK_NEAR(textSize("ABC", 2).y, 10.0, 1e-9);    // 5 rows * scale
    {
        Image img = blank(60, 20);
        const std::string s = "SHOT 3";
        drawText(img, {0, 0}, s, white, 1);
        int x0, y0, x1, y1;
        CHECK(bbox(img, x0, y0, x1, y1));
        // The drawn width never exceeds the measured width (it is smaller by
        // the blank columns inside the glyphs).
        CHECK(x1 - x0 + 1 <= static_cast<int>(textSize(s, 1).x));
        CHECK(y1 - y0 == 4);  // exactly 5 rows tall
    }

    // 5. drawTextCentered really centers: the drawn bbox is symmetric about
    //    the requested center.
    {
        Image img = blank(80, 20);
        drawTextCentered(img, {40, 10}, "HELLO", white, 2);
        int x0, y0, x1, y1;
        CHECK(bbox(img, x0, y0, x1, y1));
        double cx = (x0 + x1) / 2.0, cy = (y0 + y1) / 2.0;
        CHECK(std::fabs(cx - 40.0) <= 2.0);
        CHECK(std::fabs(cy - 10.0) <= 2.0);
    }

    // 6. Clipping: text, lines and circles drawn off the image must not
    //    write out of bounds or crash (Image::set guards every pixel).
    {
        Image img = blank(20, 20);
        drawText(img, {-15, -15}, "OUTSIDE THE IMAGE", white, 3);
        drawLine(img, {-100, -100}, {200, 200}, white, 4);
        drawCircle(img, {-50, 300}, 40.0, white, 3, true);
        drawRect(img, {-30, -30, 900, 900}, white, 2);
        CHECK(img.px.size() == static_cast<size_t>(20) * 20 * 3);
        CHECK(litCount(img) > 0);  // the diagonal still crosses the image
    }

    // 7. Lines.
    {
        Image img = blank(20, 20);
        drawLine(img, {2, 10}, {17, 10}, white, 1);
        CHECK(at(img, 2, 10) && at(img, 17, 10));
        CHECK(!at(img, 1, 10) && !at(img, 18, 10));
        CHECK(!at(img, 10, 9));  // thick 1 = a single row
        long thin = litCount(img);

        Image img2 = blank(20, 20);
        drawLine(img2, {2, 10}, {17, 10}, white, 3);
        CHECK(at(img2, 10, 9) && at(img2, 10, 11));  // thick 3 = 3 rows
        CHECK(litCount(img2) > thin);

        Image img3 = blank(20, 20);
        drawLine(img3, {2, 10}, {17, 10}, white, 1, true, 3);
        long dashed = litCount(img3);
        CHECK(dashed > 0 && dashed < thin);  // dashes leave gaps

        Image img4 = blank(20, 20);
        drawLine(img4, {5, 5}, {5, 5}, white, 1);  // zero-length: no-op
        CHECK(litCount(img4) == 0);
    }

    // 8. Circles: a filled disc covers ~pi r^2 px, an outline leaves the
    //    center empty.
    {
        Image img = blank(60, 60);
        drawCircle(img, {30, 30}, 10.0, white, 2, true);
        long filled = litCount(img);
        CHECK_NEAR(static_cast<double>(filled), 3.14159265 * 100.0, 25.0);
        CHECK(at(img, 30, 30));
        CHECK(!at(img, 30, 15));  // outside the disc

        Image img2 = blank(60, 60);
        drawCircle(img2, {30, 30}, 10.0, white, 2, false);
        CHECK(!at(img2, 30, 30));          // hollow
        CHECK(at(img2, 30, 20));           // ring pixel
        CHECK(litCount(img2) < filled);
        // A degenerate radius must not loop forever or crash.
        Image img3 = blank(10, 10);
        drawCircle(img3, {5, 5}, 0.0, white, 1, false);
        drawCircle(img3, {5, 5}, -3.0, white, 1, true);
        CHECK(img3.px.size() == 300);
    }

    // 9. Rectangles: all four corners are drawn.
    {
        Image img = blank(40, 30);
        drawRect(img, {5, 5, 34, 24}, white, 1);
        CHECK(at(img, 5, 5) && at(img, 34, 5));
        CHECK(at(img, 5, 24) && at(img, 34, 24));
        CHECK(!at(img, 20, 15));  // hollow inside
    }

    // 10. Only the requested colour is written (the annotator draws several
    //     overlays in different colours onto one image).
    {
        Image img = blank(40, 40);
        Rgb red{255, 0, 0}, green{0, 255, 0};
        drawCircle(img, {10, 10}, 6.0, red, 2, true);
        drawText(img, {22, 8}, "OK", green, 2);
        CHECK(countColor(img, red) > 0);
        CHECK(countColor(img, green) > 0);
        CHECK(countColor(img, red) + countColor(img, green) == litCount(img));
    }

    if (gFail == 0) std::printf("render/font tests OK\n");
    return gFail == 0 ? 0 : 1;
}
