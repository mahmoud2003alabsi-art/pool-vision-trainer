// test_jsonw.cpp — the JSON writer behind every --json output: escaping,
// number formatting, nesting, comma placement and the unbalanced-end calls
// that used to pop from empty vectors.
//
// The emitted text is parsed back with a tiny recursive-descent validator so
// the tests check REAL JSON, not just substring luck.
#include "pool/jsonw.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>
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

#define CHECK_EQ(a, b)                                                      \
    do {                                                                    \
        std::string av = (a), bv = (b);                                     \
        if (av != bv) {                                                     \
            std::printf("FAIL %s:%d  [%s] != [%s]\n", __FILE__, __LINE__,   \
                        av.c_str(), bv.c_str());                            \
            ++gFail;                                                        \
        }                                                                   \
    } while (0)

using namespace pool;

// ---- minimal strict JSON validator --------------------------------------
namespace {

struct Parser {
    const std::string& s;
    size_t i = 0;
    bool ok = true;

    explicit Parser(const std::string& text) : s(text) {}

    void ws() {
        while (i < s.size() &&
               (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r'))
            ++i;
    }
    void fail() { ok = false; }

    void value() {
        ws();
        if (i >= s.size()) return fail();
        char c = s[i];
        if (c == '{') return object();
        if (c == '[') return array();
        if (c == '"') return string();
        if (c == 't') return lit("true");
        if (c == 'f') return lit("false");
        if (c == 'n') return lit("null");
        return number();
    }
    // std::string_view instead of `strlen(w)`: same comparison, no C string
    // function to reason about (the static analysis asks for a review of every
    // strlen call site).
    void lit(std::string_view w) {
        if (s.compare(i, w.size(), w) != 0) return fail();
        i += w.size();
    }
    void object() {
        ++i;  // '{'
        ws();
        if (i < s.size() && s[i] == '}') { ++i; return; }
        for (;;) {
            ws();
            if (i >= s.size() || s[i] != '"') return fail();
            string();
            ws();
            if (i >= s.size() || s[i] != ':') return fail();
            ++i;
            value();
            if (!ok) return;
            ws();
            if (i >= s.size()) return fail();
            if (s[i] == ',') { ++i; continue; }
            if (s[i] == '}') { ++i; return; }
            return fail();
        }
    }
    void array() {
        ++i;  // '['
        ws();
        if (i < s.size() && s[i] == ']') { ++i; return; }
        for (;;) {
            value();
            if (!ok) return;
            ws();
            if (i >= s.size()) return fail();
            if (s[i] == ',') { ++i; continue; }
            if (s[i] == ']') { ++i; return; }
            return fail();
        }
    }
    void string() {
        ++i;  // opening quote
        while (i < s.size()) {
            unsigned char c = static_cast<unsigned char>(s[i]);
            if (c == '"') { ++i; return; }
            if (c < 0x20) return fail();  // raw control char: invalid JSON
            if (c == '\\') {
                if (i + 1 >= s.size()) return fail();
                char e = s[++i];
                if (e == '"' || e == '\\' || e == '/' || e == 'b' || e == 'f' ||
                    e == 'n' || e == 'r' || e == 't') {
                    ++i;
                    continue;
                }
                if (e != 'u') return fail();
                for (int k = 0; k < 4; ++k) {
                    if (i + 1 >= s.size()) return fail();
                    char h = s[++i];
                    bool hex = (h >= '0' && h <= '9') || (h >= 'a' && h <= 'f') ||
                               (h >= 'A' && h <= 'F');
                    if (!hex) return fail();
                }
                ++i;
                continue;
            }
            ++i;
        }
        fail();  // unterminated
    }
    void number() {
        size_t st = i;
        if (i < s.size() && (s[i] == '-' || s[i] == '+')) ++i;
        size_t digits = 0;
        while (i < s.size() && s[i] >= '0' && s[i] <= '9') { ++i; ++digits; }
        if (digits == 0) return fail();
        if (i < s.size() && s[i] == '.') {
            ++i;
            size_t frac = 0;
            while (i < s.size() && s[i] >= '0' && s[i] <= '9') { ++i; ++frac; }
            if (frac == 0) return fail();
        }
        if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
            ++i;
            if (i < s.size() && (s[i] == '-' || s[i] == '+')) ++i;
            size_t ex = 0;
            while (i < s.size() && s[i] >= '0' && s[i] <= '9') { ++i; ++ex; }
            if (ex == 0) return fail();
        }
        (void)st;
    }
};

}  // namespace

// True when `text` is exactly one well-formed JSON value with no trailing junk.
static bool isJson(const std::string& text) {
    Parser p(text);
    p.value();
    if (!p.ok) return false;
    p.ws();
    return p.i == text.size();
}

static bool contains(const std::string& hay, const std::string& needle) {
    return hay.find(needle) != std::string::npos;
}

int main() {
    // 1. Escaping: quotes, backslashes, control characters and newlines must
    //    come out escaped, printable ASCII and UTF-8 unchanged.
    CHECK_EQ(jsonEscape("plain"), "plain");
    CHECK_EQ(jsonEscape("say \"hi\""), "say \\\"hi\\\"");
    CHECK_EQ(jsonEscape("c:\\path\\to"), "c:\\\\path\\\\to");
    CHECK_EQ(jsonEscape("a\nb"), "a\\nb");
    CHECK_EQ(jsonEscape("a\rb\tc"), "a\\rb\\tc");
    // Control chars below 0x20 become \u00xx; DEL (0x7f) is printable JSON.
    CHECK_EQ(jsonEscape(std::string("bell") + "\x07" + "del" + "\x7f"),
             std::string("bell\\u0007del") + "\x7f");
    CHECK_EQ(jsonEscape("8 \xd9\x85\xd8\xaa\xd8\xb1"),
             "8 \xd9\x85\xd8\xaa\xd8\xb1");  // UTF-8 passes through
    CHECK(isJson("\"" + jsonEscape(std::string("q\"\\\n\t") + "\x01" + "end") + "\""));

    // 2. Numbers.
    CHECK_EQ(jsonNum(0.0), "0.000");
    CHECK_EQ(jsonNum(1.5, 2), "1.50");
    CHECK_EQ(jsonNum(-12.26, 1), "-12.3");
    CHECK_EQ(jsonNum(1.0 / 3.0, 4), "0.3333");
    CHECK_EQ(jsonNum(NAN), "null");               // NaN is not JSON
    CHECK_EQ(jsonNum(INFINITY), "null");
    CHECK_EQ(jsonNum(-INFINITY), "null");
    // Out-of-range precision must not reach snprintf as a negative/huge width.
    CHECK_EQ(jsonNum(2.6, -3), "3");
    CHECK(isJson(jsonNum(2.5, 99)));
    // A magnitude whose %.*f expansion exceeds the buffer must not be
    // silently truncated into a wrong number (1e300 -> 300+ digits).
    {
        std::string big = jsonNum(1e300, 3);
        CHECK(big.size() < 64);
        CHECK(isJson(big));
        CHECK(std::strtod(big.c_str(), nullptr) > 1e299);
        CHECK(isJson(jsonNum(-2.5e-7, 3)));
        CHECK(isJson(jsonNum(1e18, 6)));
    }
    // Round-trip: every number the writer emits re-parses to the same value
    // within the requested precision.
    for (double v : {0.0, 1e-9, 0.5, 1234.5678, -98765.4321, 1e12, 1e18}) {
        for (int prec : {0, 2, 6}) {
            std::string t = jsonNum(v, prec);
            CHECK(isJson(t));
            double back = std::strtod(t.c_str(), nullptr);
            double scale = std::pow(10.0, prec);
            double want = std::round(v * scale);
            // Rounding mode is the platform's (%.0f of 0.5 -> "0"), so the
            // assertion is about truncation, not about tie rounding: allow one
            // whole unit of the last printed decimal for that. On top of it the
            // tolerance has to scale with the MAGNITUDE - at v*scale = 1e24 one
            // ULP is 1.3e8, and a compiler that constant-folds std::round with
            // MPFR (GCC 15 on ubuntu-latest does) lands on the other neighbour
            // of 1e24 than the runtime product, so a fixed 1.5 failed on a value
            // that re-parsed exactly and passed on GCC 12 and MinGW. Eight ULP
            // is still ~1e-15 relative, orders of magnitude tighter than the
            // truncation this check exists to catch.
            double ulp = std::nextafter(std::fabs(want), INFINITY) - std::fabs(want);
            double tol = 1.5 + 8.0 * ulp;
            double diff = std::fabs(back * scale - want);
            if (!(diff < tol)) {
                std::printf("FAIL %s:%d  jsonNum(%.17g, %d) = \"%s\" re-parses "
                            "to %.17g: diff %.6g, tol %.6g\n",
                            __FILE__, __LINE__, v, prec, t.c_str(), back, diff,
                            tol);
                ++gFail;
            }
        }
    }

    // 3. Vec2 helpers.
    CHECK_EQ(jsonVec2(1.5, -2.25), "[1.50,-2.25]");
    CHECK_EQ(jsonVec2(NAN, 0.0), "[null,0.00]");
    CHECK_EQ(jsonVec2List({}), "[]");
    CHECK_EQ(jsonVec2List({{0, 0}, {10, 20}}), "[[0.00,0.00],[10.00,20.00]]");
    CHECK(isJson(jsonVec2List({{1, 2}, {3, 4}, {5, 6}})));

    // 4. Writer: nesting, commas and keys.
    {
        JsonWriter w;
        w.beginObj();
        w.kv("name", "cue ball");
        w.kvInt("id", 7);
        w.kvBool("potted", true);
        w.kvNum("x", 12.5, 2);
        w.kvRaw("path", jsonVec2List({{1, 2}, {3, 4}}));
        w.beginObj("table");
        w.kvNum("w", 900, 0);
        w.beginArr("pockets");
        w.kvRaw("", jsonVec2(0, 0));
        w.kvRaw("", jsonVec2(900, 450));
        w.endArr();
        w.endObj();
        w.endObj();
        const std::string out = w.str();
        CHECK(isJson(out));
        CHECK(contains(out, "\"name\":\"cue ball\""));
        CHECK(contains(out, "\"id\":7"));
        CHECK(contains(out, "\"potted\":true"));
        CHECK(contains(out, "\"x\":12.50"));
        CHECK(contains(out, "\"path\":[[1.00,2.00],[3.00,4.00]]"));
        CHECK(contains(out, "\"pockets\":[[0.00,0.00],[900.00,450.00]]"));
        // No doubled or trailing commas anywhere.
        CHECK(!contains(out, ",,"));
        CHECK(!contains(out, ",}"));
        CHECK(!contains(out, ",]"));
    }

    // 5. Deep nesting and arrays of objects. A keyed container still needs a
    //    root object around it — `beginObj("key")` emits the key inline.
    {
        JsonWriter w;
        w.beginObj();
        w.beginObj("shots");
        w.beginArr("list");
        for (int i = 0; i < 3; ++i) {
            w.beginObj();
            w.kvInt("i", i);
            w.kvBool("feasible", i != 1);
            w.endObj();
        }
        w.endArr();
        w.endObj();
        w.endObj();
        const std::string out = w.str();
        CHECK(isJson(out));
        CHECK_EQ(out,
                 "{\"shots\":{\"list\":[{\"i\":0,\"feasible\":true},"
                 "{\"i\":1,\"feasible\":false},{\"i\":2,\"feasible\":true}]}}");
    }

    // 6. Keys and values are escaped, so hostile strings cannot break out of
    //    the document.
    {
        JsonWriter w;
        w.beginObj();
        w.kv("we\"ird", "va\\lue\nsecond");
        w.endObj();
        const std::string out = w.str();
        CHECK(isJson(out));
        CHECK_EQ(out, "{\"we\\\"ird\":\"va\\\\lue\\nsecond\"}");
    }

    // 7. Empty containers.
    {
        JsonWriter w;
        w.beginObj();
        w.beginArr("empty");
        w.endArr();
        w.beginObj("obj");
        w.endObj();
        w.endObj();
        CHECK_EQ(w.str(), "{\"empty\":[],\"obj\":{}}");
        CHECK(isJson(w.str()));
    }

    // 8. Unbalanced ends must not corrupt the process or the stream. These
    //    used to pop_back() on EMPTY vectors (undefined behaviour) and to
    //    emit a stray bracket at the top level.
    {
        JsonWriter w;
        w.endObj();
        w.endArr();
        CHECK_EQ(w.str(), "");
        w.beginObj();
        w.endArr();  // wrong kind: ignored, object still open
        w.kvInt("a", 1);
        w.endObj();
        w.endObj();  // extra: ignored
        CHECK_EQ(w.str(), "{\"a\":1}");
        CHECK(isJson(w.str()));
    }
    {
        JsonWriter w;
        w.beginArr();
        w.endObj();  // wrong kind: ignored, array still open
        w.kvInt("", 1);
        w.kvInt("", 2);
        w.endArr();
        CHECK_EQ(w.str(), "[1,2]");
        CHECK(isJson(w.str()));
    }

    if (gFail == 0) std::printf("json writer tests OK\n");
    return gFail == 0 ? 0 : 1;
}
