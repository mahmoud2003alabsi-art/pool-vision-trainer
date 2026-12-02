// jsonw.cpp — JSON writer implementation.
#include "pool/jsonw.hpp"
#include <cmath>
#include <cstdio>

namespace pool {

std::string jsonEscape(const std::string& s) {
    std::string out;
    for (char ch : s) {
        switch (ch) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", ch);
                    out += buf;
                } else {
                    out += ch;
                }
        }
    }
    return out;
}

std::string jsonNum(double v, int prec) {
    if (!std::isfinite(v)) return "null";
    if (prec < 0) prec = 0;
    if (prec > 17) prec = 17;
    char buf[64];
    // %.*f expands with the magnitude: 1e300 at prec 3 needs ~305 chars, so
    // snprintf would silently TRUNCATE and emit a wrong number (it returned the
    // would-be length, and the buffer kept the first 63 digits). At |v| >= 1e15
    // the requested decimals are below the double's own resolution anyway
    // (ULP is 0.125 at 1e15 and 128 at 1e18), so print 17 significant digits
    // instead: that always re-parses to the exact same double and never exceeds
    // ~25 chars. Every real coordinate in this project is far below the bound,
    // so output for valid data is byte-identical to before.
    if (std::fabs(v) >= 1e15)
        std::snprintf(buf, sizeof(buf), "%.17g", v);
    else
        std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
}

std::string jsonVec2(double x, double y, int prec) {
    return "[" + jsonNum(x, prec) + "," + jsonNum(y, prec) + "]";
}

std::string jsonVec2List(const std::vector<Vec2>& pts, int prec) {
    std::string out = "[";
    for (size_t i = 0; i < pts.size(); ++i) {
        if (i) out += ",";
        out += jsonVec2(pts[i].x, pts[i].y, prec);
    }
    out += "]";
    return out;
}

void JsonWriter::comma_() {
    if (needComma_.empty()) return;
    if (needComma_.back()) os_ << ",";
    needComma_.back() = true;
}

void JsonWriter::key_(const std::string& key) {
    if (!key.empty()) os_ << "\"" << jsonEscape(key) << "\":";
}

JsonWriter& JsonWriter::beginObj(const std::string& key) {
    comma_();
    key_(key);
    os_ << "{";
    isObj_.push_back(true);
    needComma_.push_back(false);
    return *this;
}

JsonWriter& JsonWriter::endObj() {
    // Unbalanced calls used to pop from empty vectors (UB). Ignore them and
    // leave the stream untouched rather than corrupting the process.
    if (needComma_.empty() || !isObj_.back()) return *this;
    os_ << "}";
    isObj_.pop_back();
    needComma_.pop_back();
    return *this;
}

JsonWriter& JsonWriter::beginArr(const std::string& key) {
    comma_();
    key_(key);
    os_ << "[";
    isObj_.push_back(false);
    needComma_.push_back(false);
    return *this;
}

JsonWriter& JsonWriter::endArr() {
    if (needComma_.empty() || isObj_.back()) return *this;  // unbalanced: ignore
    os_ << "]";
    isObj_.pop_back();
    needComma_.pop_back();
    return *this;
}

JsonWriter& JsonWriter::kv(const std::string& key, const std::string& value) {
    comma_();
    key_(key);
    os_ << "\"" << jsonEscape(value) << "\"";
    return *this;
}

JsonWriter& JsonWriter::kv(const std::string& key, const char* value) {
    return kv(key, std::string(value));
}

JsonWriter& JsonWriter::kvNum(const std::string& key, double value, int prec) {
    comma_();
    key_(key);
    os_ << jsonNum(value, prec);
    return *this;
}

JsonWriter& JsonWriter::kvInt(const std::string& key, long long value) {
    comma_();
    key_(key);
    os_ << value;
    return *this;
}

JsonWriter& JsonWriter::kvBool(const std::string& key, bool value) {
    comma_();
    key_(key);
    os_ << (value ? "true" : "false");
    return *this;
}

JsonWriter& JsonWriter::kvRaw(const std::string& key, const std::string& raw) {
    comma_();
    key_(key);
    os_ << raw;
    return *this;
}

}  // namespace pool
