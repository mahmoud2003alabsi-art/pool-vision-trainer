// HUD text shared by the trainer's annotated image and (later) the overlay.
//
// Kept in its own header so it is testable without a display: tests/test_main.cpp
// checks the exact strings. It used to live inside runAnalyze() as a snprintf
// followed by `line.insert(line.find(" PS"), ...)` - find() returns npos when the
// wording changes, and insert(npos, ...) throws std::out_of_range, i.e. the
// annotated PNG and the JSON report would have been lost after every bit of
// detection and solving work had already been done.
#pragma once

#include <cctype>
#include <cstdio>
#include <string>

namespace pool {

// First word of a spin label, uppercased: "draw + right english" -> "DRAW".
inline std::string spinAbbrev(const std::string& label) {
    std::string s = label.substr(0, label.find(' '));
    for (char& c : s)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

// "PWR 45% DRAW PS 87%" (power and pot success, as percentages). One snprintf,
// nothing to search for and nothing that can throw. No field width: "%2.0f"
// padded single digits to "PWR  0%" and could not align anything anyway, since
// 100% is three characters wide.
inline std::string hudLine(double power01, double pSuccess,
                           const std::string& spinLabel) {
    std::string spin = spinAbbrev(spinLabel);
    if (!spin.empty()) spin += " ";
    char buf[96];
    std::snprintf(buf, sizeof(buf), "PWR %.0f%% %sPS %.0f%%", power01 * 100.0,
                  spin.c_str(), pSuccess * 100.0);
    return buf;
}

}  // namespace pool
