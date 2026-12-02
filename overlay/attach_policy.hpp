#pragma once
// Attach policy for the live overlay: when is a window "the game", and when
// do we let go of it? The rule the overlay follows is "only work once the
// game is found": no accepted window means the layered overlay stays hidden
// instead of painting its menu over whatever sits at its creation origin.
// Pure state machine on purpose - tests/test_menu.cpp runs it on every
// platform while pool_overlay.cpp itself only compiles on Windows.
namespace att {

enum class State { Scanning, Attached };

struct Signal {
    bool windowAlive = false;  // the candidate hwnd is still a window
    bool probeOk = false;      // the last look at it showed a pool table
    bool unknown = false;      // covered / not foreground: no evidence yet
};

// ~3 s at the default 12 Hz loop. Shorter flickers off during shot
// animations and pocket cuts; longer leaves stale guides parked over a
// game's main menu or a full-screen ad.
inline constexpr int kFailStreak = 36;

struct Policy {
    State state = State::Scanning;
    int failStreak = 0;

    // Feed one frame of evidence; returns the new state so the caller can
    // react to the Attached -> Scanning flip (detach and hide).
    State step(const Signal& s) {
        if (state == State::Scanning) {
            if (s.windowAlive && s.probeOk) {
                state = State::Attached;
                failStreak = 0;
            }
            return state;
        }
        if (!s.windowAlive) {
            state = State::Scanning;
            failStreak = 0;
            return state;
        }
        if (!s.unknown) {
            if (s.probeOk)
                failStreak = 0;
            else if (++failStreak >= kFailStreak) {
                state = State::Scanning;
                failStreak = 0;
            }
        }
        return state;
    }
};

}  // namespace att
