#pragma once
#include <stddef.h>
#include <stdint.h>

namespace idisplay {

// The user programs xShell's `prog` commands reach (setPrograms()): stored
// programs, an upload, and the one that runs. The application gives one;
// iMicroPython's upy::ProgramConsole is one (its programs are .mpy files).
//
// The shell checks an upload itself (its length and CRC-32 against what
// `prog put` said) before finishUpload(); the store only keeps the bytes.
// An upload is one at a time and comes from the shell's thread; run() and
// stop() only ask the program's thread and return at once.
struct xProgramInfo {
    static constexpr size_t kMaxName = 24;
    char name[kMaxName + 1];
    uint32_t bytes;
};

class iPrograms {
public:
    enum class Result : uint8_t {
        Ok,
        NotFound,      // no such program
        Busy,          // in use (being loaded, a program starting or stopping): try again
        NoSpace,       // too big, or the store is full
        BadName,
        Running,       // run(): a program already runs (stop it first)
        NotRunning,    // stop(): nothing runs
        Failed,        // the store failed
    };
    static const char* resultText(Result r) {
        switch (r) {
            case Result::Ok: return "ok";
            case Result::NotFound: return "no such program";
            case Result::Busy: return "busy: try again";
            case Result::NoSpace: return "no room";
            case Result::BadName: return "a name is 1 to 24 letters, digits, - or _";
            case Result::Running: return "a program runs: prog stop first";
            case Result::NotRunning: return "nothing runs";
            case Result::Failed: return "the store failed";
        }
        return "?";
    }
    // 1..24 of A-Z a-z 0-9 - _ (a file name on any store, no extension).
    static bool validName(const char* s) {
        size_t n = 0;
        for (; s[n] != 0; ++n) {
            const char c = s[n];
            const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                            (c >= '0' && c <= '9') || c == '-' || c == '_';
            if (!ok || n >= xProgramInfo::kMaxName) return false;
        }
        return n > 0;
    }

    virtual ~iPrograms() = default;

    // The i-th stored program (any order, stable while nothing changes).
    virtual bool program(uint16_t i, xProgramInfo& out) = 0;

    virtual Result beginUpload(const char* name, uint32_t bytes) = 0;
    virtual Result uploadData(const uint8_t* data, size_t n) = 0;
    // The bytes checked: the program replaces any of that name, whole.
    virtual Result finishUpload() = 0;
    virtual void cancelUpload() = 0;

    virtual Result remove(const char* name) = 0;
    virtual Result run(const char* name) = 0;
    virtual Result stop() = 0;

    // `prog status`, a line at a time (no line end); false past the last.
    virtual bool statusLine(uint16_t i, char* out, size_t cap) = 0;
};

}  // namespace idisplay
