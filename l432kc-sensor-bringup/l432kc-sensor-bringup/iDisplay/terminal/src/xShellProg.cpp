// xShell's `prog` commands: the stored programs, the running one, and an
// upload as base64 lines. See xShell.h and iPrograms.h.
#include "xShell.h"
#include <stdio.h>
#include <string.h>

namespace idisplay {

namespace {

// CRC-32 as zlib's (reflected 0xEDB88320), kept before the final xor.
uint32_t crcAdd(uint32_t crc, const uint8_t* p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        crc ^= p[i];
        for (int k = 0; k < 8; ++k) crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
    }
    return crc;
}

int b64(char c) {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '+') return 62;
    if (c == '/') return 63;
    return -1;
}

// A line of base64 into out (48 bytes at most for 64 characters). -1: not
// base64 (a length not a multiple of 4, a stray character, padding inside).
// padded: the line ended with '=' (so it must be the last).
int decodeLine(const char* s, size_t len, uint8_t* out, bool& padded) {
    padded = false;
    if (len == 0 || len % 4 != 0) return -1;
    int n = 0;
    for (size_t i = 0; i < len; i += 4) {
        int v[4];
        int pads = 0;
        for (int k = 0; k < 4; ++k) {
            const char c = s[i + k];
            if (c == '=') {
                if (i + 4 != len || k < 2) return -1;   // only in the last group's last two
                v[k] = 0;
                ++pads;
            } else {
                if (pads != 0) return -1;               // "=x"
                v[k] = b64(c);
                if (v[k] < 0) return -1;
            }
        }
        const uint32_t w = (uint32_t)v[0] << 18 | (uint32_t)v[1] << 12 | (uint32_t)v[2] << 6 | (uint32_t)v[3];
        out[n++] = (uint8_t)(w >> 16);
        if (pads < 2) out[n++] = (uint8_t)(w >> 8);
        if (pads < 1) out[n++] = (uint8_t)w;
        if (pads != 0) padded = true;
    }
    return n;
}

bool parseU32(const char* s, uint32_t& out, int base) {
    if (s == nullptr || *s == 0) return false;
    uint64_t v = 0;
    for (; *s; ++s) {
        int d;
        if (*s >= '0' && *s <= '9') d = *s - '0';
        else if (base == 16 && *s >= 'a' && *s <= 'f') d = *s - 'a' + 10;
        else if (base == 16 && *s >= 'A' && *s <= 'F') d = *s - 'A' + 10;
        else return false;
        v = v * (uint64_t)base + (uint64_t)d;
        if (v > 0xFFFFFFFFull) return false;
    }
    out = (uint32_t)v;
    return true;
}

}  // namespace

void xShell::progCommand(char** word, uint8_t words) {
    const char* sub = words >= 2 ? word[1] : "list";
    const bool op = role_ >= auth::Role::Operator;
    const bool admin = role_ == auth::Role::Admin;
    if (strcmp(sub, "list") == 0 && words <= 2) {
        listing_ = Listing::Programs; listAt_ = 0; listEnd_ = 0xFFFF;
        return;
    }
    if (strcmp(sub, "status") == 0 && words == 2) {
        listing_ = Listing::ProgStatus; listAt_ = 0; listEnd_ = 0xFFFF;
        return;
    }
    if (strcmp(sub, "run") == 0 && words == 3) {
        if (!op) { emitLine("prog run: needs operator"); return; }
        if (!iPrograms::validName(word[2])) { emitLine(iPrograms::resultText(iPrograms::Result::BadName)); return; }
        const iPrograms::Result r = programs_->run(word[2]);
        if (r == iPrograms::Result::Ok) emitLine("starting ", word[2], " (prog status)");
        else emitLine("prog run: ", iPrograms::resultText(r));
        return;
    }
    if (strcmp(sub, "stop") == 0 && words == 2) {
        if (!op) { emitLine("prog stop: needs operator"); return; }
        const iPrograms::Result r = programs_->stop();
        if (r == iPrograms::Result::Ok) emitLine("stopping (prog status)");
        else emitLine("prog stop: ", iPrograms::resultText(r));
        return;
    }
    if (strcmp(sub, "rm") == 0 && words == 3) {
        if (!admin) { emitLine("prog rm: needs admin"); return; }
        if (!iPrograms::validName(word[2])) { emitLine(iPrograms::resultText(iPrograms::Result::BadName)); return; }
        const iPrograms::Result r = programs_->remove(word[2]);
        if (r == iPrograms::Result::Ok) emitLine("removed ", word[2]);
        else emitLine("prog rm: ", iPrograms::resultText(r));
        return;
    }
    if (strcmp(sub, "put") == 0 && words == 5) {
        if (!admin) { emitLine("prog put: needs admin"); return; }
        if (!iPrograms::validName(word[2])) { emitLine(iPrograms::resultText(iPrograms::Result::BadName)); return; }
        uint32_t bytes = 0, crc = 0;
        if (!parseU32(word[3], bytes, 10) || bytes == 0) { emitLine("prog put: <bytes> a whole number over 0"); return; }
        if (strlen(word[4]) != 8 || !parseU32(word[4], crc, 16)) { emitLine("prog put: <crc32> 8 hex digits"); return; }
        const iPrograms::Result r = programs_->beginUpload(word[2], bytes);
        if (r != iPrograms::Result::Ok) { emitLine("prog put: ", iPrograms::resultText(r)); return; }
        strncpy(progName_, word[2], xProgramInfo::kMaxName);
        progName_[xProgramInfo::kMaxName] = 0;
        progBytes_ = bytes;
        progCrc_ = crc;
        progGot_ = 0;
        progRunning_ = 0xFFFFFFFFu;
        progAt_ = nowMs_;
        progFailed_ = false;
        progEnded_ = false;
        ask_ = Ask::ProgData;
        emitLine("send the base64 lines, then a line with . (Ctrl-C cancels)");
        return;
    }
    emitLine("prog: list, status, run <name>, stop, put <name> <bytes> <crc32>, rm <name> (help)");
}

void xShell::progFail(const char* why, const char* what) {
    if (progFailed_) return;
    progFailed_ = true;
    if (programs_ != nullptr) programs_->cancelUpload();
    emitLine("upload failed: ", why, what, " (send . or Ctrl-C)");
}

void xShell::progData(const char* line) {
    progAt_ = nowMs_;
    if (strcmp(line, ".") == 0) {
        progEnd();
        return;
    }
    if (progFailed_) return;                    // swallowed until "."
    if (lineLong_) { progFail("a line over 64 characters"); return; }
    if (progEnded_) { progFail("data after the padded line"); return; }
    uint8_t data[kLine / 4 * 3];
    bool padded = false;
    const int n = decodeLine(line, strlen(line), data, padded);
    if (n < 0) { progFail("a line that isn't base64"); return; }
    if (progGot_ + (uint32_t)n > progBytes_) { progFail("more bytes than said"); return; }
    const iPrograms::Result r = programs_->uploadData(data, (size_t)n);
    if (r != iPrograms::Result::Ok) { progFail("", iPrograms::resultText(r)); return; }
    progRunning_ = crcAdd(progRunning_, data, (size_t)n);
    progGot_ += (uint32_t)n;
    progEnded_ = padded;
    char ack[24];
    snprintf(ack, sizeof ack, "ok %lu", (unsigned long)progGot_);
    emitLine(ack);
}

void xShell::progEnd() {
    const bool failed = progFailed_;
    ask_ = Ask::Command;                        // cancel() below mustn't see an upload
    progFailed_ = false;
    if (failed) { emitLine("not saved"); return; }
    if (progGot_ != progBytes_) {
        programs_->cancelUpload();
        char n[48];
        snprintf(n, sizeof n, "%lu bytes of %lu", (unsigned long)progGot_, (unsigned long)progBytes_);
        emitLine("not saved: ", n);
        return;
    }
    if ((progRunning_ ^ 0xFFFFFFFFu) != progCrc_) {
        programs_->cancelUpload();
        emitLine("not saved: the CRC-32 differs");
        return;
    }
    const iPrograms::Result r = programs_->finishUpload();
    if (r != iPrograms::Result::Ok) { emitLine("not saved: ", iPrograms::resultText(r)); return; }
    char n[24];
    snprintf(n, sizeof n, ", %lu bytes", (unsigned long)progGot_);
    emitLine("saved ", progName_, n);
}

bool xShell::progLine(uint16_t i, char* out, size_t cap) {
    if (listing_ == Listing::ProgStatus) return programs_->statusLine(i, out, cap);
    xProgramInfo p;
    if (!programs_->program(i, p)) return false;
    p.name[xProgramInfo::kMaxName] = 0;
    snprintf(out, cap, "%-24s %7lu bytes", p.name, (unsigned long)p.bytes);
    return true;
}

}  // namespace idisplay
