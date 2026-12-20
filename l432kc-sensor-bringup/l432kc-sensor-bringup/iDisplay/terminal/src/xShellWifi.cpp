// xShell's Wi-Fi commands and screen (iWifiSetup). See xShell.h.
#include "xShell.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace idisplay {

namespace {
void appendText(char* out, size_t cap, const char* s) {
    size_t n = strlen(out);
    while (s && *s && n + 1 < cap) out[n++] = *s++;
    out[n] = 0;
}
// An SSID as the terminal can show it: control bytes as '?' (a scan's
// SSID is the access point's bytes; UTF-8 passes as it is).
void appendSsid(char* out, size_t cap, const char* ssid) {
    size_t n = strlen(out);
    for (; *ssid && n + 1 < cap; ++ssid) {
        const uint8_t c = (uint8_t)*ssid;
        out[n++] = c < 0x20 || c == 0x7F ? '?' : (char)c;
    }
    out[n] = 0;
}
void pad(char* out, size_t cap, size_t to) {
    size_t n = strlen(out);
    while (n < to && n + 1 < cap) out[n++] = ' ';
    out[n] = 0;
}
bool printableSsid(const char* s) {
    const size_t n = strlen(s);
    if (n < 1 || n > 32) return false;
    for (size_t i = 0; i < n; ++i)
        if (s[i] < 0x20 || s[i] > 0x7E) return false;
    return true;
}
}  // namespace

bool xShell::wifiAllowed() {
    if (role_ == auth::Role::Admin) return true;
    emitLine("wifi: needs admin");
    return false;
}

void xShell::statusLine(char* out, size_t cap) {
    xWifiStatus st;
    wifi_->status(st);
    out[0] = 0;
    char n[16];
    if (st.accessPoint) {
        appendText(out, cap, st.joined ? "access point " : "access point starting: ");
        appendSsid(out, cap, st.ssid);
        if (st.joined && st.address[0]) { appendText(out, cap, "  "); appendText(out, cap, st.address); }
    } else if (st.joined) {
        appendText(out, cap, "joined ");
        appendSsid(out, cap, st.ssid);
        snprintf(n, sizeof n, "  %d dBm", st.rssi);
        appendText(out, cap, n);
        if (st.address[0]) { appendText(out, cap, "  "); appendText(out, cap, st.address); }
    } else if (st.stored) {
        appendText(out, cap, "not joined (stored: ");
        appendSsid(out, cap, st.ssid);
        appendText(out, cap, ")");
    } else {
        appendText(out, cap, "no network stored");
    }
}

// " 1  home                              -50    1  WPA2"
void xShell::netLine(uint16_t i, char* out, size_t cap, bool marker) {
    out[0] = 0;
    if (i >= netCount_) return;
    const xWifiNetwork& w = nets_[i];
    char n[24];
    if (marker) appendText(out, cap, i == sel_ ? " > " : "   ");
    else { snprintf(n, sizeof n, "%2u  ", (unsigned)(i + 1)); appendText(out, cap, n); }
    const size_t at = strlen(out);
    appendSsid(out, cap, w.ssid);
    pad(out, cap, at + 33);
    snprintf(n, sizeof n, " %4d  %3u  ", w.rssi, (unsigned)w.channel);
    appendText(out, cap, n);
    appendText(out, cap, iWifiSetup::securityName(w.security));
}

bool xShell::startScan(uint32_t nowMs) {
    if (scanRunning_) return true;
    netCount_ = 0;
    netFound_ = -1;
    memset(nets_, 0, sizeof nets_);
    if (!wifi_->startScan()) return false;
    scanRunning_ = true;
    scanAt_ = nowMs;
    return true;
}

void xShell::pollScan(uint32_t nowMs) {
    if (!scanRunning_) return;
    const int r = wifi_->scanResults(nets_, kMaxNets);
    if (r == -2 && nowMs - scanAt_ < kScanTimeoutMs) return;
    scanRunning_ = false;
    netFound_ = r < 0 ? -1 : r;
    netCount_ = (uint8_t)(r < 0 ? 0 : r > kMaxNets ? kMaxNets : r);
    for (uint8_t i = 0; i < kMaxNets; ++i) nets_[i].ssid[32] = 0;
    sel_ = 0;                       // a new list may be in a new order
    if (screen_ == Screen::List) redraw_ = true;
}

void xShell::wifiSave(const char* ssid, const char* pass) {
    if (wifi_->save(ssid, pass)) message("saved: joining ", ssid);
    else message("not saved: the store refused (nothing changed)");
}

// A line out on the prompt, or the screen's message.
void xShell::message(const char* a, const char* b) {
    if (screen_ != Screen::Off) {
        msg_[0] = 0;
        appendText(msg_, sizeof msg_, a);
        appendSsid(msg_, sizeof msg_, b);
        screen_ = Screen::Message;
        redraw_ = true;
        return;
    }
    char line[80] = "";
    appendText(line, sizeof line, a);
    appendSsid(line, sizeof line, b);
    emitLine(line);
}

void xShell::wifiCommand(char** word, uint8_t words, uint32_t nowMs) {
    if (!wifiAllowed()) return;
    const char* sub = words > 1 ? word[1] : "";
    if (words == 1) {
        char st[80];
        statusLine(st, sizeof st);
        emitLine(st);
        return;
    }
    if (strcmp(sub, "scan") == 0 && words == 2) {
        if (!startScan(nowMs)) { emitLine("scan refused (the module isn't ready)"); return; }
        emitLine("scanning...");
        listing_ = Listing::WifiWait;
        return;
    }
    if (strcmp(sub, "join") == 0 && words == 2) {
        ask_ = Ask::WifiSsid;
        return;
    }
    if (strcmp(sub, "join") == 0 && words == 3) {
        char* end = nullptr;
        const long n = strtol(word[2], &end, 10);
        if (end == word[2] || *end || n < 1 || n > netCount_) {
            emitLine(netCount_ ? "no such network in the last scan (wifi scan)" : "scan first (wifi scan)");
            return;
        }
        const xWifiNetwork& w = nets_[n - 1];
        strncpy(wifiSsid_, w.ssid, 32);
        wifiSsid_[32] = 0;
        if (w.security == 0) {
            wifiSave(wifiSsid_, "");
            auth::wipe(wifiSsid_, sizeof wifiSsid_);
            return;
        }
        ask_ = Ask::WifiPass;
        return;
    }
    if (strcmp(sub, "forget") == 0 && words == 2) {
        emitLine(wifi_->forget() ? "forgotten" : "not removed: the store refused");
        return;
    }
    if (strcmp(sub, "setup") == 0 && words == 2) {
        screenOpen(nowMs);
        return;
    }
    if (strcmp(sub, "ap") == 0 && words == 2) {
        char ssid[33] = {0};
        char pass[64] = {0};
        if (!wifi_->startAccessPoint(ssid, pass)) {
            auth::wipe(pass, sizeof pass);
            emitLine("no access point (refused, or the module isn't ready)");
            return;
        }
        ssid[32] = 0;
        pass[63] = 0;
        char line[120] = "";
        appendText(line, sizeof line, "access point starting: ");
        appendSsid(line, sizeof line, ssid);
        appendText(line, sizeof line, pass[0] ? ", password " : ", open");
        appendText(line, sizeof line, pass);
        emitLine(line);
        auth::wipe(pass, sizeof pass);
        auth::wipe(line, sizeof line);
        return;
    }
    if (strcmp(sub, "trace") == 0 && (words == 2 || words == 3)) {
        long n = kTraceLines;
        if (words == 3) {
            char* end = nullptr;
            n = strtol(word[2], &end, 10);
            if (end == word[2] || *end || n < 0 || n > static_cast<long>(kTraceMax)) {
                char line[48];
                snprintf(line, sizeof line, "wifi trace [0..%u]", (unsigned)kTraceMax);
                emitLine(line);
                return;
            }
        }
        if (!wifi_->trace((unsigned)n)) { emitLine("no trace here"); return; }
        char line[64];
        if (n == 0) snprintf(line, sizeof line, "trace off");
        else snprintf(line, sizeof line, "tracing the next %ld socket answers (see log)", n);
        emitLine(line);
        return;
    }
    emitLine("wifi: status, scan, join [n], forget, setup, ap or trace [n]");
}

void xShell::wifiAnswer(char* line) {
    if (ask_ == Ask::WifiSsid) {
        if (line[0] == 0) { emitLine("cancelled"); rest(); return; }
        if (!printableSsid(line)) { emitLine("an SSID is 1 to 32 characters"); rest(); return; }
        strcpy(wifiSsid_, line);
        ask_ = Ask::WifiPass;
        return;
    }
    if (!iWifiSetup::passOk(line)) {
        emitLine("a Wi-Fi password is 8 to 63 characters, or 64 hex digits");
        rest();
        return;
    }
    wifiSave(wifiSsid_, line);
    rest();
}

// ---- the screen

void xShell::screenOpen(uint32_t nowMs) {
    screen_ = Screen::List;
    sel_ = 0;
    lineLen_ = 0;
    esc_ = 0;
    emit("\x1b[2J");
    statusAt_ = nowMs;
    if (!startScan(nowMs)) netFound_ = -1;
    redraw_ = true;
}

void xShell::screenClose() {
    screen_ = Screen::Off;
    redraw_ = false;
    if (listing_ == Listing::Screen) listing_ = Listing::None;
    lineLen_ = 0;
    auth::wipe(line_, sizeof line_);
    auth::wipe(pw_, sizeof pw_);
    auth::wipe(msg_, sizeof msg_);
    emit("\x1b[2J\x1b[H");
}

void xShell::screenDraw() {
    redraw_ = false;
    char st[80];
    statusLine(st, sizeof st);
    uint32_t h = 2166136261u;
    for (const char* c = st; *c; ++c) h = (h ^ (uint8_t)*c) * 16777619u;
    statusSig_ = h;
    emit("\x1b[H");
    listing_ = Listing::Screen;
    listAt_ = 0;
    listEnd_ = 16;      // 3 header rows and 13 below: fits a 24 row terminal
}

bool xShell::screenLine(uint16_t i, char* out, size_t cap) {
    out[0] = 0;
    if (i == 0) { appendText(out, cap, "Wi-Fi setup"); return true; }
    if (i == 1) { statusLine(out, cap); return true; }
    if (i == 2) return true;
    const uint16_t r = (uint16_t)(i - 3);
    switch (screen_) {
    case Screen::List:
        if (scanRunning_) { if (r == 0) appendText(out, cap, "scanning..."); }
        else if (netFound_ < 0) { if (r == 0) appendText(out, cap, "scan failed (r: scan again)"); }
        else if (netCount_ == 0) { if (r == 0) appendText(out, cap, "no networks found"); }
        else if (r == 0) appendText(out, cap, "   SSID                              dBm   ch  security");
        else if (r <= netCount_) netLine((uint16_t)(r - 1), out, cap, true);
        if (r == 12) appendText(out, cap, "Up/Down pick  Enter join  r scan  t type an SSID  f forget  Esc leave");
        return true;
    case Screen::Ssid:
        if (r == 0) { appendText(out, cap, "SSID: "); line_[lineLen_] = 0; appendText(out, cap, line_); appendText(out, cap, "_"); }
        if (r == 2) appendText(out, cap, "Enter next  Esc back");
        return true;
    case Screen::Pass:
        if (r == 0) { appendText(out, cap, "network: "); appendSsid(out, cap, wifiSsid_); }
        if (r == 1) {
            appendText(out, cap, "password: ");
            size_t n = strlen(out);
            for (uint8_t k = 0; k < lineLen_ && n + 2 < cap; ++k) out[n++] = '*';
            out[n++] = '_';
            out[n] = 0;
        }
        if (r == 3) appendText(out, cap, "Enter save and join (empty: an open network)  Esc back");
        return true;
    case Screen::Message:
        if (r == 0) appendText(out, cap, msg_);
        if (r == 2) appendText(out, cap, "any key: back");
        return true;
    default:
        return false;
    }
}

void xShell::screenInput(uint8_t b, uint32_t nowMs) {
    lastCommand_ = nowMs;
    if (esc_ == 1) {
        if (b == '[' || b == 'O') { esc_ = 2; return; }
        esc_ = 0;
        screenKey('E', nowMs);                         // Esc, then this byte
        if (screen_ == Screen::Off) return;
    } else if (esc_ == 2) {
        if (b >= 0x40 && b <= 0x7E) {
            esc_ = 0;
            if (b == 'A') screenKey('U', nowMs);
            else if (b == 'B') screenKey('D', nowMs);
        }
        return;
    }
    if (b == 0x1B) { esc_ = 1; escAt_ = nowMs; return; }
    if (b == '\n' && lastCr_) { lastCr_ = false; return; }
    lastCr_ = b == '\r';
    if (b == '\n') b = '\r';
    if (b == 0x03) { screenClose(); prompt(); return; }    // Ctrl-C
    screenKey((char)b, nowMs);
}

void xShell::screenKey(char k, uint32_t nowMs) {
    switch (screen_) {
    case Screen::List:
        if (k == 'E') { screenClose(); prompt(); return; }
        if (k == 'U' && sel_ > 0) --sel_;
        else if (k == 'D' && sel_ + 1 < netCount_) ++sel_;
        else if (k == 'r' && !scanRunning_) { if (!startScan(nowMs)) netFound_ = -1; }
        else if (k == 't') { screen_ = Screen::Ssid; lineLen_ = 0; }
        else if (k == 'f') message(wifi_->forget() ? "forgotten" : "not removed: the store refused");
        else if (k == '\r' && !scanRunning_ && sel_ < netCount_) {
            strncpy(wifiSsid_, nets_[sel_].ssid, 32);
            wifiSsid_[32] = 0;
            if (nets_[sel_].security == 0) { wifiSave(wifiSsid_, ""); auth::wipe(wifiSsid_, sizeof wifiSsid_); }
            else { screen_ = Screen::Pass; lineLen_ = 0; }
        } else return;
        break;
    case Screen::Ssid:
    case Screen::Pass: {
        const bool pass = screen_ == Screen::Pass;
        if (k == 'E') {
            lineLen_ = 0;
            auth::wipe(line_, sizeof line_);
            auth::wipe(wifiSsid_, sizeof wifiSsid_);
            screen_ = Screen::List;
        } else if (k == 0x08 || k == 0x7F) {
            if (lineLen_ > 0) line_[--lineLen_] = 0;
        } else if (k == '\r') {
            line_[lineLen_] = 0;
            if (!pass) {
                if (lineLen_ == 0) { screen_ = Screen::List; break; }
                strcpy(wifiSsid_, line_);
                lineLen_ = 0;
                auth::wipe(line_, sizeof line_);
                screen_ = Screen::Pass;
            } else {
                const bool ok = iWifiSetup::passOk(line_);
                if (ok) wifiSave(wifiSsid_, line_);
                else message("a Wi-Fi password is 8 to 63 characters, or 64 hex digits");
                lineLen_ = 0;
                auth::wipe(line_, sizeof line_);
                auth::wipe(wifiSsid_, sizeof wifiSsid_);
            }
        } else if (k >= 0x20 && k <= 0x7E && lineLen_ < (pass ? 64 : 32) && lineLen_ < kLine) {
            line_[lineLen_++] = k;
        } else {
            return;
        }
        break;
    }
    case Screen::Message:
        if (k == 'U' || k == 'D') return;
        auth::wipe(msg_, sizeof msg_);
        screen_ = Screen::List;
        break;
    default:
        return;
    }
    redraw_ = true;
}

}  // namespace idisplay
