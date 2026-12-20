#pragma once
#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include "iTransport.h"
#include "xHmi.h"
#include "xLogLines.h"
#include "AuthUser.h"
#include "PasswordCheck.h"
#include "UserTable.h"
#include "iUserStore.h"
#include "iWifiSetup.h"
#include "iPrograms.h"

// The receive ring's size. 64 holds what a person types; pasting a
// program's upload lines at 115200 baud while the shell polls every 10 ms
// needs 256 (tools/prog_upload.py waits for each line's answer and needs
// none). It changes xShell's layout: define it the same for the library and
// the application.
#ifndef XSHELL_RX_BYTES
#define XSHELL_RX_BYTES 64
#endif

namespace idisplay {

// Logins for xShell (iAuth's users, shared with the web server). Everything
// is injected; the shell owns none of it.
struct xShellAuth {
    auth::UserTable* users = nullptr;        // the device's table, loaded by the owner
    auth::iUserStore* store = nullptr;       // where changes are saved
    // What loadUsers() said when the owner loaded the table. Only Missing
    // (and an empty table) offers first-admin setup; the default is Failed,
    // so a shell that wasn't told refuses every login.
    auth::iUserStore::Load loaded = auth::iUserStore::Load::Failed;
    uint8_t* scratch = nullptr;              // >= UserTable::kMaxBlob, for saving
    size_t scratchCap = 0;
    auth::RandomFn random = nullptr;         // salts for new passwords
    void* randomCtx = nullptr;
    uint32_t iterations = auth::kDefaultIterations;   // for new passwords
    uint32_t stepIterations = 250;           // PBKDF2 iterations a poll()
    uint32_t idleLogoutMs = 10u * 60u * 1000u;
    auth::Lockout::Config lockout;           // 3 wrong, 30 s doubling to 15 min
    // The table's lock, if another thread (the web server) uses it too;
    // held around each look at the table, never across a poll().
    void (*lock)(void* ctx) = nullptr;
    void (*unlock)(void* ctx) = nullptr;
    void* lockCtx = nullptr;
};

// A command line on a serial terminal, for maintenance: the HMI's tags
// read and its editable fields set by typing, and the log.
//
//   help                 the commands
//   tags                 every tag the HMI shows, its value, and for an
//                        editable field what it may be set to
//   get <tag>            one tag (any the source has)
//   set <tag> <value>    an editable field: a number, on/off text (or 1/0)
//                        for a state, a choice's label (or value)
//   pin <dddd>           unlocks a level, as on the panel
//   lock                 locks again
//   log [n]              the last n lines of the log (10)
//
// set keeps the panel's rules (xHmi::fieldAccepts): only fields the
// layout marks editable, within min..max in whole steps and no more
// decimals than the field shows, a level's PIN first. Three wrong PINs
// lock the shell out for 60 s; an unlock ends unlockTimeoutMs after the
// last command. The shell has its own unlock and lockout, apart from the
// panel's; the PINs are the panel's (xHmi::setPin). Every set goes to the
// panel's audit callback (xHmi::setAudit), from the shell's thread.
//
//   static xShell shell(shellUart, hmi, &logLines, "plant");
//   shell.begin();                                  // attaches to the UART
//   for (;;) { shell.poll(osKernelGetTickCount()); osDelay(10); }    // its own thread
//
// Threads: bytes come in from the UART's interrupt into a 64 byte ring;
// everything else happens in poll(). The shell reads and writes tags from
// its thread while the GUI task reads them from its own, so the tag
// source must allow that (PLCTransport's PlcTagSource does: the registry
// has a lock; give xTagTable setLock()). The HMI's layout and PINs are
// only read (set the PINs before starting either).
//
// Output goes through a 512 byte ring and two 128 byte buffers in turn;
// long listings are written a line at a time as room frees. What doesn't
// fit (a line typed while a listing is going out) is dropped and counted.
// RAM: about 2 KB on an M4 (1976 bytes, the logins' hashing state included).
//
// Logins (setAuth() before begin()): nothing works until a user logs in,
// and what a user may do follows their role instead of the PINs:
//
//   viewer     help, tags, get, log, whoami, passwd, logout
//   operator   + set on fields with no level or the operator's
//   admin      + set on the engineer's fields; user list, user add <name>
//              <role>, user del <name>, user passwd <name>
//
// With nothing stored (loaded Missing, a new device or one after a factory
// reset), the shell asks for the first admin's name and password, typed
// twice: there is no password in the firmware, and the serial cable is the
// proof of presence. Passwords are echoed as stars, never kept (only
// PBKDF2 hashes, iAuth's), and wiped from the line, the receive ring and
// the shell's buffers as soon as they're used. The hashing runs
// stepIterations a poll(), so the thread never stalls (typing waits in the
// ring meanwhile). Three wrong passwords lock logins out (iAuth's Lockout);
// idleLogoutMs without a line logs out. A user removed while logged in is
// logged out at their next command; a role changed takes effect then.
// pin and lock aren't used with logins. Every change to the table is saved
// at once; if the store refuses, the table is loaded back from it.
//
// Wi-Fi (setWifi(), with logins; admin only):
//
//   wifi                 the stored network and the link
//   wifi scan            the networks in range, numbered, strongest first
//   wifi join <n>        the n-th of the last scan; its password asked for
//   wifi join            an SSID typed (spaces allowed), then its password
//   wifi forget          the stored network removed, the link left
//   wifi setup           a full screen: the scan's networks picked with
//                        Up/Down and Enter, r scans again, t types an SSID,
//                        f forgets, Esc (or Ctrl-C) back to the prompt
//
// The password is echoed as stars, checked by WPA2's rule (8..63
// printable, or 64 hex digits; empty for an open network), handed to
// iWifiSetup::save() and wiped from the shell. The device stores it as it
// must to join (see the application's store). Typed SSIDs are printable
// ASCII; a scan's may be anything (shown with control bytes as '?'). The
// screen is drawn with VT100 sequences (ESC[2J, ESC[H) a line at a time as
// the output ring frees, again on each key; it looks at the status every
// 2 s and redraws if it changed. A lone Esc counts after 50 ms without the
// rest of an arrow's sequence. A scan not answered in kScanTimeoutMs
// counts as failed. About 400 bytes of RAM more (ten networks).
//
// Programs (setPrograms(), with logins):
//
//   prog                 the stored programs (viewer)
//   prog status          what runs, its passes, overruns, heap, last error
//   prog run <name>      start one (operator; one runs at a time)
//   prog stop            stop it (operator)
//   prog put <name> <bytes> <crc32>   upload one (admin): the bytes follow
//                        as base64 lines (up to 64 characters, a multiple
//                        of 4; 48 keeps a line and its end inside the 64
//                        byte ring between two polls 10 ms apart at
//                        115200), each answered "ok <bytes so far>", then a
//                        line "." saves it if the length and CRC-32 (zlib's,
//                        8 hex digits) match; Ctrl-C cancels
//   prog rm <name>       remove one (admin)
//
// Upload lines aren't echoed. A bad line ends the upload at once ("upload
// failed: ..."), the rest swallowed until "." or Ctrl-C; so does
// kUploadIdleMs without a line. tools/prog_upload.py sends a file this way.
// The program is replaced only by a complete, checked upload.
class xShell : public iTransportRxSink {
public:
    static constexpr size_t kLine = 64;
    static constexpr size_t kRx = XSHELL_RX_BYTES;
    static constexpr size_t kOut = 512;
    static constexpr size_t kTx = 128;
    static constexpr uint8_t kLogDefault = 10;
    static constexpr uint8_t kMaxNets = 10;
    static constexpr uint32_t kScanTimeoutMs = 20000;
    static constexpr unsigned kTraceLines = 200;   // wifi trace with no count
    static constexpr unsigned kTraceMax = 5000;
    static constexpr uint32_t kEscMs = 50;
    static constexpr uint32_t kStatusMs = 2000;
    static constexpr uint32_t kUploadIdleMs = 30000;

    xShell(iTransport& io, xHmi& hmi, const xLogLinesBase* log = nullptr, const char* name = nullptr)
        : io_(io), hmi_(hmi), log_(log), name_(name) {}

    // Logins (see above). Call before begin(); a.users must not be null.
    void setAuth(const xShellAuth& a);

    // Wi-Fi commands and screen (see above); needs logins. The setup
    // outlives the shell.
    void setWifi(iWifiSetup* w) { wifi_ = w; }

    // `prog` commands (see above); needs logins. The programs outlive the shell.
    void setPrograms(iPrograms* p) { programs_ = p; }
    bool uploading() const { return ask_ == Ask::ProgData; }
    bool inScreen() const { return screen_ != Screen::Off; }

    // Attaches to the transport and prints the greeting and a prompt.
    void begin();

    // From the transport (often its interrupt).
    void onByteReceived(uint8_t byte) override;

    // Handles what came in and sends what is waiting. Call it every few
    // ms from the shell's thread.
    void poll(uint32_t nowMs);

    xHmiLevel unlocked() const { return unlocked_; }
    bool lockedOut() const { return lockout_; }
    uint32_t dropped() const { return dropped_; }
    uint32_t rxDropped() const { return rxDropped_.load(std::memory_order_relaxed); }

    // With logins: who is logged in (nullptr: nobody) and as what.
    const char* user() const { return loggedIn_ ? who_ : nullptr; }
    auth::Role role() const { return loggedIn_ ? role_ : auth::Role::None; }
    bool hashing() const { return work_ != Work::None; }

    // Runs one line as if typed (no echo). For tests.
    void execute(char* line, uint32_t nowMs);

private:
    enum class Listing : uint8_t { None, Help, Tags, Log, Users, WifiWait, Wifi, Screen, Programs, ProgStatus };
    // With logins: what the next line answers, why, and what is running.
    enum class Ask : uint8_t { Command, Name, Password, OldPassword, NewPassword, Again, WifiSsid, WifiPass, ProgData };
    enum class Purpose : uint8_t { None, Login, Setup, ChangeOwn, Add, ChangeOther };
    enum class Work : uint8_t { None, Checking, Making };
    enum class Screen : uint8_t { Off, List, Ssid, Pass, Message };

    void input(uint8_t b, uint32_t nowMs);
    void prompt();
    void emit(const char* s);
    void emitLine(const char* a, const char* b = "", const char* c = "", const char* d = "");
    size_t room() const { return kOut - outCount_; }
    void send();
    void listMore();
    bool tagLine(uint16_t tag, char* out, size_t cap);
    int32_t tagIndex(const char* name) const;
    const xHmiItem* shownBy(uint16_t tag) const;
    const xHmiItem* field(uint16_t tag) const;
    void get(const char* name);
    void set(const char* name, const char* value, uint32_t nowMs);
    void pin(const char* digits, uint32_t nowMs);
    void log(const char* n);

    bool authOn() const { return auth_.users != nullptr; }
    void answer(char* line, uint32_t nowMs);
    void authCommand(char** word, uint8_t words, uint32_t nowMs);
    bool refreshUser();
    void rest();
    void cancel();
    void logout(const char* why);
    void loggedInAs(const char* name, auth::Role role);
    void stepWork(uint32_t nowMs);
    void finishCheck(uint32_t nowMs);
    void finishMake();
    void startNewPassword(const char* name, auth::Role role, Purpose p);
    bool userLine(uint16_t i, char* out, size_t cap);
    bool wifiAllowed();
    void wifiCommand(char** word, uint8_t words, uint32_t nowMs);
    void wifiAnswer(char* line);
    void wifiSave(const char* ssid, const char* pass);
    bool startScan(uint32_t nowMs);
    void pollScan(uint32_t nowMs);
    void netLine(uint16_t i, char* out, size_t cap, bool marker);
    void statusLine(char* out, size_t cap);
    void screenOpen(uint32_t nowMs);
    void screenClose();
    void screenInput(uint8_t b, uint32_t nowMs);
    void screenKey(char key, uint32_t nowMs);   // 'U' 'D' 'E'(Esc) or the byte
    void screenDraw();
    bool screenLine(uint16_t i, char* out, size_t cap);
    void message(const char* a, const char* b = "");
    void progCommand(char** word, uint8_t words);
    void progData(const char* line);
    void progFail(const char* why, const char* what = "");
    void progEnd();
    bool progLine(uint16_t i, char* out, size_t cap);
    void lockTable() const { if (auth_.lock) auth_.lock(auth_.lockCtx); }
    void unlockTable() const { if (auth_.unlock) auth_.unlock(auth_.lockCtx); }

    iTransport& io_;
    xHmi& hmi_;
    const xLogLinesBase* log_;
    const char* name_;

    uint8_t rx_[kRx];
    std::atomic<uint16_t> rxHead_{0}, rxTail_{0};
    std::atomic<uint32_t> rxDropped_{0};

    char line_[kLine + 1] = {};
    uint8_t lineLen_ = 0;
    bool lastCr_ = false;
    uint8_t esc_ = 0;               // 1 after ESC, 2 in a CSI sequence

    char out_[kOut];
    size_t outHead_ = 0, outCount_ = 0;
    uint8_t tx_[2][kTx];
    uint8_t txNext_ = 0;
    size_t txLen_ = 0;
    uint32_t dropped_ = 0;

    Listing listing_ = Listing::None;
    uint16_t listAt_ = 0, listEnd_ = 0;

    xHmiLevel unlocked_ = xHmiLevel::None;
    uint32_t lastCommand_ = 0;
    uint8_t wrong_ = 0;
    bool lockout_ = false;
    uint32_t lockoutAt_ = 0;

    xShellAuth auth_;
    bool setup_ = false;            // no users stored: the first admin is asked for
    bool broken_ = false;           // the store couldn't be read: no logins
    bool loggedIn_ = false;
    char who_[auth::kMaxName + 1] = {};
    auth::Role role_ = auth::Role::None;
    uint32_t gen_ = 0;              // the table's generation when who_ was last looked up
    Ask ask_ = Ask::Command;
    Purpose purpose_ = Purpose::None;
    Work work_ = Work::None;
    char target_[auth::kMaxName + 1] = {};      // the user being logged in, made or changed
    auth::Role targetRole_ = auth::Role::None;
    char pw_[kLine + 1] = {};       // a new password's first typing, until the second
    auth::Lockout authLock_;
    auth::PasswordCheck check_;
    auth::UserMaker maker_;

    iWifiSetup* wifi_ = nullptr;
    xWifiNetwork nets_[kMaxNets] = {};
    uint8_t netCount_ = 0;
    int netFound_ = -1;             // the last scan's count; -1 none or failed
    bool scanRunning_ = false;
    uint32_t scanAt_ = 0;
    char wifiSsid_[33] = {};        // the network being joined
    Screen screen_ = Screen::Off;
    uint8_t sel_ = 0;
    bool redraw_ = false;
    uint32_t escAt_ = 0;
    uint32_t statusAt_ = 0;
    uint32_t statusSig_ = 0;        // the drawn status line's hash
    char msg_[80] = {};
    uint32_t nowMs_ = 0;

    iPrograms* programs_ = nullptr;
    char progName_[xProgramInfo::kMaxName + 1] = {};
    uint32_t progBytes_ = 0;        // what `prog put` said
    uint32_t progCrc_ = 0;
    uint32_t progGot_ = 0;
    uint32_t progRunning_ = 0;      // the CRC so far (zlib's, before the final xor)
    uint32_t progAt_ = 0;           // the last upload line
    bool progFailed_ = false;
    bool progEnded_ = false;        // a line with '=' padding came: no more data
    bool lineLong_ = false;         // the line being typed went past kLine
};

} // namespace idisplay
