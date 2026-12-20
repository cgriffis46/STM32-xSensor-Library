// xShell's logins (iAuth): the dialogues, the stepped hashing, and the
// user commands. See xShell.h.
#include "xShell.h"
#include <string.h>

namespace idisplay {

namespace {
void copyName(char* out, const char* in) {
    strncpy(out, in, auth::kMaxName);
    out[auth::kMaxName] = 0;
}
xHmiLevel levelFor(auth::Role r) {
    return r == auth::Role::Admin ? xHmiLevel::Engineer
         : r == auth::Role::Operator ? xHmiLevel::Operator : xHmiLevel::None;
}
void appendText(char* out, size_t cap, const char* s) {
    size_t n = strlen(out);
    while (s && *s && n + 1 < cap) out[n++] = *s++;
    out[n] = 0;
}
}  // namespace

void xShell::setAuth(const xShellAuth& a) {
    auth_ = a;
    authLock_ = auth::Lockout(a.lockout);
    if (auth_.stepIterations == 0) auth_.stepIterations = 1;
    bool empty = true;
    if (auth_.users) {
        lockTable();
        empty = auth_.users->empty();
        unlockTable();
    }
    // Never optimistic: only "nothing stored" with an empty table asks for
    // a first admin. Anything else without users refuses every login.
    setup_ = a.loaded == auth::iUserStore::Load::Missing && empty;
    broken_ = !setup_ && empty;
    loggedIn_ = false;
    unlocked_ = xHmiLevel::None;
    rest();
}

// Where the shell waits when nothing is under way.
void xShell::rest() {
    if (loggedIn_) { ask_ = Ask::Command; purpose_ = Purpose::None; }
    else { ask_ = Ask::Name; purpose_ = setup_ ? Purpose::Setup : Purpose::Login; }
    auth::wipe(target_, sizeof target_);
    auth::wipe(wifiSsid_, sizeof wifiSsid_);
    targetRole_ = auth::Role::None;
}

void xShell::cancel() {
    if (ask_ == Ask::ProgData) {
        if (programs_ != nullptr && !progFailed_) programs_->cancelUpload();
        emitLine("upload cancelled: nothing saved");
    }
    auth::wipe(pw_, sizeof pw_);
    check_.clear();
    maker_.clear();
    work_ = Work::None;
    rest();
}

void xShell::logout(const char* why) {
    if (screen_ != Screen::Off) screenClose();
    emitLine(why);
    loggedIn_ = false;
    auth::wipe(who_, sizeof who_);
    role_ = auth::Role::None;
    unlocked_ = xHmiLevel::None;
    listing_ = Listing::None;
    cancel();
}

void xShell::loggedInAs(const char* name, auth::Role role) {
    loggedIn_ = true;
    copyName(who_, name);
    role_ = role;
    unlocked_ = levelFor(role);
    lockTable();
    gen_ = auth_.users->generation();
    unlockTable();
    emitLine("logged in: ", who_, ", ", auth::roleName(role));
}

// The logged-in user as the table has them now: gone is logged out, a
// changed role taken.
bool xShell::refreshUser() {
    lockTable();
    if (auth_.users->generation() == gen_) { unlockTable(); return true; }
    const auth::User* u = auth_.users->find(who_);
    const auth::Role r = u ? u->role : auth::Role::None;
    gen_ = auth_.users->generation();
    unlockTable();
    if (r == auth::Role::None) {
        logout("logged out: your user was removed");
        return false;
    }
    role_ = r;
    unlocked_ = levelFor(r);
    return true;
}

void xShell::answer(char* line, uint32_t nowMs) {
    lastCommand_ = nowMs;
    switch (ask_) {
    case Ask::Command:
        execute(line, nowMs);
        return;
    case Ask::WifiSsid:
    case Ask::WifiPass:
        wifiAnswer(line);
        return;
    case Ask::ProgData:
        progData(line);
        return;
    case Ask::Name:
        if (line[0] == 0) return;
        if (purpose_ == Purpose::Setup) {
            if (!auth::validName(line)) {
                emitLine("a name is 1 to 31 characters, no spaces, quotes or backslashes");
                return;
            }
            copyName(target_, line);
            targetRole_ = auth::Role::Admin;
            ask_ = Ask::NewPassword;
            return;
        }
        if (broken_) { emitLine("no logins: the user store can't be read"); return; }
        if (authLock_.locked(nowMs)) {
            char n[12];
            uint32_t s = (authLock_.remainingMs(nowMs) + 999) / 1000;
            char* p = n + sizeof n - 1;
            *p = 0;
            do { *--p = (char)('0' + s % 10); s /= 10; } while (s);
            memmove(n, p, strlen(p) + 1);
            emitLine("locked out: try again in ", n, " s");
            return;
        }
        copyName(target_, line);
        ask_ = Ask::Password;
        return;
    case Ask::Password:
    case Ask::OldPassword:
        lockTable();
        check_.begin(*auth_.users, target_, line);
        unlockTable();
        work_ = Work::Checking;
        return;
    case Ask::NewPassword:
        if (!auth::validPassword(line)) {
            emitLine("a password is 8 to 63 printable characters");
            if (purpose_ == Purpose::Setup) return;      // asked again
            cancel();
            return;
        }
        strncpy(pw_, line, kLine);
        pw_[kLine] = 0;
        ask_ = Ask::Again;
        return;
    case Ask::Again: {
        const bool same = auth::equalConstantTime((const uint8_t*)pw_, (const uint8_t*)line, kLine + 1);
        if (!same) {
            auth::wipe(pw_, sizeof pw_);
            emitLine("the two differ");
            if (purpose_ == Purpose::Setup) { ask_ = Ask::NewPassword; return; }
            cancel();
            return;
        }
        const bool started = maker_.start(target_, targetRole_, pw_, auth_.iterations, auth_.random, auth_.randomCtx);
        auth::wipe(pw_, sizeof pw_);
        if (!started) {
            emitLine("can't make the password: no random numbers");
            cancel();
            return;
        }
        work_ = Work::Making;
        return;
    }
    }
}

void xShell::startNewPassword(const char* name, auth::Role role, Purpose p) {
    copyName(target_, name);
    targetRole_ = role;
    purpose_ = p;
    ask_ = Ask::NewPassword;
}

void xShell::authCommand(char** word, uint8_t words, uint32_t nowMs) {
    (void)nowMs;
    const char* cmd = word[0];
    if (strcmp(cmd, "logout") == 0 && words == 1) {
        logout("logged out");
        return;
    }
    if (strcmp(cmd, "whoami") == 0 && words == 1) {
        emitLine(who_, " (", auth::roleName(role_), ")");
        return;
    }
    if (strcmp(cmd, "passwd") == 0 && words == 1) {
        copyName(target_, who_);
        targetRole_ = role_;
        purpose_ = Purpose::ChangeOwn;
        ask_ = Ask::OldPassword;
        return;
    }
    if (strcmp(cmd, "wifi") == 0 && wifi_) {
        wifiCommand(word, words, nowMs);
        return;
    }
    if (strcmp(cmd, "prog") == 0 && programs_) {
        progCommand(word, words);
        return;
    }
    if (strcmp(cmd, "user") != 0 || words < 2) { emitLine("unknown command (help)"); return; }
    if (role_ != auth::Role::Admin) { emitLine("user: needs admin"); return; }
    const char* sub = word[1];
    if (strcmp(sub, "list") == 0 && words == 2) {
        listing_ = Listing::Users; listAt_ = 0;
        lockTable();
        listEnd_ = auth_.users->size();
        unlockTable();
        return;
    }
    if (strcmp(sub, "add") == 0 && words == 4) {
        const auth::Role r = auth::roleFromName(word[3]);
        if (!auth::validName(word[2])) { emitLine("a name is 1 to 31 characters, no spaces, quotes or backslashes"); return; }
        if (r == auth::Role::None) { emitLine("a role is viewer, operator or admin"); return; }
        lockTable();
        const bool exists = auth_.users->find(word[2]) != nullptr;
        const bool full = auth_.users->size() >= auth::UserTable::kMaxUsers;
        unlockTable();
        if (exists) { emitLine(word[2], ": already a user"); return; }
        if (full) { emitLine("the table is full"); return; }
        startNewPassword(word[2], r, Purpose::Add);
        return;
    }
    if (strcmp(sub, "passwd") == 0 && words == 3) {
        lockTable();
        const auth::User* u = auth_.users->find(word[2]);
        const auth::Role r = u ? u->role : auth::Role::None;
        unlockTable();
        if (r == auth::Role::None) { emitLine("no user ", word[2]); return; }
        startNewPassword(word[2], r, Purpose::ChangeOther);
        return;
    }
    if (strcmp(sub, "del") == 0 && words == 3) {
        lockTable();
        const auth::UserTable::Result res = auth_.users->remove(word[2]);
        bool saved = true;
        if (res == auth::UserTable::Result::Ok) {
            saved = auth::saveUsers(*auth_.users, *auth_.store, auth_.scratch, auth_.scratchCap);
            if (!saved) auth::loadUsers(*auth_.users, *auth_.store, auth_.scratch, auth_.scratchCap);
        }
        unlockTable();
        if (res == auth::UserTable::Result::LastAdmin) { emitLine("the last admin can't be removed"); return; }
        if (res != auth::UserTable::Result::Ok) { emitLine("no user ", word[2]); return; }
        if (!saved) { emitLine("not saved: the store refused (nothing changed)"); refreshUser(); return; }
        emitLine("removed ", word[2]);
        refreshUser();          // removed yourself: logged out
        return;
    }
    emitLine("unknown command (help)");
}

void xShell::stepWork(uint32_t nowMs) {
    if (work_ == Work::Checking) {
        if (check_.hash(auth_.stepIterations)) {       // the hashing needs no table, so no lock
            lockTable();
            check_.finish(*auth_.users);
            unlockTable();
            finishCheck(nowMs);
        }
    } else if (work_ == Work::Making) {
        if (maker_.step(auth_.stepIterations)) finishMake();
    }
    if (work_ == Work::None && listing_ == Listing::None) prompt();
}

void xShell::finishCheck(uint32_t nowMs) {
    const bool ok = check_.ok();
    const auth::Role r = check_.role();
    char name[auth::kMaxName + 1];
    copyName(name, check_.name());
    check_.clear();
    work_ = Work::None;
    if (ok) authLock_.succeeded();
    else authLock_.failed(nowMs);
    if (purpose_ == Purpose::Login) {
        if (ok) {
            loggedInAs(name, r);
        } else {
            emitLine(authLock_.locked(nowMs) ? "login incorrect: locked out" : "login incorrect");
        }
        rest();
    } else {                                      // passwd: the current password
        if (!ok) {
            if (authLock_.locked(nowMs)) logout("wrong password: logged out and locked out");
            else { emitLine("wrong password"); cancel(); }
        } else {
            ask_ = Ask::NewPassword;
        }
    }
    auth::wipe(name, sizeof name);
}

void xShell::finishMake() {
    work_ = Work::None;
    lockTable();
    const bool add = purpose_ == Purpose::Setup || purpose_ == Purpose::Add;
    const auth::UserTable::Result res = add ? auth_.users->add(maker_.user()) : auth_.users->replace(maker_.user());
    maker_.clear();
    bool saved = false;
    auth::iUserStore::Load back = auth::iUserStore::Load::Ok;
    if (res == auth::UserTable::Result::Ok) {
        saved = auth::saveUsers(*auth_.users, *auth_.store, auth_.scratch, auth_.scratchCap);
        if (!saved) back = auth::loadUsers(*auth_.users, *auth_.store, auth_.scratch, auth_.scratchCap);
    }
    const bool emptyNow = auth_.users->empty();
    unlockTable();
    if (res != auth::UserTable::Result::Ok) {
        emitLine("refused: ", auth::UserTable::resultText(res));
        cancel();
        return;
    }
    if (!saved) {
        emitLine("not saved: the store refused (nothing changed)");
        if (back != auth::iUserStore::Load::Ok) {
            // The table is gone with the store: as at start-up.
            setup_ = back == auth::iUserStore::Load::Missing && emptyNow;
            broken_ = !setup_;
            if (loggedIn_) logout("logged out: the user store can't be read");
        }
        if (loggedIn_) refreshUser();
        cancel();
        return;
    }
    if (purpose_ == Purpose::Setup) {
        setup_ = false;
        emitLine("admin ", target_, " made");
        loggedInAs(target_, auth::Role::Admin);
    } else if (purpose_ == Purpose::Add) {
        emitLine("added ", target_, " as ", auth::roleName(targetRole_));
    } else {
        emitLine("password changed for ", target_);
    }
    cancel();
}

bool xShell::userLine(uint16_t i, char* out, size_t cap) {
    out[0] = 0;
    lockTable();
    const bool have = i < auth_.users->size();
    if (have) {
        const auth::User& u = auth_.users->at((uint8_t)i);
        appendText(out, cap, u.name);
        size_t n = strlen(out);
        while (n < 20 && n + 1 < cap) out[n++] = ' ';
        out[n] = 0;
        appendText(out, cap, " ");
        appendText(out, cap, auth::roleName(u.role));
    }
    unlockTable();
    return have;
}

}  // namespace idisplay
