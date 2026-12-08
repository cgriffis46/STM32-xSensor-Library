#pragma once
#include <stddef.h>
#include <stdint.h>
#include "AuthUser.h"
#include "Pbkdf2.h"

namespace auth {

// The device's users, kept in RAM and stored as one blob (encode() /
// decode(), an iUserStore saves it). At most kMaxUsers (as WebAuth).
//
// Rules, so a device can't lose its last way in by accident:
//   - names are unique (exactly; case counts) and valid (validName());
//   - roles are Viewer, Operator or Admin;
//   - the last admin can't be removed or demoted.
// Each change moves generation() on, so a login checked while the table
// changed can be refused (PasswordCheck does).
//
// Not thread-safe: the owner serialises it (one thread, or its lock).
//
// The blob, little-endian:
//   "AUTH", version 1, count, 2 bytes 0,
//   per user: name (32 bytes, NUL-padded), role, iterations (4), salt (16),
//   hash (32)                                                  85 bytes
//   the first 8 bytes of SHA-256 over everything before them.
// decode() takes all of it or nothing: any bad entry, size or check value
// refuses the whole blob and keeps the table as it was.
class UserTable {
public:
    static constexpr uint8_t kMaxUsers = 16;
    static constexpr size_t  kHeader = 8;
    static constexpr size_t  kEntry = (kMaxName + 1) + 1 + 4 + kSaltBytes + kHashBytes;   // 85
    static constexpr size_t  kCheck = 8;
    static constexpr size_t  kMaxBlob = kHeader + kMaxUsers * kEntry + kCheck;            // 1376

    enum class Result : uint8_t { Ok, BadName, BadRole, BadEntry, Exists, NotFound, Full, LastAdmin };

    UserTable() { clear(); }
    ~UserTable() { clear(); }

    uint8_t size() const { return count_; }
    bool empty() const { return count_ == 0; }
    uint8_t admins() const;
    const User& at(uint8_t i) const { return users_[i]; }
    const User* find(const char* name) const;
    uint32_t generation() const { return generation_; }

    Result add(const User& u);
    // Another entry for the same name: a new password and/or role.
    Result replace(const User& u);
    Result remove(const char* name);
    void clear();

    // The blob's length, or 0 if cap is too small.
    size_t encode(uint8_t* out, size_t cap) const;
    enum class Decode : uint8_t { Ok, Corrupt };
    Decode decode(const uint8_t* in, size_t len);

    static const char* resultText(Result r);

private:
    static bool validEntry(const User& u);
    int indexOf(const char* name) const;
    void changed() { ++generation_; }

    User     users_[kMaxUsers];
    uint8_t  count_ = 0;
    uint32_t generation_ = 0;
};

// A new user: a fresh salt from random and the hash of password. Works
// the whole PBKDF2 at once (about 1.6 s at 20000 iterations on an 80 MHz
// M4, an estimate): from a thread that may take that, or use UserMaker.
// false: a bad name, role or password, or no random bytes.
bool makeUser(const char* name, Role role, const char* password, uint32_t iterations,
              RandomFn random, void* randomCtx, User& out);

// makeUser() a step at a time.
class UserMaker {
public:
    bool start(const char* name, Role role, const char* password, uint32_t iterations,
               RandomFn random, void* randomCtx);
    // true once the hash is done (then user() is ready).
    bool step(uint32_t maxIterations);
    bool done() const { return h_.done(); }
    const User& user() const { return u_; }
    void clear();
    ~UserMaker() { clear(); }

private:
    User   u_ = {};
    Pbkdf2 h_;
};

}  // namespace auth
