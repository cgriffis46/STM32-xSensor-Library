#include "UserTable.h"
#include <string.h>
#include "Sha256.h"

namespace auth {

namespace {
const uint8_t kMagic[4] = {'A', 'U', 'T', 'H'};
const uint8_t kVersion = 1;

void put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
uint32_t get32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
bool validRole(Role r) { return r == Role::Viewer || r == Role::Operator || r == Role::Admin; }
}  // namespace

bool UserTable::validEntry(const User& u) {
    if (memchr(u.name, 0, sizeof u.name) == nullptr || !validName(u.name)) return false;
    return validRole(u.role) && u.iterations >= kMinIterations && u.iterations <= kMaxIterations;
}

int UserTable::indexOf(const char* name) const {
    if (!name) return -1;
    for (uint8_t i = 0; i < count_; ++i)
        if (!strcmp(users_[i].name, name)) return i;
    return -1;
}

const User* UserTable::find(const char* name) const {
    const int i = indexOf(name);
    return i < 0 ? nullptr : &users_[i];
}

uint8_t UserTable::admins() const {
    uint8_t n = 0;
    for (uint8_t i = 0; i < count_; ++i) n += users_[i].role == Role::Admin;
    return n;
}

void UserTable::clear() {
    wipe(users_, sizeof users_);
    if (count_) changed();
    count_ = 0;
}

UserTable::Result UserTable::add(const User& u) {
    if (memchr(u.name, 0, sizeof u.name) == nullptr || !validName(u.name)) return Result::BadName;
    if (!validRole(u.role)) return Result::BadRole;
    if (!validEntry(u)) return Result::BadEntry;
    if (indexOf(u.name) >= 0) return Result::Exists;
    if (count_ >= kMaxUsers) return Result::Full;
    users_[count_++] = u;
    changed();
    return Result::Ok;
}

UserTable::Result UserTable::replace(const User& u) {
    if (memchr(u.name, 0, sizeof u.name) == nullptr || !validName(u.name)) return Result::BadName;
    if (!validRole(u.role)) return Result::BadRole;
    if (!validEntry(u)) return Result::BadEntry;
    const int i = indexOf(u.name);
    if (i < 0) return Result::NotFound;
    if (users_[i].role == Role::Admin && u.role != Role::Admin && admins() == 1) return Result::LastAdmin;
    users_[i] = u;
    changed();
    return Result::Ok;
}

UserTable::Result UserTable::remove(const char* name) {
    const int i = indexOf(name);
    if (i < 0) return Result::NotFound;
    if (users_[i].role == Role::Admin && admins() == 1) return Result::LastAdmin;
    for (uint8_t j = (uint8_t)i; j + 1 < count_; ++j) users_[j] = users_[j + 1];
    --count_;
    wipe(&users_[count_], sizeof users_[count_]);
    changed();
    return Result::Ok;
}

size_t UserTable::encode(uint8_t* out, size_t cap) const {
    const size_t len = kHeader + (size_t)count_ * kEntry + kCheck;
    if (!out || cap < len) return 0;
    memcpy(out, kMagic, 4);
    out[4] = kVersion;
    out[5] = count_;
    out[6] = 0;
    out[7] = 0;
    uint8_t* p = out + kHeader;
    for (uint8_t i = 0; i < count_; ++i) {
        const User& u = users_[i];
        memset(p, 0, kMaxName + 1);
        memcpy(p, u.name, strlen(u.name));
        p += kMaxName + 1;
        *p++ = (uint8_t)u.role;
        put32(p, u.iterations);
        p += 4;
        memcpy(p, u.salt, kSaltBytes);
        p += kSaltBytes;
        memcpy(p, u.hash, kHashBytes);
        p += kHashBytes;
    }
    uint8_t d[Sha256::kDigest];
    Sha256::hash(out, (size_t)(p - out), d);
    memcpy(p, d, kCheck);
    return len;
}

UserTable::Decode UserTable::decode(const uint8_t* in, size_t len) {
    if (!in || len < kHeader + kCheck || memcmp(in, kMagic, 4) != 0 || in[4] != kVersion || in[6] || in[7])
        return Decode::Corrupt;
    const uint8_t n = in[5];
    if (n > kMaxUsers || len != kHeader + (size_t)n * kEntry + kCheck) return Decode::Corrupt;
    uint8_t d[Sha256::kDigest];
    Sha256::hash(in, len - kCheck, d);
    if (!equalConstantTime(d, in + len - kCheck, kCheck)) return Decode::Corrupt;

    UserTable t;   // checked whole before this one changes
    const uint8_t* p = in + kHeader;
    for (uint8_t i = 0; i < n; ++i) {
        User u;
        memcpy(u.name, p, kMaxName + 1);
        p += kMaxName + 1;
        if (u.name[kMaxName] != 0) return Decode::Corrupt;
        for (size_t k = strlen(u.name); k <= kMaxName; ++k)
            if (u.name[k]) return Decode::Corrupt;   // nothing after the NUL
        u.role = (Role)*p++;
        u.iterations = get32(p);
        p += 4;
        memcpy(u.salt, p, kSaltBytes);
        p += kSaltBytes;
        memcpy(u.hash, p, kHashBytes);
        p += kHashBytes;
        const bool ok = t.add(u) == Result::Ok;
        wipe(&u, sizeof u);
        if (!ok) return Decode::Corrupt;
    }
    if (n && t.admins() == 0) return Decode::Corrupt;   // a table nobody can manage
    const uint32_t g = generation_;
    clear();
    for (uint8_t i = 0; i < t.count_; ++i) users_[i] = t.users_[i];
    count_ = t.count_;
    generation_ = g + 1;
    return Decode::Ok;
}

const char* UserTable::resultText(Result r) {
    switch (r) {
    case Result::Ok: return "ok";
    case Result::BadName: return "bad name";
    case Result::BadRole: return "bad role";
    case Result::BadEntry: return "bad entry";
    case Result::Exists: return "already exists";
    case Result::NotFound: return "no such user";
    case Result::Full: return "table full";
    case Result::LastAdmin: return "the last admin";
    }
    return "?";
}

bool UserMaker::start(const char* name, Role role, const char* password, uint32_t iterations,
                      RandomFn random, void* randomCtx) {
    clear();
    if (!validName(name) || !validRole(role) || !validPassword(password) || !random ||
        iterations < kMinIterations || iterations > kMaxIterations)
        return false;
    strcpy(u_.name, name);
    u_.role = role;
    u_.iterations = iterations;
    if (!random(u_.salt, kSaltBytes, randomCtx)) {
        clear();
        return false;
    }
    return h_.start(password, strlen(password), u_.salt, kSaltBytes, iterations);
}

bool UserMaker::step(uint32_t maxIterations) {
    if (!h_.step(maxIterations)) return false;
    return h_.result(u_.hash);
}

void UserMaker::clear() {
    wipe(&u_, sizeof u_);
    h_.clear();
}

bool makeUser(const char* name, Role role, const char* password, uint32_t iterations,
              RandomFn random, void* randomCtx, User& out) {
    UserMaker m;
    if (!m.start(name, role, password, iterations, random, randomCtx)) return false;
    m.step(iterations);
    out = m.user();
    return true;
}

}  // namespace auth
