#include "PasswordCheck.h"
#include <string.h>

namespace auth {

void PasswordCheck::clear() {
    wipe(&user_, sizeof user_);
    wipe(got_, sizeof got_);
    h_.clear();
    hashed_ = false;
    changed_ = false;
    known_ = false;
    state_ = State::Idle;
}

void PasswordCheck::begin(const UserTable& table, const char* name, const char* password) {
    clear();
    const User* u = table.find(name);
    known_ = u != nullptr;
    if (known_) {
        user_ = *u;
    } else {
        // a stand-in: the same work as a real user, never a match
        user_.iterations = kDefaultIterations;
        user_.role = Role::None;
    }
    const char* pw = password ? password : "";
    size_t len = strlen(pw);
    if (len > kMaxPassword) len = kMaxPassword;   // still hashed: no early answer for long ones
    h_.start(pw, len, user_.salt, kSaltBytes, user_.iterations);
    state_ = State::Working;
}

bool PasswordCheck::hash(uint32_t maxIterations) {
    if (state_ != State::Working || hashed_) return true;
    if (!h_.step(maxIterations)) return false;
    h_.result(got_);
    h_.clear();
    hashed_ = true;
    return true;
}

void PasswordCheck::finish(const UserTable& table) {
    if (state_ != State::Working || !hashed_) return;
    const bool match = equalConstantTime(got_, user_.hash, kHashBytes);
    wipe(got_, sizeof got_);
    hashed_ = false;
    const User* now = known_ ? table.find(user_.name) : nullptr;
    const bool same = now != nullptr && now->iterations == user_.iterations &&
                      memcmp(now->salt, user_.salt, kSaltBytes) == 0 &&
                      equalConstantTime(now->hash, user_.hash, kHashBytes);
    if (known_ && match && same) {
        user_.role = now->role;
        state_ = State::Ok;
    } else {
        changed_ = known_ && match && !same;
        state_ = State::Refused;
    }
    wipe(user_.hash, sizeof user_.hash);
}

bool PasswordCheck::step(const UserTable& table, uint32_t maxIterations) {
    if (state_ != State::Working) return state_ != State::Idle;
    if (!hash(maxIterations)) return false;
    finish(table);
    return true;
}

void Lockout::failed(uint32_t nowMs) {
    if (failures_ < 0xFFFF) ++failures_;
    if (failures_ < cfg_.maxFailures) return;
    uint32_t ms = cfg_.lockoutMs;
    for (uint16_t i = cfg_.maxFailures; i < failures_ && ms < cfg_.maxLockoutMs; ++i) ms *= 2;
    if (ms > cfg_.maxLockoutMs) ms = cfg_.maxLockoutMs;
    until_ = nowMs + ms;
    if (until_ == 0) until_ = 1;
}

}  // namespace auth
