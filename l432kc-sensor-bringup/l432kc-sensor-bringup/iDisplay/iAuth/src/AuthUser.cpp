#include "AuthUser.h"
#include <string.h>

namespace auth {

bool validName(const char* name) {
    if (!name) return false;
    size_t n = 0;
    for (; name[n]; ++n) {
        const char c = name[n];
        if (n >= kMaxName || c <= 0x20 || c > 0x7E || c == '"' || c == '\\') return false;
    }
    return n > 0;
}

bool validPassword(const char* password) {
    if (!password) return false;
    size_t n = 0;
    for (; password[n]; ++n) {
        const char c = password[n];
        if (n >= kMaxPassword || c < 0x20 || c > 0x7E) return false;
    }
    return n >= kMinPassword;
}

const char* roleName(Role r) {
    switch (r) {
    case Role::Viewer: return "viewer";
    case Role::Operator: return "operator";
    case Role::Admin: return "admin";
    default: return "none";
    }
}

Role roleFromName(const char* name) {
    if (!name) return Role::None;
    if (!strcmp(name, "viewer")) return Role::Viewer;
    if (!strcmp(name, "operator")) return Role::Operator;
    if (!strcmp(name, "admin")) return Role::Admin;
    return Role::None;
}

bool equalConstantTime(const uint8_t* a, const uint8_t* b, size_t len) {
    uint8_t d = 0;
    for (size_t i = 0; i < len; ++i) d |= (uint8_t)(a[i] ^ b[i]);
    return d == 0;
}

void wipe(void* p, size_t len) {
    volatile uint8_t* v = (volatile uint8_t*)p;
    for (size_t i = 0; i < len; ++i) v[i] = 0;
}

}  // namespace auth
