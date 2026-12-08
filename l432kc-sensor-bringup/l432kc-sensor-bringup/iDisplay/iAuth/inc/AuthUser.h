#pragma once
#include <stddef.h>
#include <stdint.h>

// Users and passwords shared by a device's ways in: the serial terminal
// (iDisplay's xShell) and, later, the web server (iNetTransport's WebAuth),
// so one admin works on both. Platform-free: no RTOS, no heap, no mbedTLS
// (SHA-256 is iRadio's header-only one).
namespace auth {

// Lowest first: each can do what those below it can. The same values as
// WebAuth's WebRole.
enum class Role : uint8_t { None = 0, Viewer = 1, Operator = 2, Admin = 3 };

static constexpr size_t   kMaxName = 31;          // as WebAuth
static constexpr size_t   kMinPassword = 8;
static constexpr size_t   kMaxPassword = 63;
static constexpr size_t   kSaltBytes = 16;
static constexpr size_t   kHashBytes = 32;
static constexpr uint32_t kDefaultIterations = 20000;   // WebAuth's tools/web_user.py default
static constexpr uint32_t kMinIterations = 1000;
static constexpr uint32_t kMaxIterations = 1000000;

// A user. The password is never kept, only PBKDF2-HMAC-SHA256(password,
// salt, iterations), 32 bytes: the same as WebAuth's WebUser, so
// iNetTransport's tools/web_user.py makes entries for it too.
struct User {
    char     name[kMaxName + 1];   // NUL-terminated
    Role     role;
    uint32_t iterations;
    uint8_t  salt[kSaltBytes];
    uint8_t  hash[kHashBytes];
};

// A name: 1..31 characters, printable ASCII without spaces, quotes or
// backslashes (a terminal splits a command line at spaces; WebAuth's JSON
// would need the others escaped).
bool validName(const char* name);

// A password: 8..63 characters of printable ASCII (space included), so it
// can be typed on any terminal.
bool validPassword(const char* password);

const char* roleName(Role r);              // "viewer", "operator", "admin", "none"
Role roleFromName(const char* name);       // Role::None if unknown

// Cryptographic quality random bytes (a hardware RNG); false if none.
typedef bool (*RandomFn)(uint8_t* out, size_t len, void* ctx);

// Equal in time that depends only on len.
bool equalConstantTime(const uint8_t* a, const uint8_t* b, size_t len);

// Zeroes a buffer in a way the compiler keeps.
void wipe(void* p, size_t len);

}  // namespace auth
