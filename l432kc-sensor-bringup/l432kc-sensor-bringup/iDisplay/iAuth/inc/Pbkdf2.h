#pragma once
#include <stddef.h>
#include <stdint.h>
#include "Sha256.h"

namespace auth {

// PBKDF2-HMAC-SHA256 (RFC 8018 section 5.2) for one 32 byte block, worked a
// few iterations at a time so a slow hash never holds up its thread:
//
//   Pbkdf2 h;
//   h.start(pw, pwLen, salt, saltLen, 20000);
//   while (!h.step(256)) { ...other work, or yield... }
//   h.result(out);
//
// The HMAC's inner and outer pads are hashed once (in start()), so an
// iteration is two SHA-256 blocks. On a Cortex-M4 at 80 MHz that is, by
// estimate (not measured), about 80 us: 20000 iterations about 1.6 s.
// Checked against RFC 7914's PBKDF2-HMAC-SHA256 vectors and Python's
// hashlib.pbkdf2_hmac (auth_test). The password, keys and blocks are wiped
// when done or destroyed.
class Pbkdf2 {
public:
    static constexpr size_t kOut = 32;

    Pbkdf2() { clear(); }
    ~Pbkdf2() { clear(); }

    // A salt of at most 64 bytes; iterations at least 1.
    bool start(const void* password, size_t passwordLen, const uint8_t* salt, size_t saltLen, uint32_t iterations);

    // Up to maxIterations more; true once all are done (and then at once).
    bool step(uint32_t maxIterations);

    bool done() const { return started_ && left_ == 0; }
    // The derived key once done(); false otherwise.
    bool result(uint8_t out[kOut]) const;

    void clear();

private:
    void mac(const uint8_t* msg, size_t len, uint8_t out[kOut]) const;

    Sha256   inner_, outer_;   // after the pads
    uint8_t  u_[kOut];
    uint8_t  t_[kOut];
    uint32_t left_ = 0;
    bool     started_ = false;
};

// The whole thing at once (tools, tests and makeUser()).
bool pbkdf2Sha256(const void* password, size_t passwordLen, const uint8_t* salt, size_t saltLen,
                  uint32_t iterations, uint8_t out[Pbkdf2::kOut]);

}  // namespace auth
