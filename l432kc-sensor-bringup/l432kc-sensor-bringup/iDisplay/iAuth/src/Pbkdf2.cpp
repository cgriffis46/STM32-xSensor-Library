#include "Pbkdf2.h"
#include <string.h>
#include "AuthUser.h"

namespace auth {

void Pbkdf2::clear() {
    inner_.wipe();
    outer_.wipe();
    wipe(u_, sizeof u_);
    wipe(t_, sizeof t_);
    left_ = 0;
    started_ = false;
}

void Pbkdf2::mac(const uint8_t* msg, size_t len, uint8_t out[kOut]) const {
    Sha256 in = inner_;
    in.update(msg, len);
    uint8_t mid[kOut];
    in.finish(mid);
    Sha256 o = outer_;
    o.update(mid, sizeof mid);
    o.finish(out);
    wipe(mid, sizeof mid);
}

bool Pbkdf2::start(const void* password, size_t passwordLen, const uint8_t* salt, size_t saltLen, uint32_t iterations) {
    clear();
    if (iterations == 0 || saltLen > 64 || (saltLen && !salt) || (passwordLen && !password)) return false;
    uint8_t k[Sha256::kBlock];
    memset(k, 0, sizeof k);
    if (passwordLen > Sha256::kBlock) Sha256::hash(password, passwordLen, k);   // RFC 2104: long keys hashed
    else if (passwordLen) memcpy(k, password, passwordLen);
    uint8_t pad[Sha256::kBlock];
    for (size_t i = 0; i < sizeof pad; ++i) pad[i] = (uint8_t)(k[i] ^ 0x36);
    inner_.start();
    inner_.update(pad, sizeof pad);
    for (size_t i = 0; i < sizeof pad; ++i) pad[i] = (uint8_t)(k[i] ^ 0x5c);
    outer_.start();
    outer_.update(pad, sizeof pad);
    wipe(k, sizeof k);
    wipe(pad, sizeof pad);

    // U1 = HMAC(P, S || INT(1))
    uint8_t first[64 + 4];
    if (saltLen) memcpy(first, salt, saltLen);
    first[saltLen] = 0; first[saltLen + 1] = 0; first[saltLen + 2] = 0; first[saltLen + 3] = 1;
    mac(first, saltLen + 4, u_);
    wipe(first, sizeof first);
    memcpy(t_, u_, kOut);
    left_ = iterations - 1;
    started_ = true;
    return true;
}

bool Pbkdf2::step(uint32_t maxIterations) {
    if (!started_) return false;
    while (left_ && maxIterations) {
        mac(u_, kOut, u_);
        for (size_t i = 0; i < kOut; ++i) t_[i] ^= u_[i];
        --left_;
        --maxIterations;
    }
    return left_ == 0;
}

bool Pbkdf2::result(uint8_t out[kOut]) const {
    if (!done()) return false;
    memcpy(out, t_, kOut);
    return true;
}

bool pbkdf2Sha256(const void* password, size_t passwordLen, const uint8_t* salt, size_t saltLen,
                  uint32_t iterations, uint8_t out[Pbkdf2::kOut]) {
    Pbkdf2 h;
    if (!h.start(password, passwordLen, salt, saltLen, iterations)) return false;
    h.step(iterations);
    return h.result(out);
}

}  // namespace auth
