#pragma once
#include <stddef.h>
#include <stdint.h>
#include "UserTable.h"

namespace auth {

// Where the user table's blob is kept (UserTable::encode()/decode()): a
// file on LittleFS, an NVS blob on an ESP32. Blocking, called from the
// owner's thread.
class iUserStore {
public:
    enum class Load : uint8_t { Ok, Missing, Failed };

    // Missing: nothing stored yet (a new device, or after a factory reset),
    // the only case in which a first user may be made. Failed: something is
    // stored but couldn't be read (or was too long for cap): a device must
    // not take that as "no users".
    virtual Load load(uint8_t* buf, size_t cap, size_t& len) = 0;
    // The whole blob, replacing what was stored; all or nothing.
    virtual bool save(const uint8_t* buf, size_t len) = 0;
    // A factory reset: Missing afterwards.
    virtual bool erase() = 0;

protected:
    ~iUserStore() {}
};

// The table from the store, through scratch (at least UserTable::kMaxBlob
// bytes; wiped afterwards):
//   Ok       the stored table;
//   Missing  nothing stored: the table cleared (first-user setup allowed);
//   Failed   unreadable, too long or corrupt: the table cleared, and the
//            caller must not offer first-user setup.
// Never leaves a half-loaded or stale table behind.
iUserStore::Load loadUsers(UserTable& table, iUserStore& store, uint8_t* scratch, size_t cap);

// The table encoded through scratch (wiped afterwards) and saved: false
// if scratch is too small or the store refuses.
bool saveUsers(const UserTable& table, iUserStore& store, uint8_t* scratch, size_t cap);

}  // namespace auth
