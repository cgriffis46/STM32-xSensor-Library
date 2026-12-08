#include "iUserStore.h"

namespace auth {

iUserStore::Load loadUsers(UserTable& table, iUserStore& store, uint8_t* scratch, size_t cap) {
    size_t len = 0;
    iUserStore::Load l = scratch ? store.load(scratch, cap, len) : iUserStore::Load::Failed;
    if (l == iUserStore::Load::Ok && (len > cap || table.decode(scratch, len) != UserTable::Decode::Ok))
        l = iUserStore::Load::Failed;
    if (l != iUserStore::Load::Ok) table.clear();
    if (scratch) wipe(scratch, cap);
    return l;
}

bool saveUsers(const UserTable& table, iUserStore& store, uint8_t* scratch, size_t cap) {
    if (scratch == nullptr) return false;
    const size_t n = table.encode(scratch, cap);
    const bool ok = n > 0 && store.save(scratch, n);
    wipe(scratch, cap);
    return ok;
}

}  // namespace auth
