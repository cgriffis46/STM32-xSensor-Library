#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace idisplay {

// A network as a scan found it, for the shell's `wifi` commands and its
// Wi-Fi screen. security: 0 open, 1 WEP, 2 WPA, 3 WPA2, 4 WPA/WPA2,
// 5 WPA3, 6 unknown (iNetTransport's WifiSecurity, in that order).
struct xWifiNetwork {
    char ssid[33];
    int8_t rssi;
    uint8_t channel;
    uint8_t security;
};

struct xWifiStatus {
    bool stored = false;      // a network is saved
    char ssid[33] = {0};      // the saved one's SSID
    bool joined = false;
    int8_t rssi = 0;          // when joined
    char address[16] = {0};   // "192.168.1.20" when joined and addressed, else empty
    bool accessPoint = false; // the link is (or is becoming) the device's own access
                              // point: ssid is its name, joined means it is up
};

// The device's Wi-Fi as the shell sees it. Implemented by the application
// (the bring-up, over xWifi and a LittleFsBlob of WifiSettings). Called
// from the shell's thread; nothing here may wait long: a scan is started
// and its results looked for on later polls.
class iWifiSetup {
public:
    // Starts a scan. false: refused (one already running, the module not
    // ready).
    virtual bool startScan() = 0;
    // The scan's results: -2 still running, -1 failed (or none started),
    // else how many networks were found (out gets min(that, max), strongest
    // first). A finished scan's results stay until the next startScan().
    virtual int scanResults(xWifiNetwork* out, uint8_t max) = 0;
    // Stores the network (pass empty for an open one) and joins it in the
    // background. false: not stored (nothing changed). Blocking for the
    // time a small file takes to write. The caller wipes pass afterwards;
    // the implementation keeps it only where it must (the store, the
    // module).
    virtual bool save(const char* ssid, const char* pass) = 0;
    // Removes the stored network and leaves it. false: the store refused.
    virtual bool forget() = 0;
    virtual void status(xWifiStatus& out) = 0;
    // Starts the device's own access point (a setup network), in the
    // background, leaving a joined network. Its name and password go to ssid
    // and pass (33 and 64 bytes at least) for the shell to show; the caller
    // wipes pass. false: none (refused, not ready, or no access point here:
    // the default).
    virtual bool startAccessPoint(char* ssid, char* pass) {
        (void)ssid; (void)pass;
        return false;
    }

    // Logs the next `lines` answers to the module's socket commands (a
    // trace for finding faults; 0 stops it). false: no trace here (the
    // default). Nothing a trace logs may carry a passphrase.
    virtual bool trace(unsigned lines) {
        (void)lines;
        return false;
    }
    // WPA2's passphrase rule (IEEE 802.11i, general knowledge): 8..63
    // printable ASCII, or 64 hex digits; empty for an open network.
    static bool passOk(const char* p) {
        const size_t n = strlen(p);
        if (n == 0) return true;
        if (n == 64) {
            for (size_t i = 0; i < n; ++i) {
                const char c = p[i];
                if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'))) return false;
            }
            return true;
        }
        if (n < 8 || n > 63) return false;
        for (size_t i = 0; i < n; ++i)
            if (p[i] < 0x20 || p[i] > 0x7E) return false;
        return true;
    }
    static const char* securityName(uint8_t s) {
        static const char* const names[] = {"open", "WEP", "WPA", "WPA2", "WPA/WPA2", "WPA3", "?"};
        return names[s < 6 ? s : 6];
    }

protected:
    ~iWifiSetup() {}
};

}  // namespace idisplay
