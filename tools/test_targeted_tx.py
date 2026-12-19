"""Exercise the real notification path with a fake NimBLE host."""

import os
from pathlib import Path
import subprocess
import tempfile


root = Path(__file__).resolve().parents[1]
source = (root / "src" / "BLESerial.cpp").read_text(encoding="utf-8")
start = source.index("BLESerial::TxState BLESerial::txStaging()")
end = source.index("BLESerial::TxState  BLESerial::txDiscarding()", start)
implementation = source[start:end]
start = source.index("static uint32_t notificationRetryDelayUs")
end = source.index("// === Code Names ===", start)
implementation += source[start:end]
start = source.index("void BLESerial::invalidateTxSession()")
end = source.index("bool BLESerial::discardPendingTx()", start)
implementation += source[start:end]

fixture = r"""
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <functional>
#include <vector>

#define TX_CRITICAL_ENTER(instance) ((void)instance)
#define TX_CRITICAL_EXIT(instance) ((void)instance)
constexpr int LOG_LEVEL_WARN = 2;
constexpr int BLE_HS_EAGAIN=1, BLE_HS_EALREADY=2, BLE_HS_EINVAL=3, BLE_HS_EMSGSIZE=4,
              BLE_HS_ENOMEM=6, BLE_HS_ENOTCONN=7, BLE_HS_EAPP=9, BLE_HS_EBADDATA=10,
              BLE_HS_EOS=11, BLE_HS_ECONTROLLER=12, BLE_HS_ETIMEOUT=13, BLE_HS_EBUSY=15,
              BLE_HS_EUNKNOWN=17, BLE_HS_ETIMEOUT_HCI=19, BLE_HS_ENOMEM_EVT=20;
constexpr uint16_t BLE_HS_CONN_HANDLE_NONE = 0xffff;
constexpr unsigned MIN_CHUNKSIZE = 20, RECOVER_RETRY_MAX = 16;
constexpr uint32_t CONGESTION_RETRY_COOLDOWN_US = 20000, CONGESTION_RETRY_MAX_DELAY_US = 200000;

struct Ring {
    std::vector<uint8_t> data;
    size_t available() { return data.size(); }
    size_t peek(uint8_t* out, size_t count) {
        count = std::min(count, data.size());
        std::copy_n(data.begin(), count, out);
        return count;
    }
    size_t consume(size_t count) {
        count = std::min(count, data.size());
        data.erase(data.begin(), data.begin() + count);
        return count;
    }
};
struct Characteristic { uint16_t getHandle() { return 18; } };
struct Server { unsigned disconnects=0; void disconnect(uint16_t handle) {
    assert(handle == 2);
    ++disconnects;
} };
struct Packet { std::vector<uint8_t> bytes; };
static bool fail_allocation=false;
static int host_result=0;
static unsigned host_calls=0;
static std::vector<uint8_t> last_attempt;
static std::function<void()> during_send;
Packet* ble_hs_mbuf_from_flat(const uint8_t* data, size_t length) {
    return fail_allocation ? nullptr : new Packet{{data, data + length}};
}
void os_mbuf_free_chain(Packet* packet) { delete packet; }
int ble_gatts_notify_custom(uint16_t handle, uint16_t attribute, Packet* packet) {
    assert(handle == 2 && attribute == 18);
    ++host_calls;
    last_attempt = packet->bytes;
    delete packet;
    if (during_send) during_send();
    return host_result;
}
const char* hsCodeName(int) { return "test"; }

class BLESerial {
public:
    enum class TxState { Waiting, Staging, Pending, Recovering, Discarding };
    Ring txBuf;
    Characteristic characteristic;
    Characteristic* txChar=&characteristic;
    Server peer;
    Server* server=&peer;
    uint16_t connHandle=2, txChunkSize=23;
    uint8_t pending[64]{};
    size_t pendingLen=0, bytesTx=0, txDrops=0, lowWater=4;
    unsigned txSession=0, txStagedSession=0, txSuccessCount=0, notifyFailedCount=0,
             txRetryCount=0, txAllocFailures=0, emsgSizeRetries=0, timeoutRetries=0, softwareRetries=0, discardStreak=0,
             congestionCount=0, msgSizeCount=0, disconnectCount=0, timeoutCount=0,
             softwareErrorCount=0, unclassifiedCount=0, pacingUpdates=0;
    bool subscribed=true, txClosing=false, txLocked=false;
    int onStatusCode=0, txLastReject=0;
    bool isSubscribed() { return subscribed; }
    void updatePacingAfterSuccess() { ++pacingUpdates; }
    void onCongestion() {}
    void onMessageTooBig() { txChunkSize = MIN_CHUNKSIZE; }
    static void diagnostic(int, const char*, const char*, const char*) {}
    TxState txStaging();
    TxState txPending();
    TxState txRecovering();
    TxState sendStagedNotification();
    void invalidateTxSession();
};
"""

cases = r"""
int main() {
    using State = BLESerial::TxState;
    assert(notificationRetryDelayUs(1) == 20000);
    assert(notificationRetryDelayUs(2) == 40000);
    assert(notificationRetryDelayUs(16) == 200000);
    BLESerial radio;
    radio.txBuf.data = {1, 2, 3};
    assert(radio.txStaging() == State::Staging); // No callback at all.
    assert(radio.bytesTx == 3 && radio.txSuccessCount == 1 && radio.txBuf.data.empty());

    radio.txBuf.data = {4, 5, 6};
    during_send = [&] { assert(radio.bytesTx == 3 && radio.txBuf.available() == 3); };
    assert(radio.txStaging() == State::Staging); // Inline observer cannot consume.
    assert(radio.bytesTx == 6 && radio.txSuccessCount == 2);

    during_send = {};
    radio.txBuf.data = {7, 8, 9};
    fail_allocation = true;
    const auto calls = host_calls;
    assert(radio.txStaging() == State::Recovering);
    assert(host_calls == calls && radio.txLastReject == BLE_HS_ENOMEM && radio.txAllocFailures == 1);
    assert(radio.txBuf.available() == 3 && radio.bytesTx == 6);
    fail_allocation = false;
    host_result = BLE_HS_EBUSY;
    for (unsigned i = 1; i < RECOVER_RETRY_MAX; ++i) {
        assert(radio.txRecovering() == State::Recovering);
        assert(last_attempt == std::vector<uint8_t>({7, 8, 9}));
        assert(radio.txBuf.available() == 3 && radio.bytesTx == 6);
    }
    assert(radio.txRecovering() == State::Waiting);
    assert(radio.txRetryCount == RECOVER_RETRY_MAX);
    assert(radio.txDrops == 3 && radio.txBuf.data.empty() && radio.peer.disconnects == 1);

    radio.invalidateTxSession();
    radio.txBuf.data = {10, 11, 12};
    assert(radio.txStaging() == State::Recovering);
    radio.invalidateTxSession();
    radio.txBuf.data = {13, 14};
    const auto callsBeforeReconnect = host_calls;
    assert(radio.txRecovering() == State::Waiting);
    assert(host_calls == callsBeforeReconnect && radio.txBuf.available() == 2);

    host_result = 0;
    during_send = [&] {
        radio.invalidateTxSession();
        radio.txBuf.data = {15, 16, 17};
    };
    assert(radio.txStaging() == State::Waiting);
    assert(radio.bytesTx == 6 && radio.txBuf.available() == 3);
    during_send = {};
    assert(radio.txStaging() == State::Staging);
    assert(radio.bytesTx == 9 && radio.txSuccessCount == 3 && radio.txBuf.data.empty());

    radio.txChunkSize = 23;
    radio.txBuf.data.assign(25, 18);
    host_result = BLE_HS_EMSGSIZE;
    assert(radio.txStaging() == State::Staging);
    assert(radio.txBuf.available() == 25 && radio.txChunkSize == MIN_CHUNKSIZE);
    host_result = 0;
    assert(radio.txStaging() == State::Staging && last_attempt.size() == MIN_CHUNKSIZE);
    assert(radio.txStaging() == State::Staging && radio.txBuf.data.empty());
    assert(radio.bytesTx == 34 && radio.pacingUpdates == 5);
}
"""

with tempfile.TemporaryDirectory(prefix="bleserial-targeted-tx-") as tmp:
    path = Path(tmp)
    test_source = path / "targeted_tx.cpp"
    test_source.write_text(fixture + implementation + cases, encoding="utf-8")
    binary = path / "targeted_tx"
    subprocess.run(
        [os.environ.get("CXX", "c++"), "-std=c++17", "-Wall", "-Wextra", "-Werror",
         str(test_source), "-o", str(binary)],
        check=True,
    )
    subprocess.run([str(binary)], check=True)
print("Targeted TX acceptance, retries, and session isolation passed.")
