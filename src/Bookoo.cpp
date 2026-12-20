#include "Bookoo.h"
#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <atomic>

namespace Bookoo {
static std::atomic<int> target{0};
static QueueHandle_t samples;
static TaskHandle_t worker;
static Preferences prefs;
static std::atomic<int> retrySetting{defaultRetrySeconds};
static std::atomic<uint32_t> requested{0}, sent{0};

void requestTare(uint32_t id) {
    requested.store(id);
    if (worker) xTaskNotify(worker, 1, eSetValueWithOverwrite);
}

void cancelTare() {
    requested.store(0);
}

int goal() { return target.load(); }

int retrySeconds() { return retrySetting.load(); }

bool save(int value, int seconds) {
    if (!worker || !validRetry(seconds)) return false;
    if (value != 0 && (value < 100 || value > 50000)) return false;
    if (seconds != retrySeconds()) {
        if (prefs.putInt("retrySec", seconds) != sizeof(int)) return false;
        retrySetting.store(seconds);
    }
    if (value == goal()) return true;
    if (prefs.putInt("goal", value) != sizeof(int)) return false;
    target.store(value);
    return true;
}

Reading read() {
    Reading r;
    if (samples) xQueuePeek(samples, &r, 0);
    return r;
}

static void notify(NimBLERemoteCharacteristic *, uint8_t *data, size_t len, bool) {
    Reading r;
    r.tareId = sent.load();
    if (!decode(data, len, r.grams100)) return;
    r.timerMs = (data[2] << 16) | (data[3] << 8) | data[4];
    r.received = millis();
    r.valid = true;
    xQueueOverwrite(samples, &r);
}

class Connection : public NimBLEClientCallbacks {
    void onDisconnect(NimBLEClient *) override { xQueueReset(samples); }
};

// Only the worker touches BLE. Connection attempts and GATT writes must
// never delay the PID loop or a pump stop.
void prepareTimer() {
    if (worker) xTaskNotify(worker, 6, eSetValueWithOverwrite);
}

void timer(bool start) {
    if (worker) xTaskNotify(worker, start ? 4 : 5, eSetValueWithOverwrite);
}

static bool command(NimBLERemoteCharacteristic *ch, uint8_t op) {
    uint8_t packet[] = {3, 10, op, 0, 0, uint8_t(3 ^ 10 ^ op)};
    return ch->writeValue(packet, sizeof(packet), ch->canWrite());
}

static void run(void *) {
    while (goal() <= 0) delay(500);
    NimBLEDevice::init("Silvia");
    auto scan = NimBLEDevice::getScan();
    scan->setActiveScan(true);
    scan->setMaxResults(24);
    auto client = NimBLEDevice::createClient();
    if (!client) { vTaskDelete(nullptr); return; }
    static Connection connection;
    client->setClientCallbacks(&connection, false);
    client->setConnectTimeout(4);
    for (;;) {
        delay(1000);
        if (goal() <= 0) continue;
        auto found = scan->start(3, false);
        for (int i = 0; i < found.getCount(); ++i) {
            auto device = found.getDevice(i);
            auto name = device.getName();
            if (strncasecmp(name.c_str(), "BOOKOO", 6) != 0) continue;
            if (client->connect(&device)) break;
        }
        scan->clearResults();
        if (!client->isConnected()) continue;
        auto svc = client->getService("0ffe");
        auto data = svc ? svc->getCharacteristic("ff11") : nullptr;
        auto ctrl = svc ? svc->getCharacteristic("ff12") : nullptr;
        uint32_t op;
        xTaskNotifyWait(0, UINT32_MAX, &op, 0);
        if (goal() && ctrl && data && data->canNotify() && data->subscribe(true, notify)) {
            bool prepared = false;
            uint32_t connected = millis();
            while (client->isConnected() && goal()) {
                if (xTaskNotifyWait(0, UINT32_MAX, &op, pdMS_TO_TICKS(100))) {
                    if (op == 1) {
                        const uint32_t id = requested.load();
                        if (id && command(ctrl, 1)) sent.store(id);
                        continue;
                    }
                    // Prepare during preinfusion if possible. No tare command:
                    // liquid already in the cup counts toward the target.
                    if (op == 6 || (op == 4 && !prepared)) {
                        command(ctrl, 5);
                        prepared = command(ctrl, 6);
                    }
                    if (op != 6) {
                        command(ctrl, op);
                        prepared = false;
                    }
                }
                Reading r = read();
                if (millis() - (r.valid ? r.received : connected) > 4000) break;
            }
        }
        xQueueReset(samples);
        if (client->isConnected()) client->disconnect();
        while (client->isConnected()) delay(100);
    }
}

void setup() {
    if (!prefs.begin("bookoo", false)) { target.store(-1); return; }
    int seconds = prefs.getInt("retrySec", defaultRetrySeconds);
    if (validRetry(seconds)) retrySetting.store(seconds);
    int saved = prefs.getInt("goal", 0);
    target.store(saved == 0 || (saved >= 100 && saved <= 50000) ? saved : -1);
    samples = xQueueCreate(1, sizeof(Reading));
    if (samples) xTaskCreate(run, "bookoo", 5120, nullptr, 1, &worker);
}
}
