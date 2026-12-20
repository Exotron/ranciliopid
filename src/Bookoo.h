#pragma once
#include <stdint.h>
#include <stddef.h>

namespace Bookoo {
// BOOKOO Themis Ultra, 0x0FFE / FF11. Weight is in hundredths of a gram.
// https://github.com/BooKooCode/OpenSource/blob/main/bookoo_ultra_scale/protocols.md
struct Reading {
    int grams100 = 0;
    uint32_t received = 0, timerMs = 0, tareId = 0;
    bool valid = false;
    bool fresh(uint32_t now) const { return valid && now - received < 1200; }
};

inline bool decode(const uint8_t *p, size_t n, int &weight) {
    if (n != 20 || p[0] != 3 || p[1] != 11) return false;
    uint8_t check = 0;
    for (size_t i = 0; i < n; ++i) check ^= p[i];
    if (check || (p[6] != 0 && p[6] != '+' && p[6] != '-')) return false;
    int raw = (p[7] << 16) | (p[8] << 8) | p[9];
    if (raw > 300000) return false;
    weight = p[6] == '-' ? -raw : raw;
    return true;
}

// A tare request is acknowledged only by a new reading after the BLE write.
void requestTare(uint32_t id);
void cancelTare();

constexpr int defaultRetrySeconds = 5;
inline bool validRetry(int seconds) { return seconds >= 1 && seconds <= 30; }
int retrySeconds();

struct Shot {
    int target = 0, baseline = 0;
    bool active = false, running = false, taring = false, manual = false;
    bool retry = false, released = false;
    uint32_t retryWindow = 0;
    uint32_t rejectedAt = 0, releasedAt = 0, requestedAt = 0, tareId = 0;
    uint32_t infusion = 0, pause = 0;
    uint32_t started = 0, elapsed = 0, limit = 0;
    const char *status = "Idle";

    uint32_t retryLeft(uint32_t now) const {
        const uint32_t age = now - rejectedAt;
        return retry && age < retryWindow ? retryWindow - age : 0;
    }
    void reject(uint32_t now, const char *reason) {
        if (taring) cancelTare();
        taring = false;
        retry = true;
        released = false;
        // Keep the current countdown fixed if the setting changes meanwhile.
        retryWindow = retrySeconds() * 1000U;
        rejectedAt = now;
        status = reason;
    }
    void accept() {
        taring = false;
        active = true;
        status = "Preinfusion";
    }
    void begin(int goal, const Reading &r, uint32_t now, uint32_t maxMs) {
        manual = goal > 0 && goal == target && retryLeft(now) && released;
        retry = false;
        target = goal;
        elapsed = 0;
        limit = maxMs;
        baseline = 0;
        if (goal < 0) { status = "Storage error"; return; }
        if (!goal || manual) {
            // If tare failed with the cup still on the scale, measure the
            // difference from its last fresh reading before pumping.
            if (manual && r.fresh(now)) baseline = r.grams100;
            accept();
            return;
        }
        if (!r.fresh(now)) { reject(now, "Scale offline"); return; }
        taring = true;
        status = "Taring";
        requestedAt = now;
        if (++tareId == 0) ++tareId;
        requestTare(tareId);
    }
    void checkTare(const Reading &r, uint32_t now) {
        if (now - requestedAt >= 2000) { reject(now, "Tare timeout"); return; }
        if (!r.fresh(now)) { reject(now, "Scale offline"); return; }
        if (r.tareId != tareId || r.grams100 < -50 || r.grams100 > 50) return;
        cancelTare();
        accept();
    }
    void startTimer(uint32_t now) {
        started = now;
        running = true;
        status = "Extracting";
    }
    const char *stopReason(const Reading &r, uint32_t now) const {
        // The scale is mandatory at start only. A dropout must neither
        // stop the shot nor reset its original time limit.
        if (target && r.fresh(now)) {
            if (r.grams100 - baseline < -200) return "Cup removed";
            if (r.grams100 - baseline >= target) return "Target reached";
        }
        if (running && now - started >= limit) return "Time limit";
        return nullptr;
    }
    uint32_t time(uint32_t now) const { return running ? now - started : elapsed; }
    void finish(uint32_t now, const char *reason) {
        elapsed = time(now);
        running = active = false;
        status = reason;
    }
};

void setup();
int goal();
bool save(int grams100, int seconds);
Reading read();
void prepareTimer();
void timer(bool start);
}
