// g++ -std=c++11 -Isrc test/bookoo.cpp -o /tmp/bookoo-test && /tmp/bookoo-test
#include <cassert>
#include <cstring>
#include "Bookoo.h"
#define LOW 0
#define HIGH 1
#define BREWMODE 1
#define BREWSWITCHTYPE 1
using boolean = bool;
#include "brewscaleini.h"
Bookoo::Shot shot;
Bookoo::Reading sample;
int goal100 = 3600, commands = 0;
bool clockRunning = false, sensorError = false, emergencyStop = false;
uint32_t pending = 0;
void Bookoo::requestTare(uint32_t id) { pending = id; }
void Bookoo::cancelTare() { pending = 0; }
Bookoo::Reading Bookoo::read() { return sample; }
int retrySetting = Bookoo::defaultRetrySeconds;
int Bookoo::retrySeconds() { return retrySetting; }
int Bookoo::goal() { return goal100; }
void Bookoo::prepareTimer() { assert(!clockRunning); }
void Bookoo::timer(bool start) { ++commands; clockRunning = start; }
uint32_t t = 0;
uint32_t millis() { return t; }
int pins[40] = {};
int digitalRead(int pin) { return pins[pin]; }
void digitalWrite(int pin, int value) { pins[pin] = value; }
void debugPrintln(const char *) {}
struct { void SetMode(int) {} } bPID;
int backflushState = 10, backflushON, offlineMode, maxflushCycles = 1;
int pidMode, pidOutput, flushCycles, FILLTIME = 5000, flushTime = 5000;
int relayON = HIGH, relayOFF = LOW, OnlyPID, brewDetected;
bool movingAverageInitialized = true, coldstart;
double preinfusion = 2, preinfusionpause = 1, brewtime = 25;
#include "brewvoid.h"

void tick(uint32_t delta, int weight = 0) {
    t += delta;
    sample.grams100 = weight;
    sample.received = t;
    sample.valid = true;
    brew();
}
void releaseSwitch() {
    pins[39] = LOW;
    tick(1);
    assert(!clockRunning && !pins[32] && !pins[33] && brewcounter == kBrewIdle);
}
void normalStart() {
    pins[39] = HIGH;
    tick(1, 14200);
    assert(pending && shot.taring && !pins[33] && !pins[32]);
    tick(50); // A zero from before the write is not a confirmation.
    assert(shot.taring && !pins[33]);
    sample.tareId = pending;
    tick(50, 51);
    assert(shot.taring && !pins[33]);
    tick(50);
    assert(!pending && shot.active && !pins[33] && !clockRunning);
    tick(1);
}
void retryRelease() {
    pins[39] = LOW;
    brew();
    t+=90; brew();
    assert(brewcounter==kBrewIdle && !pins[33]);
}
int main() {
    uint8_t frame[20] = {3,11,0,0,0,1,'+',0,14,16};
    for (int i=0; i<19; ++i) frame[19] ^= frame[i];
    int weight;
    assert(Bookoo::decode(frame,20,weight) && weight == 3600);
    frame[6]='-';
    assert(!Bookoo::decode(frame,20,weight));
    frame[19] ^= '+' ^ '-';
    assert(Bookoo::decode(frame,20,weight) && weight == -3600);
    assert(!Bookoo::decode(frame,19,weight));
    releaseSwitch();
    normalStart();
    assert(pins[32] && pins[33] && !clockRunning);
    tick(1999,100); tick(1,100);
    assert(pins[32] && !pins[33] && !clockRunning && shot.time(t)==0);
    tick(999,120); tick(1,120);
    assert(clockRunning && pins[33] && shot.time(t)==0);
    tick(21000,3599);
    assert(clockRunning && pins[33]);
    tick(100,3600);
    assert(!pins[32] && !pins[33] && !clockRunning && shot.elapsed==21100);
    tick(1000);
    assert(!pins[33] && commands==2);
    releaseSwitch();
    pins[39]=HIGH;
    tick(1,13000);
    sample.tareId = pending;
    tick(1999,13000);
    assert(shot.taring && !pins[33]);
    tick(1,13000);
    assert(!pins[33] && !pending && !strcmp(shot.status,"Tare timeout"));
    retryRelease();
    pins[39]=HIGH;
    tick(100,13000); tick(1,13005);
    assert(shot.manual && pins[33] && !pending);
    tick(1,16600);
    assert(!pins[33] && !strcmp(shot.status,"Target reached"));
    releaseSwitch();
    pins[39]=HIGH;
    t+=1200; brew();
    assert(!pins[33] && !strcmp(shot.status,"Scale offline"));
    tick(10); tick(1);
    assert(!pins[33] && !shot.active);
    pins[39]=LOW; tick(1);
    pins[39]=HIGH; tick(5); // bounce
    assert(!shot.active && !pins[33]);
    retryRelease();
    t=shot.rejectedAt+5001;
    sample.valid=false; pins[39]=HIGH; brew();
    assert(!shot.active && shot.retry && !pins[33]);
    retryRelease();
    pins[39]=HIGH; brew(); brew();
    assert(shot.active && shot.manual && pins[33] && !pending);
    tick(1000,3599);
    assert(pins[33]);
    tick(1,3600);
    assert(!pins[33] && !strcmp(shot.status,"Target reached"));
    releaseSwitch();
    pins[39]=HIGH;
    sample.valid=false; brew();
    retryRelease();
    emergencyStop=true;
    pins[39]=HIGH; brew(); brew();
    assert(!pins[33] && !shot.retry && !shot.active);
    emergencyStop=false;
    releaseSwitch();
    normalStart(); t+=1200; brew();
    assert(pins[33] && shot.active && !clockRunning);
    t+=800; brew(); brew();
    assert(!pins[33] && shot.active);
    t+=1000; brew(); brew();
    assert(pins[33] && clockRunning);
    t+=24999; brew();
    assert(pins[33] && clockRunning);
    ++t; brew();
    assert(!pins[33] && !clockRunning && shot.elapsed==25000);
    releaseSwitch();
    // With no infusion, even a configured pause must not delay extraction.
    preinfusion = 0;
    for (int pause = 0; pause <= 3; pause += 3) {
        preinfusionpause = pause;
        normalStart();
        assert(pins[33] && pins[32] && clockRunning && shot.time(t) == 0);
        tick(400, 3599);
        assert(clockRunning && shot.time(t) == 400);
        tick(100, 3600);
        assert(!clockRunning && !pins[33] && !pins[32] && shot.elapsed == 500);
        releaseSwitch();
    }
    preinfusionpause = 0;
    normalStart();
    sample.valid=false; t+=2000; brew();
    assert(pins[33] && clockRunning);
    tick(1,3601);
    assert(!pins[33] && !strcmp(shot.status,"Target reached"));
    releaseSwitch();
    normalStart(); sample.valid=false; brew();
    pins[39]=LOW; brew();
    assert(!pins[33] && !pins[32] && !clockRunning);
    releaseSwitch();
    normalStart(); tick(25000,2500);
    assert(!pins[33] && !strcmp(shot.status,"Time limit"));
    releaseSwitch();
    normalStart(); tick(100,-300);
    assert(!pins[33] && !strcmp(shot.status,"Cup removed"));
    releaseSwitch();
    normalStart(); releaseSwitch();
    assert(!strcmp(shot.status,"Manual stop"));
    pins[34]=HIGH;
    tick(1);
    assert(pins[33] && !pins[32] && !clockRunning);
    pins[34]=LOW;
    releaseSwitch();
    assert(retrySetting == 5 && !Bookoo::validRetry(0) && !Bookoo::validRetry(31));
    for (int seconds = 1; seconds <= 30; ++seconds) {
        assert(Bookoo::validRetry(seconds));
        retrySetting = seconds;
        sample.valid = false;
        pins[39] = HIGH; brew();
        assert(shot.retryLeft(t) == seconds * 1000U);
        retryRelease();
        retrySetting = 5; // Do not change a countdown already in progress.
        t = shot.rejectedAt + seconds * 1000U - 1;
        assert(shot.retryLeft(t) == 1);
        pins[39] = HIGH; brew(); brew();
        assert(shot.manual && pins[33] && clockRunning);
        releaseSwitch();
        retrySetting = seconds;
        sample.valid = false;
        pins[39] = HIGH; brew();
        retryRelease();
        t = shot.rejectedAt + seconds * 1000U;
        assert(shot.retryLeft(t) == 0);
        pins[39] = HIGH; brew(); brew();
        assert(!shot.manual && !pins[33]);
        retryRelease();
        t += seconds * 1000U;
    }
    retrySetting = 5;
    // A retry across millis() wrap can be stopped manually without BLE.
    t=UINT32_MAX-40;
    sample.valid=false; pins[39]=HIGH; brew();
    retryRelease();
    pins[39]=HIGH; brew(); brew();
    assert(shot.manual && pins[33] && pins[32]);
    pins[39]=LOW; brew();
    assert(!pins[33] && !pins[32]);
    goal100=0;
    sample.valid=false;
    pins[39]=HIGH;
    brew(); brew();
    assert(pins[33] && !clockRunning);
    t+=25000; brew();
    assert(!pins[33]);
}
