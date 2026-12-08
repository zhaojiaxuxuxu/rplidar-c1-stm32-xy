#include <Arduino.h>
#include <HardwareTimer.h>
#include <cstdio>
#include <cstring>

// Tutorial Board v1.2, M1=X and M2=Y. Confirm fitted drivers and direction.
constexpr int stepPin[] = {PC9, PC6}, dirPin[] = {PC8, PD15};
constexpr int enablePin[] = {PA8, PC7}, limitPin[] = {PE1, PE2, PE3, PE4};
constexpr bool commissioned = false; // TODO set only after bench checks
constexpr int tickHz = 10000, maxRate = 1000;
HardwareTimer pulseTimer(TIM3);
volatile int rate[2]{}, position[2]{}, remaining = 0, limits = 0;
volatile bool armed = false;
int phase[2]{}, direction[2]{};
unsigned lastSeq = 0;

void pulseTick() {
    int mask = 0;
    for (int i = 0; i < 4; ++i)
        if (!digitalRead(limitPin[i])) mask |= 1 << i;
    limits = mask;
    if (!remaining || mask) armed = false;
    if (remaining) --remaining;
    for (int i = 0; i < 2; ++i) {
        digitalWrite(stepPin[i], LOW);
        digitalWrite(enablePin[i], armed ? LOW : HIGH);
        if (!armed || !rate[i]) {
            phase[i] = 0;
            continue;
        }
        int sign = rate[i] > 0 ? 1 : -1;
        if (direction[i] != sign) {
            direction[i] = sign;
            digitalWrite(dirPin[i], sign > 0);
            phase[i] = 0;
            continue;
        }
        phase[i] += abs(rate[i]);
        if (phase[i] >= tickHz) {
            phase[i] -= tickHz;
            digitalWrite(stepPin[i], HIGH);
            position[i] += sign;
        }
    }
}

void command(const char *line) {
    unsigned seq;
    int x, y;
    char extra;
    noInterrupts();
    if (!strcmp(line, "ARM") && commissioned && !limits && !armed) {
        rate[0] = rate[1] = 0;
        remaining = 2500;
        armed = true;
        lastSeq = 0;
    } else if (armed && sscanf(line, "V %u %d %d %c", &seq, &x, &y, &extra) == 3 &&
               seq > lastSeq && x >= -maxRate && x <= maxRate && y >= -maxRate && y <= maxRate) {
        rate[0] = x;
        rate[1] = y;
        lastSeq = seq;
        remaining = 2500;
    } else {
        armed = false; // STOP, malformed, stale, or out-of-range
    }
    interrupts();
}

void setup() {
    for (int i = 0; i < 2; ++i) {
        digitalWrite(enablePin[i], HIGH);
        pinMode(enablePin[i], OUTPUT);
        pinMode(stepPin[i], OUTPUT);
        pinMode(dirPin[i], OUTPUT);
    }
    for (auto pin : limitPin) pinMode(pin, INPUT_PULLDOWN);
    Serial.begin(115200);
    pulseTimer.setOverflow(tickHz, HERTZ_FORMAT);
    pulseTimer.attachInterrupt(pulseTick);
    pulseTimer.resume();
    IWDG->KR = 0x5555;
    IWDG->PR = 3;
    IWDG->RLR = 1000;
    IWDG->KR = 0xCCCC;
}

void loop() {
    static char buf[64];
    static size_t used = 0;
    static bool overflow = false;
    static uint32_t previous = 0;
    IWDG->KR = 0xAAAA;
    for (int budget = 64; budget && Serial.available(); --budget) {
        int c = Serial.read();
        if (c == '\n') {
            buf[used] = 0;
            command(overflow ? "STOP" : buf);
            used = 0;
            overflow = false;
        } else if (c < 32 || c > 126 || used >= sizeof(buf)-1) {
            overflow = true;
            armed = false;
        } else buf[used++] = char(c);
    }
    if (millis() - previous >= 50 && Serial) {
        previous = millis();
        noInterrupts();
        int x = position[0], y = position[1], mask = limits, active = armed;
        interrupts();
        char packet[96];
        snprintf(packet, sizeof(packet), "T %lu %d %d %d %d %u\n",
                 (unsigned long)previous, x, y, mask, active, lastSeq);
        Serial.print(packet);
    }
}
