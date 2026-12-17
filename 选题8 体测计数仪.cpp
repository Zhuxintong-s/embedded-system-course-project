/*
 *  Fitness rep counter  Mbed OS 6 / LPC1768
 *
 *  Record the first reading as initial position. Descend into 20~30cm zone,
 *  then rise back to (head - HEAD_MARGIN) or farther = one rep.
 *  3-digit tube shows count 000-999, short beep per rep.
 *  Keys set target (10/20/30), start/pause/clear; completion tone on target;
 *  60-second mode shows remaining seconds and beeps at timeout.
 *
 *  Wiring (reuse current breadboard):
 *    Tube segments a-dp = p5-p12, digits L/M/R = p13/p14/p15 (common cathode)
 *    Matrix rows R1-R4 = p26-p29 (output), cols C1-C4 = p22-p25 (pull-up input)
 *    Buzzer I/O = p21 (VCC 3.3V, GND common)
 *    Sonar: Trig = p16, Echo = p17 (Echo 5V, divide to 3.3V with 1k+2k)
 *    LEDs: red = p18 (running), green = p19 (done/timeout), each 330 ohm
 *
 *  Keys (S1-S16, row major):
 *    S1 = start / pause
 *    S2 = clear (count back to 0, idle)
 *    S3 = set target 10 reps
 *    S4 = set target 20 reps
 *    S5 = set target 30 reps
 *    S6 = start 60-second test
 *
 *  Build: Keil Studio / Mbed Studio, mbed-os 6.x, Target = LPC1768
 */

#include "mbed.h"
#include <chrono>

using namespace std::chrono_literals;

/* ==================== 0. Tunable params ==================== */
#define SEG_ACTIVE        1        // common cathode: segment high = on (set 0 for anode)
#define DIGIT_ACTIVE      0        // common cathode: digit low = selected (set 1 for anode)

#define SAMPLE_MS         50       // sample interval 50ms
#define ZONE_LO           20.0f    // valid zone lower edge (cm)
#define ZONE_HI           30.0f    // valid zone upper edge (cm)
#define HEAD_MARGIN       3.0f     // rise back to (head - this) cm or farther = back to start
#define TEST_MS           60000u   // 60-second test length

/* ==================== 1. Tube segments ==================== */
static DigitalOut sgA(p5),  sgB(p6),  sgC(p7),  sgD(p8),
                  sgE(p9),  sgF(p10), sgG(p11), sgDP(p12);
static DigitalOut dg1(p13), dg2(p14), dg3(p15);

/* ==================== 2. Matrix keyboard ==================== */
static DigitalOut r1(p26), r2(p27), r3(p28), r4(p29);
static DigitalOut* rowR[4] = { &r1, &r2, &r3, &r4 };
static DigitalIn c1(p22, PullUp), c2(p23, PullUp), c3(p24, PullUp), c4(p25, PullUp);
static DigitalIn* colC[4] = { &c1, &c2, &c3, &c4 };

/* ==================== 3. Buzzer / sonar / LEDs ==================== */
static PwmOut     buzzer(p21);
static DigitalOut trig(p16);
static DigitalIn  echo(p17);
static DigitalOut ledRed(p18), ledGreen(p19);

/* ==================== 4. Matrix scan + debounce ==================== */
class MatrixKeys {
public:
    int poll()
    {
        const int raw = scanOnce();
        if (raw == _lastRaw) {
            if (_cnt < DEBOUNCE_CNT) _cnt++;
        } else {
            _lastRaw = raw;
            _cnt = 0;
        }
        if (_cnt >= DEBOUNCE_CNT && raw != _stable) {
            _stable = raw;
            return raw;                        // report edge once only
        }
        return 0;
    }

private:
    enum { DEBOUNCE_CNT = 2 };

    int scanOnce()
    {
        for (int r = 0; r < 4; r++) {
            for (int i = 0; i < 4; i++) *rowR[i] = 1;
            *rowR[r] = 0;
            for (int c = 0; c < 4; c++) {
                if (colC[c]->read() == 0) {
                    for (int i = 0; i < 4; i++) *rowR[i] = 1;
                    return r * 4 + c + 1;
                }
            }
        }
        for (int i = 0; i < 4; i++) *rowR[i] = 1;
        return 0;
    }

    int _lastRaw = 0, _stable = 0, _cnt = 0;
};

/* ==================== 5. Tube glyph table ==================== */
// bit0=a ... bit6=g bit7=dp, 1 = on
static const uint8_t SEG_CODE[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static void writeSeg(uint8_t v)
{
    sgA  = (v & 0x01) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgB  = (v & 0x02) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgC  = (v & 0x04) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgD  = (v & 0x08) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgE  = (v & 0x10) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgF  = (v & 0x20) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgG  = (v & 0x40) ? SEG_ACTIVE : !SEG_ACTIVE;
    sgDP = (v & 0x80) ? SEG_ACTIVE : !SEG_ACTIVE;
}

/* ==================== 6. Display scan (Ticker 2ms) ==================== */
static volatile uint16_t g_dispVal = 0;     // integer to show

static Timer    g_clock;
static uint32_t now_ms() { return (uint32_t)g_clock.read_ms(); }

static void scanISR()
{
    static uint8_t idx = 0;
    dg1 = !DIGIT_ACTIVE;
    dg2 = !DIGIT_ACTIVE;
    dg3 = !DIGIT_ACTIVE;

    const uint16_t v = g_dispVal;
    uint8_t d = 0;
    if (idx == 0)      d = v / 100;
    else if (idx == 1) d = (v / 10) % 10;
    else               d = v % 10;
    writeSeg(SEG_CODE[d % 10]);              // fixed 3 digits, leading zero on

    if (idx == 0)      dg1 = DIGIT_ACTIVE;
    else if (idx == 1) dg2 = DIGIT_ACTIVE;
    else               dg3 = DIGIT_ACTIVE;

    idx = (uint8_t)((idx + 1) % 3);
}

/* ==================== 7. Sonar distance ==================== */
// return distance cm; -1 on no echo
static float measureCm()
{
    trig = 0; wait_us(2);
    trig = 1; wait_us(10); trig = 0;          // 10us trigger pulse

    Timer t; t.start();
    while (!echo.read()) {
        if (t.read_us() > 30000) return -1.0f;   // wait rising edge, 30ms timeout
    }
    const uint32_t t0 = t.read_us();
    while (echo.read()) {
        if (t.read_us() - t0 > 25000) return -1.0f;  // echo high max 25ms
    }
    const uint32_t us = t.read_us() - t0;
    return us / 58.0f;                        // round trip, about 58us/cm
}

/* ==================== 8. Buzzer ==================== */
static void tone(float freqHz, int ms)
{
    buzzer.period(1.0f / freqHz);
    buzzer.write(0.5f);
    ThisThread::sleep_for(std::chrono::milliseconds(ms));
    buzzer.write(0.0f);
}

/* ==================== 9. State ==================== */
enum Mode { M_IDLE, M_RUN, M_DONE };

static Mode     g_mode    = M_IDLE;
static int16_t  g_count   = 0;             // current rep count
static int16_t  g_target  = 10;            // target reps 10/20/30
static int      g_stage   = 0;             // 0=wait descent into zone, 1=waiting back to head
static float   g_head    = 0.0f;          // recorded initial position (head) distance (cm)
static bool     g_sixty   = false;         // 60-second mode
static bool     g_paused  = false;        // paused
static uint32_t g_usedMs  = 0;             // elapsed ms in 60s test (frozen on pause)
static uint32_t g_tickMs  = 0;             // last wall-clock tick for 60s test
static uint32_t g_lastSample = 0;
static int16_t  g_idleDisp = 0;            // idle screen: 000, or selected target 010/020/030

static void led(bool red, bool green)
{
    ledRed   = red;
    ledGreen = green;
}

// completion tone: C5 E5 G5 C6
static void doneTone()
{
    tone(523.25f, 120);
    tone(659.25f, 120);
    tone(783.99f, 120);
    tone(1046.5f, 250);
}

static void resetAll()
{
    g_count  = 0;
    g_stage  = 0;
    g_head   = 0.0f;
    g_sixty  = false;
    g_paused = false;
    g_usedMs = 0;
    g_idleDisp = 0;
    g_mode   = M_IDLE;
    led(false, false);
}

/* ==================== 10. main ==================== */
int main()
{
    /* power-on self test: both LEDs flash, one beep */
    led(true, true);
    tone(880.0f, 150);
    led(false, false);

    static Ticker scanTimer;
    scanTimer.attach(&scanISR, 2ms);          // 2ms per digit, 150Hz refresh

    g_clock.start();

    MatrixKeys keys;
    resetAll();

    while (true) {
        const uint32_t now = now_ms();

        /* ---- 60s test: count real elapsed time, not sample ticks ---- */
        if (g_mode == M_RUN && g_sixty && !g_paused) {
            const uint32_t dt = now - g_tickMs;
            g_tickMs = now;
            if (g_usedMs + dt >= TEST_MS) g_usedMs = TEST_MS;
            else                          g_usedMs += dt;
        } else {
            g_tickMs = now;                   // keep baseline, pause eats no time
        }

        const int k = keys.poll();

        /* ---- keys ---- */
        if (g_mode == M_IDLE) {
            if (k == 3) {                         // S3: target = 10, show 010
                g_target = 10;
                g_idleDisp = 10;
                tone(1200.0f, 60);
            } else if (k == 4) {                  // S4: target = 20, show 020
                g_target = 20;
                g_idleDisp = 20;
                tone(1200.0f, 60);
            } else if (k == 5) {                  // S5: target = 30, show 030
                g_target = 30;
                g_idleDisp = 30;
                tone(1200.0f, 60);
            } else if (k == 1) {                  // S1: start normal count
                g_sixty  = false;
                g_paused = false;
                g_count  = 0;
                g_stage  = 0;
                g_head   = 0.0f;
                g_mode   = M_RUN;
                led(true, false);
                tone(1200.0f, 60);
            } else if (k == 6) {                  // S6: start 60s test
                g_sixty  = true;
                g_paused = false;
                g_count  = 0;
                g_stage  = 0;
                g_head   = 0.0f;
                g_usedMs = 0;
                g_tickMs = now;
                g_mode   = M_RUN;
                led(true, false);
                tone(1200.0f, 60);
            } else if (k == 2) {                  // S2: clear
                resetAll();
            }
        } else if (g_mode == M_RUN) {
            if (k == 1) {                         // S1: pause / resume
                g_paused = !g_paused;
                tone(1200.0f, 60);
            } else if (k == 2) {                  // S2: clear back to idle
                resetAll();
            }
        } else { /* M_DONE */
            if (k == 1 || k == 2) resetAll();
        }

        /* ---- 50ms sample + two-step: into zone -> back to recorded start ---- */
        if (g_mode == M_RUN && !g_paused && (now - g_lastSample >= SAMPLE_MS)) {
            g_lastSample = now;
            const float d = measureCm();
            if (d >= 0.0f) {
                if (g_stage == 0) {
                    // first reading = recorded initial position (head);
                    // never arm on the same sample that records it
                    if (g_head == 0.0f) {
                        g_head = d;
                    } else if (d >= ZONE_LO && d <= ZONE_HI) {
                        g_stage = 1;                // step1: valid descent
                    }
                } else {
                    // step2: back to head or farther (one-sided threshold)
                    if (d >= g_head - HEAD_MARGIN) {
                        if (g_count < 999) g_count++;
                        tone(1200.0f, 60);            // short beep per rep
                        g_stage = 0;
                    }
                }
            }
        }

        /* ---- finish check ---- */
        if (g_mode == M_RUN) {
            if (g_sixty) {
                if (g_usedMs >= TEST_MS) {
                    g_mode = M_DONE;
                    led(false, true);
                    doneTone();
                }
            } else if (g_count >= g_target) {
                g_mode = M_DONE;
                led(false, true);
                doneTone();
            }
        }

        /* ---- display ---- */
        switch (g_mode) {
            case M_IDLE: g_dispVal = g_idleDisp; break;
            case M_RUN:
                if (g_sixty) g_dispVal = (TEST_MS - g_usedMs + 999u) / 1000u;  // seconds left
                else         g_dispVal = g_count;
                break;
            default:     g_dispVal = g_count; break;
        }

        ThisThread::sleep_for(10ms);
    }
}
