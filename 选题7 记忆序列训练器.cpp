/*
 *  Memory sequence trainer (Simon style)   Mbed OS 6 / LPC1768
 *
 *  Four LEDs, one fixed pitch each (523 / 659 / 784 / 1046 Hz).
 *  A random sequence is played one note at a time: LED on + tone together,
 *  then a silent gap.  The player repeats it with the four answer keys.
 *  All correct -> level +1, one more note appended, whole sequence replayed.
 *  Any wrong key -> falling tone, game over.
 *  Keys are ignored while the sequence is playing; input opens afterwards.
 *  Note length shrinks 0.4s -> 0.25s as the level goes up; gap is half of it.
 *
 *  Tube: left page = level of this run, right page = best level cleared.
 *        The middle dot is ON while the record page is shown.
 *
 *  Wiring (sonar unplugged, p16/p17 now drive two LEDs):
 *    LEDs       p16 p17 p18 p19, each 330 ohm to GND
 *    Tube seg   p5-p12 (a-dp), digits L/M/R = p13/p14/p15, common cathode
 *    Matrix rows R1-R4 = p26-p29 (output), cols C1-C4 = p22-p25 (pull up)
 *    Buzzer     p21, VCC 3.3V, GND common
 *
 *  Keys (S1-S16, row major):
 *    S1-S4 = answer keys for LED 1-4 (first row)
 *    S5    = start / restart (second row, first key)
 *    S6    = wipe the record (second row, second key)
 *    In idle or after a game, any of S1-S5 starts a new game.
 *
 *  Build: Keil Studio / Mbed Studio, mbed-os 6.x, Target = LPC1768
 */

#include "mbed.h"
#include <chrono>

using namespace std::chrono_literals;

/* ==================== 0. Tunable params ==================== */
#define SEG_ACTIVE        1        // common cathode: segment high = on
#define DIGIT_ACTIVE      0        // common cathode: digit low = selected

#define NOTE0_MS          400      // note length at level 1
#define NOTE_MIN_MS       250      // shortest note length
#define NOTE_STEP_MS      25       // shrink per level

#define READY_MS          1000     // quiet pause between two levels / games
#define KEY_FLASH_MS      120      // lamp on time when an answer is right (no sound)
#define FAIL_MS           300      // length of the falling tone

#define MAX_LEN           60       // longest sequence the array can hold

/* four pitches, one per LED */
static const float NOTE_HZ[4] = { 523.25f, 659.25f, 783.99f, 1046.5f };

/* ==================== 1. Tube segments ==================== */
static DigitalOut sgA(p5),  sgB(p6),  sgC(p7),  sgD(p8),
                  sgE(p9),  sgF(p10), sgG(p11), sgDP(p12);
static DigitalOut dg1(p13), dg2(p14), dg3(p15);

/* ==================== 2. Matrix keyboard ==================== */
static DigitalOut r1(p26), r2(p27), r3(p28), r4(p29);
static DigitalOut* rowR[4] = { &r1, &r2, &r3, &r4 };
static DigitalIn c1(p22, PullUp), c2(p23, PullUp), c3(p24, PullUp), c4(p25, PullUp);
static DigitalIn* colC[4] = { &c1, &c2, &c3, &c4 };

/* ==================== 3. LEDs / buzzer ==================== */
static DigitalOut led0(p16), led1(p17), led2(p18), led3(p19);
static DigitalOut* ledPin[4] = { &led0, &led1, &led2, &led3 };
static PwmOut     buzzer(p21);

/* ==================== 4. Matrix scan + debounce ==================== */
class MatrixKeys {
public:
    int poll()                                 // key press edge, 0 if none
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
            return raw;
        }
        return 0;
    }

    int  down()  { return scanOnce(); }         // which key is held right now, 0 = none
    bool idle()  { return scanOnce() == 0; }
    void clear() { _lastRaw = 0; _stable = 0; _cnt = 0; }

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

static MatrixKeys keys;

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
static volatile uint16_t g_dispVal = 0;     // number to show
static volatile uint8_t  g_dpOn    = 0;     // middle dot on = record page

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
    if (idx == 0)      d = (v / 100) % 10;
    else if (idx == 1) d = (v / 10) % 10;
    else               d = v % 10;

    uint8_t code = SEG_CODE[d];
    if (idx == 1 && g_dpOn) code |= 0x80;    // middle dot marks the record page
    writeSeg(code);

    if (idx == 0)      dg1 = DIGIT_ACTIVE;
    else if (idx == 1) dg2 = DIGIT_ACTIVE;
    else               dg3 = DIGIT_ACTIVE;

    idx = (uint8_t)((idx + 1) % 3);
}

/* ==================== 7. Beep ==================== */
static void tone(float hz, int ms)
{
    buzzer.period(1.0f / hz);
    buzzer.write(0.5f);
    ThisThread::sleep_for(std::chrono::milliseconds(ms));
    buzzer.write(0.0f);
}

/* falling tone: one sweep from 800Hz down to 300Hz, no melody */
static void failTone()
{
    const int step = 15;
    for (int i = 0; i < FAIL_MS / step; i++) {
        const float hz = 800.0f - (float)i * (500.0f / (FAIL_MS / step));
        buzzer.period(1.0f / hz);
        buzzer.write(0.5f);
        ThisThread::sleep_for(std::chrono::milliseconds(step));
    }
    buzzer.write(0.0f);
}

/* ==================== 8. Random ==================== */
static uint32_t g_rnd = 1;

static void seedRnd()
{
    g_rnd ^= (uint32_t)g_clock.read_us();     // human timing makes it unpredictable
    g_rnd = g_rnd * 1664525u + 1013904223u;
    if (g_rnd == 0) g_rnd = 0x5A5A5A5Au;
}

static uint8_t rnd4()
{
    g_rnd = g_rnd * 1664525u + 1013904223u;
    return (uint8_t)((g_rnd >> 16) & 0x03);
}

/* ==================== 9. Game state ==================== */
enum State { ST_IDLE, ST_READY, ST_PLAY, ST_INPUT, ST_OVER };

static State    g_state = ST_IDLE;
static uint8_t  g_seq[MAX_LEN];             // whole sequence of this level
static int      g_level = 1;                // level being played = sequence length
static int      g_pass  = 0;                // levels cleared in this run
static int      g_best  = 0;                // best cleared level, RAM only
static int      g_pos   = 0;                // how many notes the player entered
static uint32_t g_ready = 0;                // time the quiet pause started

/* note length for the level about to be played: 400ms -> 250ms */
static int noteMsFor(int pass)
{
    int ms = NOTE0_MS - pass * NOTE_STEP_MS;
    if (ms < NOTE_MIN_MS) ms = NOTE_MIN_MS;
    return ms;
}

/* drop any key still held down, then forget the edge state */
static void flushKeys()
{
    const uint32_t t0 = now_ms();
    while (!keys.idle() && (now_ms() - t0) < 1200u) {
        keys.poll();
        ThisThread::sleep_for(10ms);
    }
    keys.clear();
}

static void playSequence(int len, int noteMs)
{
    const int gapMs = noteMs / 2;           // 0.2s gap while the note is 0.4s
    for (int i = 0; i < len; i++) {
        const uint8_t n = g_seq[i];
        *ledPin[n] = 1;                     // light on ...
        tone(NOTE_HZ[n], noteMs);           // ... and tone at the same time
        *ledPin[n] = 0;
        ThisThread::sleep_for(std::chrono::milliseconds(gapMs));
    }
}

/* quiet pause before a level starts; nothing is played, nothing is counted */
static void enterReady(bool beep)
{
    g_ready = now_ms();
    g_state = ST_READY;
    if (beep) tone(1200.0f, 60);            // short "got it" chirp on a manual start
}

static void startRound()
{
    seedRnd();
    g_pass  = 0;
    g_level = 1;
    g_seq[0] = rnd4();
    g_pos   = 0;
    enterReady(true);
}

/* ==================== 10. main ==================== */
int main()
{
    /* power on: all four light up, one chirp */
    for (int i = 0; i < 4; i++) *ledPin[i] = 1;
    tone(880.0f, 150);
    for (int i = 0; i < 4; i++) *ledPin[i] = 0;

    static Ticker scanTimer;
    scanTimer.attach(&scanISR, 2ms);         // 2ms per digit, 150Hz refresh
    g_clock.start();

    uint32_t dispTick = now_ms();
    bool     showBest = false;

    while (true) {
        const uint32_t now = now_ms();

        /* ---- tube: this run level / best record, swap every 2s ---- */
        if (now - dispTick >= 2000u) {
            dispTick = now;
            showBest = !showBest;
        }
        g_dispVal = (uint16_t)(showBest ? g_best : g_level);
        g_dpOn    = showBest ? 1 : 0;

        /* ---- quiet pause: 1s before each level, no keys read here ---- */
        if (g_state == ST_READY) {
            if (now - g_ready < READY_MS) {
                ThisThread::sleep_for(10ms);
                continue;
            }
            g_state = ST_PLAY;               // fall through: play on the next loop
            continue;
        }

        /* ---- playback: blocking on purpose, keys are ignored ---- */
        if (g_state == ST_PLAY) {
            flushKeys();                     // a key held from the last level does not count
            playSequence(g_level, noteMsFor(g_level - 1));
            flushKeys();
            g_pos   = 0;
            g_state = ST_INPUT;              // answering opens only now
            continue;
        }

        const int k = keys.poll();

        if (g_state == ST_IDLE || g_state == ST_OVER) {
            if (k == 6) {
                g_best = 0;                  // S6 wipe record
            } else if (k >= 1 && k <= 16) {
                startRound();                // any other key starts / restarts
            }
        } else if (g_state == ST_INPUT) {
            if (k >= 1 && k <= 4) {
                const uint8_t n = (uint8_t)(k - 1);
                if (n == g_seq[g_pos]) {
                    *ledPin[n] = 1;                     // lamp only, no tone
                    ThisThread::sleep_for(std::chrono::milliseconds(KEY_FLASH_MS));
                    *ledPin[n] = 0;
                    g_pos++;
                    if (g_pos >= g_level) {             // level cleared
                        g_pass = g_level;
                        if (g_pass > g_best) g_best = g_pass;
                        if (g_level >= MAX_LEN) {
                            g_state = ST_OVER;          // array full, stop here
                        } else {
                            g_level++;
                            g_seq[g_level - 1] = rnd4(); // append one note
                            enterReady(false);          // 1s pause, then replay
                        }
                    }
                } else {
                    failTone();                         // wrong key: falling sweep
                    g_state = ST_OVER;
                }
            }
        }

        ThisThread::sleep_for(10ms);
    }
}
