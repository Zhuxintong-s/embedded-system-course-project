/* =============================================================================
 *  大作业  选题一：多人抢答器（三位选手）
 *  平台 : mbed Studio + Mbed OS 6.x      目标板 : mbed LPC1768
 *
 *  题目要求（大作业指导书）：
 *    · 3 个按键作为 1~3 号选手的抢答键，另设主持人键（开始、复位）
 *    · 主持人按下开始键后蜂鸣器响一声，进入可抢答状态
 *    · 最先被扫描到的选手判为抢答成功：数码管显示组号，蜂鸣器按组号响 1~3 声
 *    · 在主持人开始之前有人按键，判该组犯规，锁定该组并给出低沉报警音
 *    · 用 LED 分别指示“可抢答 / 已抢答 / 犯规”三种状态
 *    · 键盘扫描周期 ≤ 10 ms，同一时刻两键的判定误差 ≤ 5 ms
 *    · 开始后 10 秒无人按键，超时提示并回到待命
 *
 *  接线：
 *  ---------------------------------------------------------------------------
 *  4x4 矩阵按键   R1~R4 (输入，上拉) : p5  p6  p7  p8
 *                 C1~C4 (输出，扫描) : p9  p10 p11 p12
 *                 S1~S3  = 1~3 号选手抢答键（第一排左三颗）
 *                 S13    = 主持人“开始”（第四排左一）
 *                 S14    = 主持人“复位”（第四排左二）
 *  3 位数码管     段 a b c d e f g dp : p13 p14 p15 p16 p17 p18 p19 p20
 *                 位 左 中 右 : p21 p22 p23（本实验箱实测接法）
 *  蜂鸣器         p24   （无源，低电平触发模块，静音保持高电平）
 *  状态指示灯     可抢答 p25（绿） 已抢答 p26（黄） 犯规 p27（红）
 *                 引脚 → 330Ω → LED 长脚 → 短脚 → GND
 *  ---------------------------------------------------------------------------
 *
 *  操作：
 *    上电自检（888、三个灯全亮、响一声）→ 显示“---”待命
 *    主持人按 S13 → 响一声，进入可抢答，绿灯亮，数码管 10 秒倒计时
 *    选手按 S1~S3 → 最先按下的组获胜：数码管显示组号，黄灯亮，蜂鸣器响 N 声
 *    开始前抢按   → 判该组犯规：数码管显示组号，红灯亮，低沉报警音，锁定
 *    主持人按 S14 → 复位回到待命
 *    10 秒无人按   → 低音提示，回到待命
 *
 *  核对按键：把 KEY_TEST_MODE 改成 1 烧进去，按哪个键数码管就显示它的 S 号。
 *            按 S1/S2/S3 应显示 1/2/3，按 S13/S14 应显示 13/14。
 *            如果显示的不是这个数，把实际显示的数字记下来，改 KEY_VALUE 表即可。
 * ============================================================================= */

#include "mbed.h"

#include <cstdint>
#include <cstdio>

/* ============================ 1. 用户配置区 ============================== */

/* 外部 LED 高电平点亮 */
#define LED_ON_LEVEL   1

/* 数码管极性：共阴（段高电平点亮，位选低电平选中） */
#define SEG_ON_LEVEL   1
#define DIG_ON_LEVEL   0

/* 无源蜂鸣器模块：低电平触发，静音时输出高电平 */
#define BUZZER_IDLE_LEVEL   1

/* 开始后等待抢答的时间 */
#define T_READY_MS     10000u                /* 10 秒（毫秒） */
#define T_READY_US     (T_READY_MS * 1000u)  /* 10 秒（微秒，now() 返回的是微秒） */

/* 状态机状态 */
#define ST_IDLE    0        // 待命
#define ST_READY   1        // 可抢答
#define ST_BUZZED  2        // 已抢答
#define ST_FOUL    3        // 犯规

/* 按键测试模式：1 = 按任意键显示它的 S 号（核对用），0 = 正常抢答 */
#define KEY_TEST_MODE   0

/* 选手人数与按键编号（编号 = S 号 - 1） */
#define PLAYER_NUM    3     // 三位选手；改回 4 就是四人版
#define KEY_P1        0     // S1  1 号选手
#define KEY_P2        1     // S2  2 号选手
#define KEY_P3        2     // S3  3 号选手
#define KEY_START     12    // S13 主持人：开始
#define KEY_RESET     13    // S14 主持人：复位

/* ========================== 2. 硬件引脚定义 ============================== */

static const PinName ROW_PINS[4]   = {p5, p6, p7, p8};      // 行：输入，内部上拉
static const PinName COL_PINS[4]   = {p9, p10, p11, p12};   // 列：输出，低电平扫描

/* 扫描下标 (r*4+c) → S 号 - 1
 * 接线：R1~R4 → p5~p8（行，输入）；C1~C4 → p9~p12（列，输出扫描）
 * 面板：S1  S2  S3  S4
 *       S5  S6  S7  S8
 *       S9  S10 S11 S12
 *       S13 S14 S15 S16
 * 行、列都是 1→4 顺序接的，所以 下标 = (行-1)*4 + (列-1) = S 号 - 1，正好一一对应。
 * 这张表就是恒等映射，留着是为了以后改接线时只改这一处。 */
static const uint8_t KEY_VALUE[16] = {
     0,  1,  2,  3,   /* R1 × C1 C2 C3 C4 → S1  S2  S3  S4  */
     4,  5,  6,  7,   /* R2 × C1 C2 C3 C4 → S5  S6  S7  S8  */
     8,  9, 10, 11,   /* R3 × C1 C2 C3 C4 → S9  S10 S11 S12 */
    12, 13, 14, 15    /* R4 × C1 C2 C3 C4 → S13 S14 S15 S16 */
};

static const PinName SEG_PINS[8]   = {p13, p14, p15, p16,   // a b c d
                                      p17, p18, p19, p20};  // e f g dp
/* 位选：左 / 中 / 右（本实验箱实测：p21=左，p23=右） */
static const PinName DIGIT_PINS[3] = {p21, p22, p23};

static const PinName BUZZER_PIN    = p24;

static const PinName LED_READY     = p25;   // 可抢答（绿）
static const PinName LED_BUZZED    = p26;   // 已抢答（黄）
static const PinName LED_FOUL      = p27;   // 犯规（红）

/* 段码表（0~9、A~F） */
static const uint8_t FONT[16] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07,
    0x7F, 0x6F, 0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71
};

static inline int segLevel(bool on) { return on ? SEG_ON_LEVEL : !SEG_ON_LEVEL; }
static inline int digLevel(bool on) { return on ? DIG_ON_LEVEL : !DIG_ON_LEVEL; }
static inline int ledLevel(bool on) { return on ? LED_ON_LEVEL : !LED_ON_LEVEL; }

/* 极短忙等：列线拉低后等电平稳定 */
static inline void settleDelay()
{
    for (volatile int i = 0; i < 60; i++) {
        /* 空循环 */
    }
}

/* ============================== 3. 数码管 =============================== */

/* 3 位动态扫描：每 2ms 点亮下一位 */
class Seg3 {
public:
    Seg3();
    void clear();
    void refresh();
    void print(const char *s);
    void showInt(int v);

private:
    DigitalOut *seg_[8];
    DigitalOut *dig_[3];
    uint8_t     buf_[3];
    int         cur_;
};

Seg3::Seg3() : cur_(0)
{
    for (int i = 0; i < 8; i++) {
        seg_[i] = new DigitalOut(SEG_PINS[i], segLevel(false));
    }
    for (int i = 0; i < 3; i++) {
        dig_[i] = new DigitalOut(DIGIT_PINS[i], digLevel(false));
    }
    clear();
}

void Seg3::clear()
{
    for (int i = 0; i < 3; i++) {
        buf_[i] = 0x00;
    }
}

void Seg3::refresh()
{
    for (int d = 0; d < 3; d++) {
        dig_[d]->write(digLevel(false));        // 先全灭，防鬼影
    }
    uint8_t m = buf_[cur_];
    for (int s = 0; s < 8; s++) {
        seg_[s]->write(segLevel((m >> s) & 0x01));
    }
    dig_[cur_]->write(digLevel(true));
    cur_ = (cur_ + 1) % 3;
}

void Seg3::print(const char *s)
{
    clear();
    int pos = 0;
    for (const char *p = s; *p != '\0' && pos < 3; p++) {
        if (*p == '-') {
            buf_[pos++] = 0x40;
        } else if (*p >= '0' && *p <= '9') {
            buf_[pos++] = FONT[*p - '0'];
        } else if (*p >= 'A' && *p <= 'F') {
            buf_[pos++] = FONT[10 + (*p - 'A')];
        } else {
            buf_[pos++] = 0x00;
        }
    }
}

void Seg3::showInt(int v)
{
    if (v < 0)   v = 0;
    if (v > 999) v = 999;

    clear();
    if (v >= 100) {
        buf_[0] = FONT[v / 100];
    }
    if (v >= 10) {
        buf_[1] = FONT[(v / 10) % 10];
    }
    buf_[2] = FONT[v % 10];
}

/* ============================ 4. 4x4 矩阵键盘 ============================ */

/* 按键事件：键号 + 第一次接触的时刻（us）。
 * 扫描周期 2ms（≤10ms 要求），时间戳用于“几乎同时按下”时的先后判定。 */
struct KeyEvent {
    int      key;
    uint32_t us;
};

class Keypad {
public:
    Keypad();
    void sample();
    bool pop(int &key, uint32_t &us);   // 取一个事件
    void flush();

private:
    int  scanRaw();
    void push(int k, uint32_t us);

    DigitalIn  *row_[4];
    DigitalOut *col_[4];
    int         raw_;
    int         stable_;
    uint32_t    contactUs_;             // 首次接触时刻
    Timer       dbTimer_;
    uint32_t    dbStartUs_;
    KeyEvent    q_[8];
    int         head_;
    int         tail_;
};

Keypad::Keypad() : raw_(-2), stable_(-1), contactUs_(0), dbStartUs_(0),
                   head_(0), tail_(0)
{
    for (int i = 0; i < 4; i++) {
        row_[i] = new DigitalIn(ROW_PINS[i], PullUp);
    }
    for (int i = 0; i < 4; i++) {
        col_[i] = new DigitalOut(COL_PINS[i], 1);
    }
    dbTimer_.start();
}

int Keypad::scanRaw()
{
    for (int c = 0; c < 4; c++) {
        col_[c]->write(0);
        settleDelay();
        for (int r = 0; r < 4; r++) {
            if (row_[r]->read() == 0) {
                col_[c]->write(1);
                return r * 4 + c;
            }
        }
        col_[c]->write(1);
    }
    return -1;
}

void Keypad::sample()
{
    int k = scanRaw();
    uint32_t nowUs = (uint32_t)dbTimer_.elapsed_time().count();

    if (k != raw_) {                    // 状态变化：记下第一次接触时刻
        raw_ = k;
        dbStartUs_ = nowUs;
        if (k >= 0) {
            contactUs_ = nowUs;
        }
        return;
    }
    if (k == stable_) {
        return;
    }
    if ((uint32_t)(nowUs - dbStartUs_) < 10000) {   // 10ms 消抖
        return;
    }

    stable_ = k;
    if (k >= 0) {
        push(k, contactUs_);            // 时间戳用“接触时刻”，不是消抖后的时刻
    }
}

void Keypad::push(int k, uint32_t us)
{
    int next = (head_ + 1) % 8;
    if (next == tail_) {
        return;
    }
    /* 扫描下标换成 S 号（S1=0 … S16=15） */
    q_[head_].key = (k >= 0 && k < 16) ? (int)KEY_VALUE[k] : k;
    q_[head_].us  = us;
    head_ = next;
}

bool Keypad::pop(int &key, uint32_t &us)
{
    if (head_ == tail_) {
        return false;
    }
    key = q_[tail_].key;
    us  = q_[tail_].us;
    tail_ = (tail_ + 1) % 8;
    return true;
}

void Keypad::flush()
{
    head_ = 0;
    tail_ = 0;
}

/* ============================== 5. 蜂鸣器 =============================== */

/* 无源蜂鸣器：GPIO 定时翻转产生方波；静音时引脚停在固定电平 */
class Buzzer {
public:
    explicit Buzzer(PinName pin) : pin_(pin, BUZZER_IDLE_LEVEL)
    {
        t_.start();
    }

    void tone(float hz)
    {
        if (hz < 20.0f) {
            off();
            return;
        }
        halfUs_ = (uint32_t)(500000.0f / hz);
        if (halfUs_ < 20) {
            halfUs_ = 20;
        }
        lastUs_ = (uint32_t)t_.elapsed_time().count();
        level_ = (BUZZER_IDLE_LEVEL != 0);
        pin_.write(level_ ? 1 : 0);
    }

    void off()
    {
        halfUs_ = 0;
        pin_.write(BUZZER_IDLE_LEVEL);
    }

    void poll()
    {
        if (halfUs_ == 0) {
            return;
        }
        uint32_t nowUs = (uint32_t)t_.elapsed_time().count();
        if ((uint32_t)(nowUs - lastUs_) >= halfUs_) {
            lastUs_ = nowUs;
            level_ = !level_;
            pin_.write(level_ ? 1 : 0);
        }
    }

private:
    DigitalOut pin_;
    Timer      t_;
    uint32_t   halfUs_ = 0;
    uint32_t   lastUs_ = 0;
    bool       level_  = true;
};

/* ================================ 6. 应用 =============================== */

class App {
public:
    App();
    void run();

private:
    void tick();
    uint32_t now() const { return (uint32_t)frameTimer_.elapsed_time().count(); }
    void wait(uint32_t duration_ms);

    void processKeys();
    void beginRound();
    void win(int grp);
    void foul(int grp);
    void timeout();
    void resetAll();

    void beepN(int n);
    void lowAlarm();
    void setLeds(bool ready, bool buzzed, bool foul);

    Seg3        disp_;
    Keypad      keys_;
    Buzzer      buzz_;
    DigitalOut  ledReady_;
    DigitalOut  ledBuzzed_;
    DigitalOut  ledFoul_;

    Timer       frameTimer_;
    uint32_t    lastFrameUs_ = 0;
    uint32_t    lastScanUs_  = 0;

    int         state_     = ST_IDLE;
    uint32_t    readyUs_   = 0;
    int         lastRemain_ = -1;
};

App::App() : buzz_(BUZZER_PIN),
             ledReady_(LED_READY, ledLevel(false)),
             ledBuzzed_(LED_BUZZED, ledLevel(false)),
             ledFoul_(LED_FOUL, ledLevel(false))
{
    frameTimer_.start();
}

void App::tick()
{
    buzz_.poll();

    uint32_t nowUs = now();

    if ((uint32_t)(nowUs - lastFrameUs_) >= 2000) {     // 每 2ms 刷新一位
        lastFrameUs_ = nowUs;
        disp_.refresh();
    }
    if ((uint32_t)(nowUs - lastScanUs_) >= 2000) {      // 每 2ms 扫一次键盘
        lastScanUs_ = nowUs;
        keys_.sample();
    }
}

void App::wait(uint32_t duration_ms)
{
    Timer t;
    t.start();
    uint32_t limitUs = duration_ms * 1000u;
    while ((uint32_t)t.elapsed_time().count() < limitUs) {
        tick();
    }
}

void App::setLeds(bool ready, bool buzzed, bool foul)
{
    ledReady_.write(ledLevel(ready));
    ledBuzzed_.write(ledLevel(buzzed));
    ledFoul_.write(ledLevel(foul));
}

/* 按组号响 n 声短音 */
void App::beepN(int n)
{
    for (int i = 0; i < n; i++) {
        buzz_.tone(1500.0f);
        wait(120);
        buzz_.off();
        wait(120);
    }
}

/* 犯规：低沉报警音 */
void App::lowAlarm()
{
    buzz_.tone(400.0f);
    wait(600);
    buzz_.off();
    wait(150);
    buzz_.tone(400.0f);
    wait(300);
    buzz_.off();
}

void App::beginRound()
{
    state_ = ST_READY;
    readyUs_ = now();
    lastRemain_ = -1;
    disp_.showInt(10);
    setLeds(true, false, false);        // 绿灯：可抢答

    buzz_.tone(2000.0f);                // 开始提示音
    wait(120);
    buzz_.off();
}

void App::win(int grp)
{
    state_ = ST_BUZZED;
    disp_.showInt(grp);
    setLeds(false, true, false);        // 黄灯：已抢答
    beepN(grp);                         // 按组号响 1~3 声
}

void App::foul(int grp)
{
    state_ = ST_FOUL;
    disp_.showInt(grp);
    setLeds(false, false, true);        // 红灯：犯规
    lowAlarm();
}

void App::timeout()
{
    state_ = ST_IDLE;
    disp_.print("---");
    setLeds(false, false, false);
    keys_.flush();                      // 超时瞬间的按键不再计入

    buzz_.tone(500.0f);                 // 超时：两声低音
    wait(150);
    buzz_.off();
    wait(120);
    buzz_.tone(500.0f);
    wait(150);
    buzz_.off();
}

void App::resetAll()
{
    state_ = ST_IDLE;
    disp_.print("---");
    setLeds(false, false, false);
    keys_.flush();
}

void App::processKeys()
{
    int k;
    uint32_t us;
    while (keys_.pop(k, us)) {
        if (k == KEY_START) {
            if (state_ != ST_READY) {
                beginRound();
            }
        } else if (k == KEY_RESET) {
            resetAll();
        } else if (k >= KEY_P1 && k < KEY_P1 + PLAYER_NUM) {
            int grp = k - KEY_P1 + 1;
            if (state_ == ST_READY) {
                win(grp);               // 第一个被处理到的就是最先按下的
            } else if (state_ == ST_IDLE) {
                foul(grp);              // 开始前抢按：犯规
            }
            /* ST_BUZZED / ST_FOUL：已锁定，忽略 */
        }
    }
}

void App::run()
{
    /* 上电自检 */
    disp_.print("888");
    setLeds(true, true, true);
    buzz_.tone(1500.0f);
    wait(200);
    buzz_.off();
    wait(300);
    setLeds(false, false, false);
    disp_.print("---");

#if KEY_TEST_MODE
    /* 按键核对：按哪个键，数码管显示它的 S 号 */
    while (true) {
        tick();
        int k;
        uint32_t us;
        while (keys_.pop(k, us)) {
            disp_.showInt(k + 1);
            buzz_.tone(1500.0f);
            wait(60);
            buzz_.off();
        }
    }
#else
    while (true) {
        tick();
        processKeys();

        if (state_ == ST_READY) {
            uint32_t elapsed = now() - readyUs_;        // 单位：微秒
            if (elapsed >= T_READY_US) {
                timeout();
            } else {
                /* 剩余秒数 = 剩余微秒向上取整到秒 */
                int remain = (int)((T_READY_US - elapsed + 999999u) / 1000000u);
                if (remain != lastRemain_) {
                    lastRemain_ = remain;
                    disp_.showInt(remain);
                }
            }
        }
    }
#endif
}

int main()
{
    App app;
    app.run();
    return 0;
}