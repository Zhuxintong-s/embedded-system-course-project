/* =============================================================================
 *  大作业  选题六：非接触式入侵报警器
 *  平台 : mbed Studio + Mbed OS 6.x      目标板 : mbed LPC1768
 *
 *  题目要求（大作业指导书）：
 *    · 用超声模块监测前方 4 米范围
 *    · 键盘用于布防、撤防和解除报警
 *    · 布防后先有 15 秒退出延时，数码管倒计时，延时期间移动不触发报警
 *    · 延时结束后，若检测到目标距离变化超过 30 cm 并持续 1 秒，判定为入侵
 *    · 蜂鸣器发出变频警号、全部发光二极管同步闪烁
 *    · 报警持续 30 秒或由人工撤防解除
 *    · 撤防须在 10 秒内输入正确的 4 位数字，否则继续报警
 *    · 数码管分别显示“待机、延时、报警”三种状态码
 *    · 保存最近 5 次报警的发生时刻（以开机秒数计），可用按键翻查
 *
 *  ---------------------------------------------------------------------------
 *  接线
 *    4x4 矩阵键盘   R1~R4 → p5~p8（输入，上拉）
 *                   C1~C4 → p9~p12（输出，扫描低）
 *    3 位数码管     段 a~dp → p13~p20，位 1/2/3 → p21/p22/p23
 *    蜂鸣器         p24（无源，低电平触发模块）
 *    SR04 超声      TRIG → p27，ECHO → p28，VCC → VU(5V)，GND → GND
 *    报警灯         p25 p26 p29 p30（各串 330Ω 到 GND，高电平亮）
 *
 *  ---------------------------------------------------------------------------
 *  按键
 *    S1 ~ S9   数字 1~9           S10  数字 0
 *    S11       确认               S12  清除（重输）
 *    S13       布防               S14  撤防（进入密码输入）
 *    S15       翻查历史记录       S16  取消 / 返回
 *
 *    出厂密码：1234（见 PASS_CODE）
 *
 *  ---------------------------------------------------------------------------
 *  数码管状态码
 *    “---”          待机（已撤防）
 *    “d15”→“d01”   布防退出延时倒计时（d = delay）
 *    “A26”          布防中：A + 目标距离（单位 dm，26 = 2.6 m）
 *    “A--”          布防中但当前没有有效回波
 *    “L30”→“L01”   报警中（L = alarm），配合灯闪 + 变频警号
 *    “-”/“--”/“---”  正在输入密码，横线个数 = 已输入位数
 *    “n” → 时刻     历史翻查：先显示记录号，再显示该次报警的开机秒数
 * ============================================================================= */

#include "mbed.h"

#include <cstdint>

/* ============================ 1. 配置 =================================== */

#define SEG_ON_LEVEL   1
#define DIG_ON_LEVEL   0
#define BUZZER_IDLE    1
#define LED_ON_LEVEL   1

#define EXIT_SEC       15          /* 退出延时 */
#define ALARM_SEC      30          /* 报警持续 */
#define CODE_WIN_SEC   10          /* 密码输入窗口 */
#define CODE_LEN       4
#define PASS_CODE      1234        /* 撤防密码 */
#define HIST_NUM       5           /* 保存最近 5 次 */

#define SENSE_CM       30.0f       /* 距离变化阈值 */
#define SENSE_SEC      1           /* 需持续 1 秒 */
#define MAX_CM        400.0f       /* 4 米量程 */

/* ========================== 2. 引脚定义 ================================= */

static const PinName ROW_PINS[4]   = {p5, p6, p7, p8};
static const PinName COL_PINS[4]   = {p9, p10, p11, p12};

static const PinName SEG_PINS[8]   = {p13, p14, p15, p16, p17, p18, p19, p20};
static const PinName DIGIT_PINS[3] = {p21, p22, p23};

static const PinName BUZZER_PIN = p24;
static const PinName LED_PINS[4] = {p25, p26, p29, p30};

static const PinName SR04_TRIG = p27;
static const PinName SR04_ECHO = p28;

/* 按键编号（S 号 - 1） */
#define KEY_1    0
#define KEY_9    8
#define KEY_0    9
#define KEY_OK   10
#define KEY_CLR  11
#define KEY_ARM  12
#define KEY_DISARM 13
#define KEY_HIST 14
#define KEY_ESC  15

/* 状态 */
#define ST_IDLE    0
#define ST_EXIT    1
#define ST_ARMED   2
#define ST_ALARM   3
#define ST_CODE    4
#define ST_HIST    5

/* ============================ 3. 数码管 ================================ */

static const uint8_t FONT[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
#define SEG_A  0x77
#define SEG_d  0x5E
#define SEG_L  0x38
#define SEG_DASH 0x40

static inline int segLevel(bool on) { return on ? SEG_ON_LEVEL : !SEG_ON_LEVEL; }
static inline int digLevel(bool on) { return on ? DIG_ON_LEVEL : !DIG_ON_LEVEL; }

class Seg3 {
public:
    Seg3();
    void refresh();
    void clear();
    void put(int pos, uint8_t seg);
    void num(int v);              /* 1~2 位右对齐数字 */
    void dash(int n);             /* n 个横线 */
    void armed(int dm);           /* “A” + 两位距离（dm） */
    void code(uint8_t letter, int v);   /* 状态码：字母 + 两位数字 */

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
    buf_[0] = buf_[1] = buf_[2] = 0x00;
}

void Seg3::put(int pos, uint8_t s)
{
    if (pos >= 0 && pos < 3) {
        buf_[pos] = s;
    }
}

void Seg3::refresh()
{
    for (int d = 0; d < 3; d++) {
        dig_[d]->write(digLevel(false));
    }
    uint8_t m = buf_[cur_];
    for (int s = 0; s < 8; s++) {
        seg_[s]->write(segLevel((m >> s) & 0x01));
    }
    dig_[cur_]->write(digLevel(true));
    cur_ = (cur_ + 1) % 3;
}

void Seg3::num(int v)
{
    clear();
    if (v < 0)   v = 0;
    if (v > 99)  v = 99;
    if (v >= 10) {
        buf_[1] = FONT[v / 10];
    }
    buf_[2] = FONT[v % 10];
}

void Seg3::dash(int n)
{
    clear();
    for (int i = 0; i < n && i < 3; i++) {
        buf_[i] = SEG_DASH;
    }
}

void Seg3::armed(int dm)
{
    code(SEG_A, dm);
}

/* 状态码：最左一位是字母，右边两位是数值（00~99） */
void Seg3::code(uint8_t letter, int v)
{
    clear();
    buf_[0] = letter;
    if (v < 0)   v = 0;
    if (v > 99)  v = 99;
    buf_[1] = FONT[v / 10];
    buf_[2] = FONT[v % 10];
}

/* ============================ 4. 键盘 ================================== */

class Keypad {
public:
    Keypad();
    int takeKey();

private:
    void scan();
    DigitalIn  *row_[4];
    DigitalOut *col_[4];
    int         raw_;
    int         stable_;
    Timer       t_;
    uint32_t    changeUs_;
};

Keypad::Keypad() : raw_(-2), stable_(-1), changeUs_(0)
{
    for (int i = 0; i < 4; i++) {
        row_[i] = new DigitalIn(ROW_PINS[i], PullUp);
    }
    for (int i = 0; i < 4; i++) {
        col_[i] = new DigitalOut(COL_PINS[i], 1);
    }
    t_.start();
}

void Keypad::scan()
{
    for (int c = 0; c < 4; c++) {
        col_[c]->write(0);
        for (volatile int i = 0; i < 40; i++) { }
        for (int r = 0; r < 4; r++) {
            if (row_[r]->read() == 0) {
                raw_ = r * 4 + c;
                col_[c]->write(1);
                return;
            }
        }
        col_[c]->write(1);
    }
    raw_ = -1;
}

int Keypad::takeKey()
{
    scan();
    uint32_t nowUs = (uint32_t)t_.elapsed_time().count();

    if (raw_ == stable_) {
        return -1;
    }
    if ((uint32_t)(nowUs - changeUs_) < 15000u) {
        return -1;
    }
    changeUs_ = nowUs;
    stable_ = raw_;
    return (stable_ >= 0) ? stable_ : -1;
}

/* ============================ 5. SR04 ================================== */

/* 非阻塞测距：触发后由 poll() 在后台等待回波，不阻塞数码管刷新 */
class Sonar {
public:
    Sonar();

    void trigger()                 /* 每 60 ms 调一次 */
    {
        trig_ = 1;
        wait_us(12);
        trig_ = 0;
        t_.reset();
        t_.start();
        phase_ = 1;
    }

    void poll()
    {
        if (phase_ == 0) return;

        uint32_t us = (uint32_t)t_.elapsed_time().count();

        if (phase_ == 1) {                     /* 等回波上升沿 */
            if (echo_.read()) {
                riseUs_ = us;
                phase_ = 2;
            } else if (us > 30000u) {
                phase_ = 0;                    /* 30 ms 没有回波：视为无效 */
                distCm_ = -1.0f;
            }
        } else {
            if (!echo_.read()) {               /* 上升沿后等下降沿 */
                uint32_t w = us - riseUs_;
                if (w > 58000u) {              /* >1 m 也用 4m 上限判断 */
                    w = 58000u;
                }
                float d = (float)w / 58.0f;
                distCm_ = (d > MAX_CM) ? -1.0f : d;
                phase_ = 0;
            } else if (us > 40000u) {
                phase_ = 0;
                distCm_ = -1.0f;
            }
        }
    }

    bool  valid() const { return distCm_ > 1.0f; }
    float cm()    const { return distCm_; }

private:
    DigitalOut trig_;
    DigitalIn  echo_;
    Timer      t_;
    int        phase_ = 0;
    uint32_t   riseUs_ = 0;
    float      distCm_ = -1.0f;
};

Sonar::Sonar() : trig_(SR04_TRIG, 0), echo_(SR04_ECHO)
{
}

/* ============================ 6. 蜂鸣器 ================================ */

class Buzzer {
public:
    explicit Buzzer(PinName pin) : pin_(pin, BUZZER_IDLE) { t_.start(); }

    void tone(float hz)
    {
        if (hz < 20.0f) { off(); return; }
        halfUs_ = (uint32_t)(500000.0f / hz);
        if (halfUs_ < 20) halfUs_ = 20;
        lastUs_ = (uint32_t)t_.elapsed_time().count();
        level_ = (BUZZER_IDLE != 0);
        pin_.write(level_ ? 1 : 0);
    }

    void off()
    {
        halfUs_ = 0;
        pin_.write(BUZZER_IDLE);
    }

    void poll()
    {
        if (halfUs_ == 0) return;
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

/* =============================== 7. 应用 =============================== */

class App {
public:
    App();
    void run();

private:
    void tick();
    uint32_t now() const { return (uint32_t)frameTimer_.elapsed_time().count(); }

    void enterState(int st, uint32_t nowUs);
    void handleKey(int k, uint32_t nowUs);
    void handleDigit(int d, uint32_t nowUs);
    void verifyCode(uint32_t nowUs);
    void startAlarm(uint32_t nowUs);
    void disarm(uint32_t nowUs);
    void updateDisplay(uint32_t nowUs);
    void updateAlarmOut(uint32_t nowUs);
    void updateSensing(uint32_t nowUs);

    Seg3        disp_;
    Keypad      keys_;
    Buzzer      buzz_;
    Sonar       sonar_;
    DigitalOut *led_[4];

    Timer       frameTimer_;
    uint32_t    lastFrameUs_ = 0;
    uint32_t    lastScanUs_  = 0;
    uint32_t    lastSonarUs_ = 0;
    uint32_t    lastSweepUs_ = 0;

    int         state_      = ST_IDLE;
    uint32_t    stateUs_    = 0;

    /* 退出延时 / 报警倒计时 */
    int         secLeft_    = 0;

    /* 密码输入 */
    char        code_[CODE_LEN];
    int         codeLen_    = 0;
    int         codeBack_   = ST_IDLE;   /* 取消后回到哪个状态 */

    /* 入侵检测 */
    float       baseCm_     = -1.0f;
    uint32_t    overStartUs_ = 0;

    /* 历史记录 */
    uint32_t    hist_[HIST_NUM];
    int         histCnt_    = 0;
    int         histView_   = -1;
    uint32_t    histPhUs_   = 0;

    /* 报警输出 */
    int         sweepIdx_   = 0;
    bool        ledOn_      = false;
};

App::App() : buzz_(BUZZER_PIN)
{
    for (int i = 0; i < 4; i++) {
        led_[i] = new DigitalOut(LED_PINS[i], !LED_ON_LEVEL);
    }
    frameTimer_.start();
}

void App::tick()
{
    buzz_.poll();
    sonar_.poll();

    uint32_t nowUs = now();
    if ((uint32_t)(nowUs - lastFrameUs_) >= 2000) {
        lastFrameUs_ = nowUs;
        disp_.refresh();
    }
}

void App::enterState(int st, uint32_t nowUs)
{
    state_ = st;
    stateUs_ = nowUs;
}

/* 所有报警灯一起亮/灭 */
static void setAllLeds(DigitalOut **led, bool on)
{
    int level = on ? LED_ON_LEVEL : !LED_ON_LEVEL;
    for (int i = 0; i < 4; i++) {
        led[i]->write(level);
    }
}

void App::startAlarm(uint32_t nowUs)
{
    enterState(ST_ALARM, nowUs);
    secLeft_ = ALARM_SEC;
    overStartUs_ = 0;

    /* 记录发生时刻（开机秒数） */
    if (histCnt_ < HIST_NUM) {
        hist_[histCnt_++] = nowUs / 1000000u;
    } else {
        for (int i = 1; i < HIST_NUM; i++) {
            hist_[i - 1] = hist_[i];
        }
        hist_[HIST_NUM - 1] = nowUs / 1000000u;
    }

    sweepIdx_ = 0;
}

void App::disarm(uint32_t nowUs)
{
    enterState(ST_IDLE, nowUs);
    secLeft_ = 0;
    baseCm_ = -1.0f;
    overStartUs_ = 0;
    buzz_.off();
    setAllLeds(led_, false);
}

void App::updateSensing(uint32_t nowUs)
{
    /* 每 60 ms 触发一次测距 */
    if ((uint32_t)(nowUs - lastSonarUs_) >= 60000u) {
        lastSonarUs_ = nowUs;
        sonar_.trigger();
        return;
    }

    if (state_ != ST_ARMED) {
        return;
    }

    /* 布防完成后的第一组有效读数作为基准距离 */
    if (baseCm_ < 0.0f) {
        if (sonar_.valid()) {
            baseCm_ = sonar_.cm();
        }
        return;
    }

    if (!sonar_.valid()) {
        overStartUs_ = 0;
        return;
    }

    float diff = sonar_.cm() - baseCm_;
    if (diff < 0) diff = -diff;

    if (diff > SENSE_CM) {
        if (overStartUs_ == 0) {
            overStartUs_ = nowUs;
        } else if ((uint32_t)(nowUs - overStartUs_) >= (uint32_t)SENSE_SEC * 1000000u) {
            startAlarm(nowUs);
        }
    } else {
        overStartUs_ = 0;
    }
}

void App::updateAlarmOut(uint32_t nowUs)
{
    /* 报警中，或正在输入撤防密码但还没撤防成功时，警号与灯闪继续 */
    bool alarmOn = (state_ == ST_ALARM) ||
                   (state_ == ST_CODE && codeBack_ == ST_ALARM);
    if (!alarmOn) {
        return;
    }

    /* 变频警号：700 → 1500 Hz 来回扫，每 40 ms 换一个频点 */
    if ((uint32_t)(nowUs - lastSweepUs_) >= 40000u) {
        lastSweepUs_ = nowUs;
        static const float sweep[8] = {700, 800, 900, 1000, 1100, 1250, 1400, 1500};
        buzz_.tone(sweep[sweepIdx_]);
        sweepIdx_ = (sweepIdx_ + 1) % 8;
    }

    /* 四盏灯 4 Hz 同步闪烁 */
    ledOn_ = ((nowUs / 125000u) % 2u) == 0;
    setAllLeds(led_, ledOn_);
}

void App::handleDigit(int d, uint32_t nowUs)
{
    if (codeLen_ < CODE_LEN) {
        code_[codeLen_++] = (char)('0' + d);
    }
    if (codeLen_ >= CODE_LEN) {
        verifyCode(nowUs);
    }
}

void App::verifyCode(uint32_t nowUs)
{
    int v = 0;
    for (int i = 0; i < CODE_LEN; i++) {
        v = v * 10 + (code_[i] - '0');
    }
    codeLen_ = 0;

    if (v == PASS_CODE) {
        disarm(nowUs);                     /* 撤防成功 */
    } else {
        /* 密码错误：两声低音，回到原来的状态（若本来在报警就继续报） */
        buzz_.tone(400.0f);
        if (codeBack_ == ST_ALARM) {
            state_ = ST_ALARM;             /* 不改 stateUs_，报警倒计时接着走 */
            sweepIdx_ = 0;
        } else {
            enterState(codeBack_, nowUs);
        }
    }
}

void App::handleKey(int k, uint32_t nowUs)
{
    /* 数字键：只在密码输入状态有效 */
    if (state_ == ST_CODE) {
        if (k >= KEY_1 && k <= KEY_9) {
            handleDigit(k - KEY_1 + 1, nowUs);
        } else if (k == KEY_0) {
            handleDigit(0, nowUs);
        } else if (k == KEY_OK) {
            if (codeLen_ > 0) verifyCode(nowUs);
        } else if (k == KEY_CLR) {
            codeLen_ = 0;
        } else if (k == KEY_ESC || k == KEY_DISARM) {
            codeLen_ = 0;
            enterState(codeBack_, nowUs);
        }
        return;
    }

    if (k == KEY_ARM) {                    /* S13 布防 */
        if (state_ == ST_IDLE) {
            enterState(ST_EXIT, nowUs);
            secLeft_ = EXIT_SEC;
            baseCm_ = -1.0f;
            overStartUs_ = 0;
        }
    } else if (k == KEY_DISARM) {          /* S14 撤防 */
        codeBack_ = (state_ == ST_ALARM) ? ST_ALARM : ST_IDLE;
        enterState(ST_CODE, nowUs);
        codeLen_ = 0;
    } else if (k == KEY_HIST) {            /* S15 翻查历史 */
        if (histCnt_ > 0) {
            if (state_ != ST_HIST) {
                enterState(ST_HIST, nowUs);
                histView_ = 0;
            } else {
                histView_ = (histView_ + 1) % histCnt_;
            }
            histPhUs_ = nowUs;
        }
    } else if (k == KEY_ESC) {             /* S16 取消 */
        if (state_ == ST_HIST) {
            enterState(ST_IDLE, nowUs);
        } else if (state_ == ST_EXIT) {
            enterState(ST_IDLE, nowUs);
        }
    }
}

void App::updateDisplay(uint32_t nowUs)
{
    switch (state_) {
    case ST_IDLE:
        disp_.dash(3);                     /* --- 待机 */
        break;

    case ST_EXIT: {
        int left = secLeft_ - (int)((nowUs - stateUs_) / 1000000u);
        if (left < 0) left = 0;
        disp_.code(SEG_d, left);           /* d15..d01：延时状态码 */
        break;
    }

    case ST_ARMED:
        /* “A” + 距离（dm），没有有效读数时显示 A-- */
        if (sonar_.valid()) {
            int dm = (int)(sonar_.cm() / 10.0f);
            disp_.armed(dm);
        } else {
            disp_.clear();
            disp_.put(0, SEG_A);
            disp_.put(1, SEG_DASH);
            disp_.put(2, SEG_DASH);
        }
        break;

    case ST_ALARM: {
        int left = secLeft_ - (int)((nowUs - stateUs_) / 1000000u);
        if (left < 0) left = 0;
        disp_.code(SEG_L, left);           /* L30..L01：报警状态码 */
        break;
    }

    case ST_CODE: {
        int n = codeLen_;
        if (n < 1) n = 1;
        disp_.dash(n);                     /* 横线个数 = 已输入位数 */
        break;
    }

    case ST_HIST: {
        /* 先显示记录号 0.8 s，再显示时刻 */
        if ((uint32_t)(nowUs - histPhUs_) < 800000u) {
            disp_.num(histView_ + 1);
        } else {
            uint32_t t = hist_[histView_] % 1000u;
            disp_.num((int)t);
        }
        break;
    }
    }
}

void App::run()
{
    /* 上电自检 */
    disp_.num(88);
    setAllLeds(led_, true);
    buzz_.tone(1046.0f);
    uint32_t t0 = now();
    while ((uint32_t)(now() - t0) < 300000u) {
        tick();
    }
    buzz_.off();
    setAllLeds(led_, false);

    disarm(now());

    while (true) {
        tick();

        uint32_t nowUs = now();

        /* 键盘：2 ms 扫一次 */
        if ((uint32_t)(nowUs - lastScanUs_) >= 2000) {
            lastScanUs_ = nowUs;
            int k = keys_.takeKey();
            if (k >= 0) {
                handleKey(k, nowUs);
            }
        }

        updateSensing(nowUs);

        /* 延时 / 报警倒计时推进 */
        if (state_ == ST_EXIT) {
            int left = secLeft_ - (int)((nowUs - stateUs_) / 1000000u);
            if (left <= 0) {
                enterState(ST_ARMED, nowUs);
                baseCm_ = -1.0f;
                overStartUs_ = 0;
            }
        } else if (state_ == ST_ALARM) {
            int left = secLeft_ - (int)((nowUs - stateUs_) / 1000000u);
            if (left <= 0) {               /* 30 秒到：回到布防继续监测 */
                enterState(ST_ARMED, nowUs);
                secLeft_ = 0;
                baseCm_ = -1.0f;
                overStartUs_ = 0;
                buzz_.off();
                setAllLeds(led_, false);
            }
        } else if (state_ == ST_CODE) {
            if ((uint32_t)(nowUs - stateUs_) >= (uint32_t)CODE_WIN_SEC * 1000000u) {
                codeLen_ = 0;              /* 10 秒没输完：放弃 */
                enterState(codeBack_, nowUs);
            }
        } else if (state_ == ST_HIST) {
            if ((uint32_t)(nowUs - stateUs_) >= 30000000u) {
                enterState(ST_IDLE, nowUs); /* 30 秒没操作自动退出 */
            }
        }

        updateAlarmOut(nowUs);
        updateDisplay(nowUs);
    }
}

int main()
{
    App app;
    app.run();
    return 0;
}