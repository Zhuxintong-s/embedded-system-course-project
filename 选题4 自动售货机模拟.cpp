/* =============================================================================
 *  大作业  选题四：自动售货机模拟
 *  平台 : mbed Studio + Mbed OS 6.x      目标板 : mbed LPC1768
 *
 *  题目要求（大作业指导书）：
 *    · 模拟一台四种商品的售货机，1~4 号键选择货道（单价 3、5、8、10 元）
 *    · 投币键每次投入 1 元
 *    · “#”键确认购买，“*”键退币
 *    · 数码管显示当前金额或货号
 *    · 余额不足时给出提示且不成交
 *    · 成交后蜂鸣器播放出货音，找零以发光二极管闪烁次数表示
 *    · 每种商品库存 3 件，售罄后该货道不可选并给出提示
 *    · 单次操作超过 20 秒无输入自动退币并回到待机
 *
 *  接线（沿用前面实验的硬件，只增加找零和提示两个灯）：
 *  ---------------------------------------------------------------------------
 *  4x4 矩阵按键   R1~R4 (输入，上拉) : p5  p6  p7  p8
 *                 C1~C4 (输出，扫描) : p9  p10 p11 p12
 *                 S1~S4 = 1~4 号货道
 *                 S5    = 投币（每次 1 元）
 *                 S6    = “*” 退币
 *                 S7    = “#” 确认购买
 *  3 位数码管     段 a b c d e f g dp : p13 p14 p15 p16 p17 p18 p19 p20
 *                 位 左 中 右 : p21 p22 p23
 *                 显示金额（如 005 表示 5 元）或货号（如 “  3”）
 *  蜂鸣器         p24   （无源，低电平触发模块，静音保持高电平）
 *  找零指示灯     p25（绿）—— 找零金额几元就闪几下
 *  提示指示灯     p26（红）—— 余额不足 / 售罄 / 退币时点亮
 *  货道库存灯     p27 p28 p29 p30 —— 1~4 号货道“有货”指示
 *                 亮 = 该货道还有货，灭 = 已售罄（不可选）
 *                 引脚 → 330Ω → LED 长脚 → 短脚 → GND
 *  ---------------------------------------------------------------------------
 *
 *  售罄的体现方式（三重）：
 *    ① 该货道的库存灯**熄灭**，其余仍亮 —— 一眼看出哪个货道卖完了；
 *    ② 按售罄货道 → 数码管显示 “Err”、红灯点亮、蜂鸣器三声下行短音，且不选中；
 *    ③ 即使绕过选货直接按 # 确认，confirm() 里还有一道库存判断，同样拒绝成交。
 *  ---------------------------------------------------------------------------
 *
 *  状态机：
 *
 *     ┌──────────┐  投币 / 选货   ┌──────────┐  按 # 且余额够  ┌────────────┐
 *     │  ST_IDLE │ ────────────► │ ST_READY │ ─────────────► │ ST_DISPENSE│
 *     │  待机     │ ◄──────────── │ 已投币/   │                │  出货中     │
 *     └──────────┘   20 秒无操作   │ 已选货    │ ◄──────────── └────────────┘
 *          ▲        或按 * 退币   └──────────┘   1.2 秒后
 *          └──────────────────────────┘
 *
 *  操作示例：
 *    按 S3（选 3 号货道，8 元）→ 数码管显示 “  3”
 *    连按 S5 五次（投 5 元）→ 显示 “005”
 *    按 S7 确认 → 余额不足，红灯闪 + 低频提示，不成交
 *    再按 S5 三次 → 显示 “008”，按 S7 → 出货音、绿灯闪 0 下（刚好），回到待机
 * ============================================================================= */

#include "mbed.h"

#include <cstdint>

/* ============================ 1. 用户配置区 ============================== */

#define LED_ON_LEVEL   1          /* 外接 LED 高电平点亮 */
#define SEG_ON_LEVEL   1          /* 共阴数码管：段高电平亮 */
#define DIG_ON_LEVEL   0          /* 共阴数码管：位选低电平选中 */

/* 无源蜂鸣器模块：低电平触发，静音时输出高电平 */
#define BUZZER_IDLE_LEVEL   1

/* 时间参数（毫秒） */
#define IDLE_MS        20000u     /* 无操作自动退币 */
#define DISPENSE_MS     1200u     /* 出货动作持续时间 */
#define MSG_MS          2000u     /* 提示信息显示时间 */
#define BLINK_MS         180u     /* 找零灯每次亮/灭的时间 */
#define NOTE_MS          140u     /* 每个音符的时长 */

#define IDLE_US        (IDLE_MS * 1000u)
#define DISPENSE_US    (DISPENSE_MS * 1000u)
#define MSG_US         (MSG_MS * 1000u)

/* 商品单价（元） */
static const int  PRICE[4]  = {3, 5, 8, 10};
#define STOCK_PER_LANE  3

/* 状态机 */
#define ST_IDLE        0          /* 待机：金额为 0、未选货 */
#define ST_READY       1          /* 已投币或已选货，等待确认 */
#define ST_DISPENSE    2          /* 出货中 */

/* 显示内容 */
#define VIEW_AMOUNT    0          /* 显示金额 */
#define VIEW_LANE      1          /* 显示货号 */

/* 按键编号（面板 S1~S16 按行排列，下标 = S 号 - 1） */
#define KEY_L1         0          /* S1 货道 1 */
#define KEY_L2         1          /* S2 货道 2 */
#define KEY_L3         2          /* S3 货道 3 */
#define KEY_L4         3          /* S4 货道 4 */
#define KEY_COIN       4          /* S5 投币 */
#define KEY_REFUND     5          /* S6 “*” 退币 */
#define KEY_CONFIRM    6          /* S7 “#” 确认 */

/* ========================== 2. 硬件引脚定义 ============================== */

static const PinName ROW_PINS[4]   = {p5, p6, p7, p8};      /* 行：输入，内部上拉 */
static const PinName COL_PINS[4]   = {p9, p10, p11, p12};   /* 列：输出，低电平扫描 */

static const PinName SEG_PINS[8]   = {p13, p14, p15, p16,   /* a b c d */
                                      p17, p18, p19, p20};  /* e f g dp */
static const PinName DIGIT_PINS[3] = {p21, p22, p23};       /* 左 中 右 */

static const PinName BUZZER_PIN    = p24;

static const PinName LED_CHANGE    = p25;                   /* 找零指示（绿） */
static const PinName LED_ALERT     = p26;                   /* 提示指示（红） */

/* 4 个货道的“有货”指示灯：亮=有货，灭=售罄。
 * 如果不想多接这 4 个灯，把 USE_STOCK_LED 改成 0 即可（功能不受影响）。 */
#define USE_STOCK_LED   1
static const PinName STOCK_LED[4]  = {p27, p28, p29, p30};

/* 段码表 0~9、E、r */
static const uint8_t FONT[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
#define SEG_E   0x79
#define SEG_r   0x50

static inline int segLevel(bool on) { return on ? SEG_ON_LEVEL : !SEG_ON_LEVEL; }
static inline int digLevel(bool on) { return on ? DIG_ON_LEVEL : !DIG_ON_LEVEL; }
static inline int ledLevel(bool on) { return on ? LED_ON_LEVEL : !LED_ON_LEVEL; }

/* 字符 → 段码 */
static uint8_t glyph(char c)
{
    if (c >= '0' && c <= '9') return FONT[c - '0'];
    if (c == 'E') return SEG_E;
    if (c == 'r') return SEG_r;
    if (c == '-') return 0x40;
    return 0x00;
}

/* 极短忙等：列线拉低后等电平稳定 */
static inline void settleDelay()
{
    for (volatile int i = 0; i < 60; i++) {
        /* 空循环 */
    }
}

/* ============================== 3. 数码管 =============================== */

class Seg3 {
public:
    Seg3();
    void clear();
    void refresh();
    void show(char c0, char c1, char c2);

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
        dig_[d]->write(digLevel(false));        /* 先全灭，防鬼影 */
    }
    uint8_t m = buf_[cur_];
    for (int s = 0; s < 8; s++) {
        seg_[s]->write(segLevel((m >> s) & 0x01));
    }
    dig_[cur_]->write(digLevel(true));
    cur_ = (cur_ + 1) % 3;
}

void Seg3::show(char c0, char c1, char c2)
{
    buf_[0] = glyph(c0);
    buf_[1] = glyph(c1);
    buf_[2] = glyph(c2);
}

/* ============================ 4. 4x4 矩阵键盘 ============================ */

struct KeyEvent {
    int      key;
    uint32_t us;
};

class Keypad {
public:
    Keypad();
    void sample();
    bool pop(int &key, uint32_t &us);
    void flush();

private:
    int  scanRaw();
    void push(int k, uint32_t us);

    DigitalIn  *row_[4];
    DigitalOut *col_[4];
    int         raw_;
    int         stable_;
    uint32_t    contactUs_;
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
                return r * 4 + c;       /* = S 号 - 1 */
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

    if (k != raw_) {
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
    if ((uint32_t)(nowUs - dbStartUs_) < 10000) {   /* 10ms 消抖 */
        return;
    }

    stable_ = k;
    if (k >= 0) {
        push(k, contactUs_);
    }
}

void Keypad::push(int k, uint32_t us)
{
    int next = (head_ + 1) % 8;
    if (next == tail_) {
        return;
    }
    q_[head_].key = k;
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

/* ============================== 6. 音效表 =============================== */

/* 以 0 结尾的音符表 */
static const float MEL_KEY[]      = {1568.0f, 0};                 /* 按键“嘀” */
static const float MEL_DISPENSE[] = {1046.0f, 1318.0f, 1568.0f, 0};/* 出货“叮咚叮” */
static const float MEL_ERROR[]    = {330.0f, 330.0f, 0};          /* 余额不足“嘟嘟” */
static const float MEL_SOLDOUT[]  = {392.0f, 330.0f, 262.0f, 0};  /* 售罄：三声下行 */
static const float MEL_REFUND[]   = {784.0f, 523.0f, 0};          /* 退币 */

/* ================================ 7. 应用 =============================== */

class App {
public:
    App();
    void run();

private:
    void tick();
    uint32_t now() const { return (uint32_t)frameTimer_.elapsed_time().count(); }
    void update(uint32_t nowUs);

    void onKey(int k);
    void confirm();
    void refund(bool timeout);
    void showNormal();
    void showMsg(const char *m);
    void playMelody(const float *m);
    void startBlink(int n);

    Seg3        disp_;
    Keypad      keys_;
    Buzzer      buzz_;
    DigitalOut  ledChange_;
    DigitalOut  ledAlert_;
#if USE_STOCK_LED
    DigitalOut *stockLed_[4];
#endif
    bool        alertOn_   = false;      /* 提示灯状态：出错后常亮，下次有效操作才灭 */

    Timer       frameTimer_;
    uint32_t    lastFrameUs_ = 0;
    uint32_t    lastScanUs_  = 0;

    int         state_     = ST_IDLE;
    int         amount_    = 0;          /* 当前金额（元） */
    int         lane_      = 0;          /* 0 = 未选货 */
    int         view_      = VIEW_AMOUNT;
    uint8_t     stock_[4];               /* 各货道库存 */

    uint32_t    lastActUs_ = 0;          /* 最后一次操作时刻 */
    uint32_t    dispEndUs_ = 0;          /* 出货结束时刻 */

    char        msg_[3]    = {' ', ' ', ' '};
    uint32_t    msgEndUs_  = 0;          /* >0 表示正在显示提示 */

    const float *mel_      = 0;
    int         melIdx_    = 0;
    uint32_t    melNextUs_ = 0;

    int         blinkLeft_ = 0;          /* 还要闪几下 */
    bool        blinkOn_   = false;
    uint32_t    blinkNextUs_ = 0;
};

App::App()
    : buzz_(BUZZER_PIN),
      ledChange_(LED_CHANGE, ledLevel(false)),
      ledAlert_(LED_ALERT, ledLevel(false))
{
    for (int i = 0; i < 4; i++) {
        stock_[i] = STOCK_PER_LANE;
    }
#if USE_STOCK_LED
    for (int i = 0; i < 4; i++) {
        stockLed_[i] = new DigitalOut(STOCK_LED[i], ledLevel(false));
    }
#endif
    frameTimer_.start();
}

void App::tick()
{
    buzz_.poll();

    uint32_t nowUs = now();

    if ((uint32_t)(nowUs - lastFrameUs_) >= 2000) {
        lastFrameUs_ = nowUs;
        disp_.refresh();
    }
    if ((uint32_t)(nowUs - lastScanUs_) >= 2000) {
        lastScanUs_ = nowUs;
        keys_.sample();
    }
}

void App::showNormal()
{
    if (view_ == VIEW_LANE && lane_ > 0) {
        disp_.show(' ', ' ', (char)('0' + lane_));       /* “  3” = 货道 3 */
    } else {
        int a = amount_;
        if (a > 99) a = 99;
        disp_.show((char)('0' + a / 100),
                   (char)('0' + (a / 10) % 10),
                   (char)('0' + a % 10));                /* “005” = 5 元 */
    }
}

void App::showMsg(const char *m)
{
    msg_[0] = m[0] ? m[0] : ' ';
    msg_[1] = m[1] ? m[1] : ' ';
    msg_[2] = m[2] ? m[2] : ' ';
    msgEndUs_ = now() + MSG_US;
}

void App::playMelody(const float *m)
{
    mel_ = m;
    melIdx_ = 0;
    melNextUs_ = now();
}

void App::startBlink(int n)
{
    if (n > 9) n = 9;                 /* 最多闪 9 下，避免等太久 */
    blinkLeft_ = n;
    blinkOn_ = false;
    blinkNextUs_ = now();
}

void App::update(uint32_t nowUs)
{
    /* --- 音符播放 --- */
    if (mel_ != 0 && (int32_t)(nowUs - melNextUs_) >= 0) {
        float f = mel_[melIdx_];
        if (f <= 0.0f) {
            buzz_.off();
            mel_ = 0;
        } else {
            buzz_.tone(f);
            melIdx_++;
            melNextUs_ = nowUs + NOTE_MS * 1000u;
        }
    }

    /* --- 找零灯闪烁 --- */
    if (blinkLeft_ > 0 || blinkOn_) {
        if ((int32_t)(nowUs - blinkNextUs_) >= 0) {
            if (!blinkOn_) {
                blinkOn_ = true;
                ledChange_.write(ledLevel(true));
            } else {
                blinkOn_ = false;
                ledChange_.write(ledLevel(false));
                blinkLeft_--;
            }
            blinkNextUs_ = nowUs + BLINK_MS * 1000u;
        }
    } else {
        ledChange_.write(ledLevel(false));
    }

    /* --- 提示灯：出错后常亮，直到下一次有效操作为止 --- */
    ledAlert_.write(ledLevel(alertOn_));

    /* --- 提示文字：到时间就撤掉，回到正常显示（这一句不能少，否则会一直停在 Err） --- */
    if (msgEndUs_ != 0 && (int32_t)(nowUs - msgEndUs_) >= 0) {
        msgEndUs_ = 0;
    }

    /* --- 货道库存灯：有货 = 亮，售罄 = 灭 --- */
#if USE_STOCK_LED
    for (int i = 0; i < 4; i++) {
        stockLed_[i]->write(ledLevel(stock_[i] > 0));
    }
#endif

    /* --- 状态机 --- */
    switch (state_) {
    case ST_IDLE:
        if (amount_ > 0 || lane_ > 0) {
            state_ = ST_READY;              /* 有投币或有选货 */
        }
        break;

    case ST_READY:
        /* 20 秒无任何操作：自动退币 */
        if ((uint32_t)(nowUs - lastActUs_) >= IDLE_US) {
            refund(true);
        }
        break;

    case ST_DISPENSE:
        if ((int32_t)(nowUs - dispEndUs_) >= 0) {
            state_ = ST_IDLE;
        }
        break;
    }

    /* --- 显示 --- */
    if (msgEndUs_ != 0) {
        disp_.show(msg_[0], msg_[1], msg_[2]);
    } else {
        showNormal();
    }
}

void App::confirm()
{
    if (lane_ == 0) {
        playMelody(MEL_ERROR);
        showMsg("E--");
        alertOn_ = true;
        return;
    }
    if (stock_[lane_ - 1] == 0) {          /* 售罄：正常流程里选货时已拦住，这里双保险 */
        playMelody(MEL_SOLDOUT);
        showMsg("Err");
        alertOn_ = true;
        return;
    }

    int price = PRICE[lane_ - 1];
    if (amount_ < price) {                 /* 余额不足：不成交 */
        playMelody(MEL_ERROR);
        showMsg("Err");
        alertOn_ = true;
        return;
    }

    /* 成交 */
    alertOn_ = false;
    msgEndUs_ = 0;                         /* 撤掉之前的提示，立刻显示新状态 */
    stock_[lane_ - 1]--;
    int change = amount_ - price;

    amount_ = 0;
    lane_   = 0;
    view_   = VIEW_AMOUNT;

    playMelody(MEL_DISPENSE);              /* 出货音 */
    startBlink(change);                    /* 找零：几元闪几下 */

    state_ = ST_DISPENSE;
    dispEndUs_ = now() + DISPENSE_US;
    lastActUs_ = now();
}

void App::refund(bool timeout)
{
    int back = amount_;

    amount_ = 0;
    lane_   = 0;
    view_   = VIEW_AMOUNT;
    state_  = ST_IDLE;

    if (back > 0) {
        playMelody(MEL_REFUND);
        startBlink(back);
    }
    if (timeout) {
        showMsg("---");
        alertOn_ = true;
    }
}

void App::onKey(int k)
{
    if (state_ == ST_DISPENSE) {           /* 出货中不响应 */
        return;
    }

    lastActUs_ = now();

    if (k >= KEY_L1 && k <= KEY_L4) {
        int lane = k - KEY_L1 + 1;
        if (stock_[lane - 1] == 0) {       /* 售罄：不可选 */
            playMelody(MEL_SOLDOUT);       /* 三声下行短音，和“余额不足”区分开 */
            showMsg("Err");
            alertOn_ = true;               /* 红灯常亮 */
            return;
        }
        alertOn_ = false;
        msgEndUs_ = 0;                     /* 立刻撤掉 Err，恢复正常显示 */
        lane_ = lane;
        view_ = VIEW_LANE;
        playMelody(MEL_KEY);
    } else if (k == KEY_COIN) {
        if (amount_ < 99) {
            amount_++;
        }
        alertOn_ = false;
        msgEndUs_ = 0;
        view_ = VIEW_AMOUNT;
        playMelody(MEL_KEY);
    } else if (k == KEY_REFUND) {
        alertOn_ = false;
        msgEndUs_ = 0;
        if (amount_ > 0) {
            refund(false);                 /* 里面有退币音 + 找零闪烁 */
        } else {
            playMelody(MEL_KEY);
        }
    } else if (k == KEY_CONFIRM) {
        confirm();
    }
}

void App::run()
{
    /* 上电自检：数码管 888、所有指示灯全亮、响一声 */
    disp_.show('8', '8', '8');
    ledChange_.write(ledLevel(true));
    ledAlert_.write(ledLevel(true));
#if USE_STOCK_LED
    for (int i = 0; i < 4; i++) {
        stockLed_[i]->write(ledLevel(true));
    }
#endif

    buzz_.tone(1500.0f);
    uint32_t t0 = now();
    while ((uint32_t)(now() - t0) < 200u * 1000u) {
        tick();
    }
    buzz_.off();
    t0 = now();
    while ((uint32_t)(now() - t0) < 600u * 1000u) {
        tick();
    }

    ledChange_.write(ledLevel(false));
    ledAlert_.write(ledLevel(false));
#if USE_STOCK_LED
    for (int i = 0; i < 4; i++) {
        stockLed_[i]->write(ledLevel(stock_[i] > 0));   /* 有货的保持亮 */
    }
#endif

    state_     = ST_IDLE;
    amount_    = 0;
    lane_      = 0;
    view_      = VIEW_AMOUNT;
    alertOn_   = false;
    lastActUs_ = now();

    while (true) {
        tick();

        int k;
        uint32_t us;
        while (keys_.pop(k, us)) {
            onKey(k);
        }

        update(now());
    }
}

int main()
{
    App app;
    app.run();
    return 0;
}