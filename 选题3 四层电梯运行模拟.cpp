/* =============================================================================
 *  大作业  选题三：四层电梯运行模拟
 *  平台 : mbed Studio + Mbed OS 6.x      目标板 : mbed LPC1768
 *
 *  题目要求（大作业指导书）：
 *    · 模拟一部四层电梯
 *    · 1~4 号键为楼层请求，另设“上行”“下行”“开门”三个功能键
 *    · 发光二极管表示当前楼层与运行方向
 *    · 数码管显示楼层与方向，如 3↑（七段管画不出箭头，用 U / d 代替）
 *    · 运行规则采用“顺向截梯”：保持当前方向运行，途中遇到同向请求即停靠，
 *      待同向请求全部响应完毕再反向
 *    · 每层停留 2 秒，到站时蜂鸣器发出提示音，上行与下行用不同音高
 *    · 运行过程中新按下的请求进入队列，不得丢失或重复响应
 *    · 无请求时电梯停在原位并熄灭方向指示
 *
 *  接线（与前面实验一致，只是把 5 个灯换成 4 个楼层灯 + 2 个方向灯）：
 *  ---------------------------------------------------------------------------
 *  4x4 矩阵按键   R1~R4 (输入，上拉) : p5  p6  p7  p8
 *                 C1~C4 (输出，扫描) : p9  p10 p11 p12
 *                 S1~S4 = 1~4 层请求
 *                 S5    = 上行（指定初始方向）
 *                 S6    = 下行（指定初始方向）
 *                 S7    = 开门
 *  3 位数码管     段 a b c d e f g dp : p13 p14 p15 p16 p17 p18 p19 p20
 *                 位 左 中 右 : p21 p22 p23
 *                 显示 [楼层][方向] ，方向用 U（上行）/ d（下行）/ 灭（停）
 *  蜂鸣器         p24   （无源，低电平触发模块，静音保持高电平）
 *  楼层指示灯     1F p25   2F p26   3F p27   4F p28
 *  方向指示灯     上行 p29   下行 p30
 *                 引脚 → 330Ω → LED 长脚 → 短脚 → GND
 *  ---------------------------------------------------------------------------
 *
 *  操作示例：
 *    电梯停在 1 层，按 S4（请求 4 层）→ 方向灯“上行”亮，数码管依次显示
 *    2U → 3U → 4U，到 4 层停 2 秒（上行提示音偏向高音），然后方向灯灭、停在 4 层
 *    运行中按 S2 → 请求进入队列，电梯在 4 层停完后再下行，途中 2 层截停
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
#define FLOOR_MS       1000u      /* 相邻两层运行时间 */
#define DOOR_MS        2000u      /* 每层停留时间 */
#define WAIT_MS        1500u      /* 关门准备时间：留时间继续按楼层/方向 */
#define BEEP_MS         120u      /* 按键/到站提示音长度 */

#define FLOOR_US       (FLOOR_MS * 1000u)
#define DOOR_US        (DOOR_MS  * 1000u)
#define WAIT_US        (WAIT_MS  * 1000u)

/* 音高：上行偏亮、下行偏低，短按键音更低 */
#define FREQ_UP       1046.0f
#define FREQ_DOWN      523.0f
#define FREQ_KEY       784.0f

/* 运行方向 */
#define DIR_STOP       0
#define DIR_UP         1
#define DIR_DOWN      -1

/* 状态机 */
#define ST_IDLE        0          /* 停靠、无请求 */
#define ST_WAIT        1          /* 关门准备（待发车） */
#define ST_MOVING      2          /* 两层之间运行 */
#define ST_DOOR        3          /* 到站停留 2 秒 */

#define FLOOR_NUM      4

/* 按键编号（面板 S1~S16 按行排列，下标 = S 号 - 1） */
#define KEY_F1         0          /* S1 请求 1 层 */
#define KEY_F2         1          /* S2 请求 2 层 */
#define KEY_F3         2          /* S3 请求 3 层 */
#define KEY_F4         3          /* S4 请求 4 层 */
#define KEY_UP         4          /* S5 上行 */
#define KEY_DOWN       5          /* S6 下行 */
#define KEY_OPEN       6          /* S7 开门 */

/* ========================== 2. 硬件引脚定义 ============================== */

static const PinName ROW_PINS[4]   = {p5, p6, p7, p8};      /* 行：输入，内部上拉 */
static const PinName COL_PINS[4]   = {p9, p10, p11, p12};   /* 列：输出，低电平扫描 */

static const PinName SEG_PINS[8]   = {p13, p14, p15, p16,   /* a b c d */
                                      p17, p18, p19, p20};  /* e f g dp */
static const PinName DIGIT_PINS[3] = {p21, p22, p23};       /* 左 中 右 */

static const PinName BUZZER_PIN    = p24;

static const PinName FLOOR_LED[4]  = {p25, p26, p27, p28};  /* 1F 2F 3F 4F */
static const PinName LED_UP        = p29;                   /* 上行指示 */
static const PinName LED_DOWN      = p30;                   /* 下行指示 */

/* 段码表 0~9 */
static const uint8_t FONT[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static inline int segLevel(bool on) { return on ? SEG_ON_LEVEL : !SEG_ON_LEVEL; }
static inline int digLevel(bool on) { return on ? DIG_ON_LEVEL : !DIG_ON_LEVEL; }
static inline int ledLevel(bool on) { return on ? LED_ON_LEVEL : !LED_ON_LEVEL; }

/* 字符 → 段码 */
static uint8_t glyph(char c)
{
    if (c >= '0' && c <= '9') return FONT[c - '0'];
    if (c == 'U') return 0x3E;      /* 上行符号 */
    if (c == 'd') return 0x5E;      /* 下行符号 */
    if (c == 'o') return 0x5C;      /* 开门指示（c d e g） */
    if (c == '-') return 0x40;      /* 横杠 */
    return 0x00;                    /* 空白 */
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

    if (k != raw_) {                    /* 状态变化：记下第一次接触时刻 */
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

/* ================================ 6. 应用 =============================== */

class App {
public:
    App();
    void run();

private:
    void tick();
    uint32_t now() const { return (uint32_t)frameTimer_.elapsed_time().count(); }
    void update(uint32_t nowUs);

    void onKey(int k);
    void showState();
    void beep(float hz, uint32_t ms);

    bool reqAt(int f) const        { return (reqMask_ >> (f - 1)) & 0x01; }
    void clearReq(int f)           { reqMask_ &= (uint8_t)~(1u << (f - 1)); }
    void addReq(int f)             { reqMask_ |= (uint8_t)(1u << (f - 1)); }
    bool hasAbove() const          { return (reqMask_ >> curFloor_) != 0; }
    bool hasBelow() const
    {
        uint8_t m = (uint8_t)((1u << (curFloor_ - 1)) - 1u);
        return (reqMask_ & m) != 0;
    }
    bool hasAhead() const          { return dir_ > 0 ? hasAbove() : hasBelow(); }
    void pickDir();

    Seg3        disp_;
    Keypad      keys_;
    Buzzer      buzz_;

    DigitalOut *floorLed_[FLOOR_NUM];
    DigitalOut  ledUp_;
    DigitalOut  ledDown_;

    Timer       frameTimer_;
    uint32_t    lastFrameUs_ = 0;
    uint32_t    lastScanUs_  = 0;

    int         curFloor_    = 1;
    int         dir_         = DIR_STOP;
    int         dirPref_     = DIR_STOP;
    uint8_t     reqMask_     = 0;
    int         state_       = ST_IDLE;
    uint32_t    moveStartUs_ = 0;
    uint32_t    doorStartUs_ = 0;
    uint32_t    waitStartUs_ = 0;
    uint32_t    beepEndUs_   = 0;
};

App::App()
    : buzz_(BUZZER_PIN),
      ledUp_(LED_UP, ledLevel(false)),
      ledDown_(LED_DOWN, ledLevel(false))
{
    for (int i = 0; i < FLOOR_NUM; i++) {
        floorLed_[i] = new DigitalOut(FLOOR_LED[i], ledLevel(false));
    }
    frameTimer_.start();
}

void App::tick()
{
    buzz_.poll();

    uint32_t nowUs = now();

    if ((uint32_t)(nowUs - lastFrameUs_) >= 2000) {     /* 每 2ms 刷新一位 */
        lastFrameUs_ = nowUs;
        disp_.refresh();
    }
    if ((uint32_t)(nowUs - lastScanUs_) >= 2000) {      /* 每 2ms 扫一次键盘 */
        lastScanUs_ = nowUs;
        keys_.sample();
    }
}

/* 显示：[楼层][方向][门]
 * 方向：U 上行 / d 下行 / 空白 停靠
 * 门  ：o 开门中 / 空白 关门 */
void App::showState()
{
    char c = ' ';
    if (dir_ > 0)      c = 'U';
    else if (dir_ < 0) c = 'd';

    char door = (state_ == ST_DOOR) ? 'o' : ' ';

    disp_.show((char)('0' + curFloor_), c, door);
}

/* 楼层灯：只有当前层亮 */
void App::update(uint32_t nowUs)
{
    /* 提示音计时 */
    if (beepEndUs_ != 0 && (int32_t)(nowUs - beepEndUs_) >= 0) {
        buzz_.off();
        beepEndUs_ = 0;
    }

    /* 楼层灯 / 方向灯 */
    for (int i = 0; i < FLOOR_NUM; i++) {
        floorLed_[i]->write(ledLevel(i + 1 == curFloor_));
    }
    ledUp_.write(ledLevel(dir_ > 0));
    ledDown_.write(ledLevel(dir_ < 0));

    switch (state_) {
    case ST_IDLE:
        if (reqMask_ == 0) {
            dir_ = DIR_STOP;                 /* 无请求：停原位、灭方向灯 */
            break;
        }
        if (reqAt(curFloor_)) {              /* 当前层有请求：直接开门 */
            clearReq(curFloor_);
            state_ = ST_DOOR;
            doorStartUs_ = nowUs;
            beep(FREQ_KEY, BEEP_MS);
            break;
        }
        pickDir();                           /* 顺向截梯：先定方向 */
        if (dir_ == DIR_STOP) {
            break;
        }
        state_ = ST_WAIT;                    /* 关门准备：留 1.5 秒给乘客继续按键 */
        waitStartUs_ = nowUs;
        break;

    case ST_WAIT:
        /* 待发车期间可以继续按楼层、按上/下行改方向 */
        if (reqAt(curFloor_)) {              /* 本层又冒出请求：直接开门 */
            clearReq(curFloor_);
            state_ = ST_DOOR;
            doorStartUs_ = nowUs;
            beep(FREQ_KEY, BEEP_MS);
            break;
        }
        pickDir();
        if (dir_ == DIR_STOP) {              /* 请求被取消完了 */
            state_ = ST_IDLE;
            break;
        }
        if ((uint32_t)(nowUs - waitStartUs_) >= WAIT_US) {
            dirPref_ = DIR_STOP;             /* 发车，方向偏好已用完 */
            state_ = ST_MOVING;
            moveStartUs_ = nowUs;
        }
        break;

    case ST_MOVING:
        if ((uint32_t)(nowUs - moveStartUs_) >= FLOOR_US) {
            curFloor_ += dir_;
            moveStartUs_ = nowUs;

            if (reqAt(curFloor_)) {          /* 同向请求：截停 */
                clearReq(curFloor_);
                state_ = ST_DOOR;
                doorStartUs_ = nowUs;
                beep(dir_ > 0 ? FREQ_UP : FREQ_DOWN, BEEP_MS);
                break;
            }
            if (!hasAhead()) {               /* 前方没请求了 */
                if (dir_ > 0 ? hasBelow() : hasAbove()) {
                    dir_ = -dir_;            /* 掉头 */
                } else {
                    dir_ = DIR_STOP;         /* 全部响应完，就地停 */
                    state_ = ST_IDLE;
                }
            }
        }
        break;

    case ST_DOOR:
        if ((uint32_t)(nowUs - doorStartUs_) >= DOOR_US) {
            /* 2 秒到，关门后按顺向截梯决定下一步 */
            if (dir_ > 0) {
                if (hasAbove())      { /* 继续上行 */ }
                else if (hasBelow()) { dir_ = DIR_DOWN; }
                else                 { dir_ = DIR_STOP; state_ = ST_IDLE; }
            } else if (dir_ < 0) {
                if (hasBelow())      { /* 继续下行 */ }
                else if (hasAbove()) { dir_ = DIR_UP; }
                else                 { dir_ = DIR_STOP; state_ = ST_IDLE; }
            } else {
                if (reqMask_ == 0) {
                    state_ = ST_IDLE;
                    break;
                }
                pickDir();
            }
            if (dir_ != DIR_STOP) {
                dirPref_ = DIR_STOP;         /* 发车，方向偏好清零 */
                state_ = ST_MOVING;
                moveStartUs_ = nowUs;
            } else {
                state_ = ST_IDLE;
            }
        }
        break;
    }

    showState();
}

/* 定方向：优先用户按的上/下行，否则朝更近的一侧
 * 注意：这里不清除 dirPref_，让偏好在整个“关门准备”期间一直有效，
 *       直到真正发车时才清零（见 ST_WAIT）。 */
void App::pickDir()
{
    bool up = hasAbove();
    bool dn = hasBelow();

    if (!up && !dn) { dir_ = DIR_STOP; return; }

    if (dirPref_ == DIR_UP && up)   { dir_ = DIR_UP;   return; }
    if (dirPref_ == DIR_DOWN && dn) { dir_ = DIR_DOWN; return; }

    if (up && dn) {
        /* 两侧都有：走向更近的一侧，靠近时电梯响应更快 */
        int dUp = FLOOR_NUM - curFloor_;         /* 到最高层距离 */
        int dDn = curFloor_ - 1;                 /* 到最低层距离 */
        dir_ = (dUp <= dDn) ? DIR_UP : DIR_DOWN;
    } else {
        dir_ = up ? DIR_UP : DIR_DOWN;
    }
}

void App::beep(float hz, uint32_t ms)
{
    buzz_.tone(hz);
    beepEndUs_ = now() + ms * 1000u;
}

void App::onKey(int k)
{
    if (k >= KEY_F1 && k <= KEY_F4) {
        addReq(k - KEY_F1 + 1);          /* 楼层请求入队（置位，重复按不会重复响应） */
        beep(FREQ_KEY, BEEP_MS);
    } else if (k == KEY_UP) {
        dirPref_ = DIR_UP;
        beep(FREQ_KEY, BEEP_MS);
    } else if (k == KEY_DOWN) {
        dirPref_ = DIR_DOWN;
        beep(FREQ_KEY, BEEP_MS);
    } else if (k == KEY_OPEN) {
        if (state_ == ST_IDLE || state_ == ST_WAIT || state_ == ST_DOOR) {
            clearReq(curFloor_);
            state_ = ST_DOOR;            /* 重新计时 2 秒 */
            doorStartUs_ = now();
            beep(FREQ_KEY, BEEP_MS);
        }
    }
}

void App::run()
{
    /* 上电自检：四层灯 + 两个方向灯全亮，数码管 888，响一声 */
    for (int i = 0; i < FLOOR_NUM; i++) {
        floorLed_[i]->write(ledLevel(true));
    }
    ledUp_.write(ledLevel(true));
    ledDown_.write(ledLevel(true));
    disp_.show('8', '8', '8');
    beep(1500.0f, 200);

    /* 等自检结束（仍然刷新显示和键盘） */
    uint32_t t0 = now();
    while ((uint32_t)(now() - t0) < 800u * 1000u) {
        tick();
        if (beepEndUs_ != 0 && (int32_t)(now() - beepEndUs_) >= 0) {
            buzz_.off();
            beepEndUs_ = 0;
        }
    }

    state_  = ST_IDLE;
    dir_    = DIR_STOP;
    curFloor_ = 1;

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