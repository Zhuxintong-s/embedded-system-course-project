/*
 ******************************************************************
 *  超声波身高测量仪  Mbed OS 6 / LPC1768
 *  ------------------------------------------------------------------
 *  任务：超声模块装顶部向下测距，身高 = 标定基准高度 - 测得距离；
 *        键盘输入并掉电保存标定基准；标定 / 测量 / 记录 三种模式；
 *        连测 5 次，剔除与中值相差超过 3cm 的异常点后取平均；
 *        数码管显示三位整数身高(cm)，测完蜂鸣短提示；
 *        身高超出 100~200cm 显示 "Err"。
 *
 *  硬件（沿用现有面包板接线）：
 *    数码管：段选 a~dp = p5~p12，位选 左/中/右 = p13/p14/p15（共阴极）
 *    矩阵键盘：行 R1~R4 = p26~p29（输出），列 C1~C4 = p22~p25（内部上拉）
 *    蜂鸣器：I/O → p21（VCC 3.3V，GND 共地）
 *    超声：Trig → p16，Echo → p17（Echo 5V，经 1k+2k 分压到 3.3V）
 *    状态灯：红 → p18（测量中/出错），绿 → p19（测量完成）
 *
 *  按键（S1~S16，行优先编号）：
 *    S1~S9 = 数字 1~9，S10 = 0（标定模式输入）
 *    S11 = 进入标定模式
 *    S12 = 提交标定（把基准值写入片上 Flash 掉电保存）
 *    S13 = 开始测量（采 5 次并滤波）
 *    S14 = 记录翻查（在最近 10 条记录之间切换）
 *
 *  编译：Keil Studio / Mbed Studio，mbed-os 6.x，Target = LPC1768
 ******************************************************************
 */

#include "mbed.h"
#include "FlashIAP.h"
#include <chrono>
#include <cmath>
#include <cstring>

using namespace std::chrono_literals;

/* ==================== 0. 可调参数 ==================== */
#define SEG_ACTIVE        1        // 共阴极：段选高电平亮（共阳极改 0）
#define DIGIT_ACTIVE      0        // 共阴极：位选低电平选中（共阳极改 1）

#define SAMPLE_CNT        5        // 每次测量采样次数
#define DEVIATION_CM      3        // 与中值相差超过 3cm 的点剔除
#define H_MIN             100      // 有效身高下限 cm
#define H_MAX             200      // 有效身高上限 cm
#define REC_MAX           10       // 最多保存最近 10 条记录

#define SONAR_WAIT_US     30000    // 等回波上升沿超时 30ms
#define SONAR_ECHO_US     25000    // 回波高电平最长 25ms
#define SAMPLE_GAP_MS     60       // 两次采样间隔，防串扰

/* ==================== 1. 数码管 ==================== */
static DigitalOut sgA(p5),  sgB(p6),  sgC(p7),  sgD(p8),
                  sgE(p9),  sgF(p10), sgG(p11), sgDP(p12);
static DigitalOut dg1(p13), dg2(p14), dg3(p15);

/* ==================== 2. 矩阵键盘 ==================== */
static DigitalOut r1(p26), r2(p27), r3(p28), r4(p29);
static DigitalOut* rowR[4] = { &r1, &r2, &r3, &r4 };
static DigitalIn c1(p22, PullUp), c2(p23, PullUp), c3(p24, PullUp), c4(p25, PullUp);
static DigitalIn* colC[4] = { &c1, &c2, &c3, &c4 };

/* ==================== 3. 蜂鸣器 / 超声 / 状态灯 ==================== */
static PwmOut     buzzer(p21);
static DigitalOut trig(p16);
static DigitalIn  echo(p17);
static DigitalOut ledRed(p18), ledGreen(p19);

/* ==================== 4. 矩阵扫描 + 消抖 ==================== */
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
            return raw;                        // 只在按下沿报一次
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

/* ==================== 5. 掉电保存（片上 Flash） ==================== */
struct Store {
    uint32_t magic;                 // 有效标志，不等于约定值就是首次上电
    int16_t  href;                 // 标定基准高度（模块到地面）cm
    int16_t  rec[REC_MAX];          // 最近记录（环形存放）
    uint8_t  rec_cnt;               // 已存记录条数（不超过 REC_MAX）
    uint8_t  rec_head;              // 下一条记录写入的位置
};

static mbed::FlashIAP iap;
static uint32_t  flashAddr = 0;
static Store     store;

static void storageInit()
{
    iap.init();
    const uint32_t start = iap.get_flash_start();
    const uint32_t size   = iap.get_flash_size();
    const uint32_t sect   = iap.get_sector_size(start + size - 1);
    flashAddr = start + size - sect;          // 取片子最后一个扇区存数据

    iap.read(&store, flashAddr, sizeof(Store));
    if (store.magic != 0x48474831u) {
        store.href = 170;                    // 缺省基准 170cm
        store.rec_cnt = 0;
        store.rec_head = 0;
        memset(store.rec, 0, sizeof(store.rec));
    }
}

static void storageSave()
{
    const uint32_t sect = iap.get_sector_size(flashAddr);
    store.magic = 0x48474831u;
    iap.erase(flashAddr, sect);
    iap.program(&store, flashAddr, sizeof(Store));
}

/* ==================== 6. 数码管字形表 ==================== */
// bit0=a … bit6=g bit7=dp，1 = 亮；E=0x79，r=0x50（小写 r）
static const uint8_t SEG_CODE[10] = {
    0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};
static const uint8_t SEG_E = 0x79, SEG_R = 0x50;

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

/* ==================== 7. 显示扫描（Ticker 2ms） ==================== */
static volatile uint16_t g_dispVal  = 0;     // 要显示的整数
static volatile uint8_t   g_dispErr  = 0;      // 1 = 显示 "Err"

static Timer    g_clock;
static uint32_t now_ms() { return (uint32_t)g_clock.read_ms(); }

static void scanISR()
{
    static uint8_t idx = 0;
    dg1 = !DIGIT_ACTIVE;
    dg2 = !DIGIT_ACTIVE;
    dg3 = !DIGIT_ACTIVE;

    if (g_dispErr) {
        static const uint8_t errGlyph[3] = { SEG_E, SEG_R, SEG_R };
        writeSeg(errGlyph[idx]);
    } else {
        const uint16_t v = g_dispVal;
        uint8_t d = 0;
        if (idx == 0)      d = v / 100;
        else if (idx == 1) d = (v / 10) % 10;
        else               d = v % 10;
        writeSeg(SEG_CODE[d % 10]);              // 三位固定显示，前导 0 也亮
    }

    if (idx == 0)      dg1 = DIGIT_ACTIVE;
    else if (idx == 1) dg2 = DIGIT_ACTIVE;
    else               dg3 = DIGIT_ACTIVE;

    idx = (uint8_t)((idx + 1) % 3);
}

/* ==================== 8. 超声测距与滤波 ==================== */
// 返回距离 cm；无回波返回 -1
static float measureCm()
{
    trig = 0; wait_us(2);
    trig = 1; wait_us(10); trig = 0;          // 10µs 触发脉冲

    Timer t; t.start();
    while (!echo.read()) {
        if (t.read_us() > SONAR_WAIT_US) return -1.0f;
    }
    const uint32_t t0 = t.read_us();
    while (echo.read()) {
        if (t.read_us() - t0 > SONAR_ECHO_US) return -1.0f;
    }
    const uint32_t us = t.read_us() - t0;
    return us / 58.0f;                        // 往返折算，约 58µs/cm
}

// 5 次采样：剔掉无效点，按中值剔掉偏差 >3cm 的点，剩下取平均；全无效返回 -1
static int16_t filterHeight(float raw[SAMPLE_CNT])
{
    float a[SAMPLE_CNT];
    int n = 0;
    for (int i = 0; i < SAMPLE_CNT; i++) {
        if (raw[i] >= 0.0f && raw[i] <= 400.0f) a[n++] = raw[i];
    }
    if (n == 0) return -1;

    for (int i = 0; i < n - 1; i++)          // 冒泡排序找中值
        for (int j = i + 1; j < n; j++)
            if (a[j] < a[i]) { const float t = a[i]; a[i] = a[j]; a[j] = t; }

    const float med = a[n / 2];
    float sum = 0.0f; int cnt = 0;
    for (int i = 0; i < n; i++) {
        if (fabsf(a[i] - med) <= DEVIATION_CM) { sum += a[i]; cnt++; }
    }
    if (cnt == 0) { sum = med; cnt = 1; }
    return (int16_t)(sum / cnt + 0.5f);
}

/* ==================== 9. 蜂鸣提示 ==================== */
static void beep(float freqHz, int ms)
{
    buzzer.period(1.0f / freqHz);
    buzzer.write(0.5f);
    ThisThread::sleep_for(std::chrono::milliseconds(ms));
    buzzer.write(0.0f);
}

/* ==================== 10. 工作状态机 ==================== */
enum Mode { M_CAL = 0, M_MEAS, M_REC, M_ERR };

static Mode    g_mode     = M_MEAS;
static int16_t g_height   = 0;             // 最近一次有效身高
static int16_t g_calEntry = 170;           // 标定模式正在输入的基准值
static uint8_t g_calDigits = 0;            // 标定已输入的数字位数
static uint8_t g_recIdx   = 0;             // 记录翻查下标（0 = 最新一条）
static int16_t g_recList[REC_MAX];         // 进记录时排好的显示顺序：最新在前
static uint8_t g_recLen   = 0;             // 本次显示的记录条数
static uint32_t g_rawUntil = 0;            // 临时显示原始键号的截止时间
static int16_t  g_rawCode  = 0;            // 刚按下的原始键号（诊断用）

static void ledStatus(bool red, bool green)
{
    ledRed   = red;
    ledGreen = green;
}

// 测量：采 5 次 → 滤波 → 判范围 → 存记录
static void doMeasure()
{
    ledStatus(true, false);

    float raw[SAMPLE_CNT];
    for (int i = 0; i < SAMPLE_CNT; i++) {
        raw[i] = measureCm();
        ThisThread::sleep_for(std::chrono::milliseconds(SAMPLE_GAP_MS));
    }

    const int16_t dist = filterHeight(raw);
    if (dist < 0) {                            // 五次都没回波
        g_mode = M_ERR;
        ledStatus(true, false);
        beep(880.0f, 120); ThisThread::sleep_for(120ms);
        beep(880.0f, 120);
        return;
    }

    const int16_t h = (int16_t)(store.href - dist + 0.5f);
    if (h < H_MIN || h > H_MAX) {              // 越界显示 Err
        g_mode = M_ERR;
        ledStatus(true, false);
        beep(880.0f, 120); ThisThread::sleep_for(120ms);
        beep(880.0f, 120);
        return;
    }

    g_height = h;
    store.rec[store.rec_head % REC_MAX] = h;   // 环形存最近 10 条
    store.rec_head++;
    if (store.rec_cnt < REC_MAX) store.rec_cnt++;
    storageSave();

    g_mode = M_MEAS;
    ledStatus(false, true);
    beep(1200.0f, 90);                         // 测完一声短提示
}

static void enterCal()
{
    g_mode      = M_CAL;
    g_calEntry  = 0;                        // 进标定直接从 0 开始输
    g_calDigits = 0;
    ledStatus(false, false);
    beep(1200.0f, 60);                      // 进标定滴一声
}

static void enterRec()
{
    g_mode   = M_REC;
    g_recLen = store.rec_cnt;
    g_recIdx = 0;                            // 从最新一条开始
    // 排成“最新在前、最早在后”的显示顺序
    for (uint8_t i = 0; i < g_recLen; i++) {
        const uint8_t src = (store.rec_head - 1 - i + REC_MAX) % REC_MAX;
        g_recList[i] = store.rec[src];
    }
    ledStatus(false, false);
    beep(1200.0f, 60);                      // 进记录滴一声
}

static void calConfirm()
{
    if (g_calEntry < H_MIN) g_calEntry = H_MIN;
    if (g_calEntry > H_MAX) g_calEntry = H_MAX;
    store.href = g_calEntry;
    storageSave();
    beep(1200.0f, 90);
    g_mode = M_MEAS;
}

static void calDigit(int d)
{
    if (g_calDigits >= 3) return;           // 已满三位，不再追加
    if (g_calDigits == 0) g_calEntry = d;   // 第一个数字替换原有基准
    else g_calEntry = (int16_t)(g_calEntry * 10 + d);
    g_calDigits++;
    if (g_calEntry > H_MAX) g_calEntry = H_MAX;
}

// 按键编号（S1~S16，行优先）：
//   S1~S9 = 数字 1~9，S10 = 0
//   S11 进标定，S12 提交标定，S13 开始测量，S14 记录翻查
// 下标 = 键号，值 = 对应数字，-1 = 该键不是数字
static const int8_t KEY_DIGIT[17] = {
    -1,  1,  2,  3,  4,  5,  6,  7,  8,  9,  0,
        -1, -1, -1, -1, -1, -1
};

/* ==================== 11. main ==================== */
int main()
{
    /* 上电自检：红绿灯闪一下，蜂鸣滴一声 */
    ledStatus(true, true);
    beep(880.0f, 150);
    ledStatus(false, false);

    static Ticker scanTimer;
    scanTimer.attach(&scanISR, 2ms);          // 2ms 刷一位，整屏 150Hz

    storageInit();
    g_clock.start();

    MatrixKeys keys;
    g_height = 0;
    g_mode   = M_MEAS;

    while (true) {
        const uint32_t now = now_ms();
        const int k = keys.poll();

        const bool wasRec = (g_mode == M_REC);
        if (g_mode == M_CAL) {
            /* 标定模式：S12 提交写入，S1~S10 输数字 */
            if (k == 12) {
                calConfirm();
            } else if (k >= 1 && k <= 16) {
                const int d = KEY_DIGIT[k];
                if (d >= 0) {
                    calDigit(d);
                } else {
                    g_rawCode = k;              // 非数字键：临时显示原始键号，方便核对面板
                    g_rawUntil = now_ms() + 1500;
                }
            }
        } else {
            if (wasRec) {
                /* 记录模式：S14 翻页，S11 进标定，S13 去测量 */
                if (k == 14) {
                    if (g_recIdx < g_recLen - 1) {
                        g_recIdx++;
                        beep(1200.0f, 60);      // 翻一条滴一声
                    }
                } else if (k == 11) {
                    enterCal();
                } else if (k == 13) {
                    doMeasure();
                }
            } else {
                switch (k) {
                    case 11: enterCal();   break;    // S11 进标定
                    case 13: doMeasure(); break;    // S13 开始测量
                    case 14: enterRec();  break;    // S14 进入记录翻查
                    default: break;
                }
            }
        }

        /* ---- 显示内容 ---- */
        g_dispErr = (g_mode == M_ERR);
        switch (g_mode) {
            case M_CAL: g_dispVal = (now_ms() < g_rawUntil) ? g_rawCode : g_calEntry; break;
            case M_REC: g_dispVal = g_recList[g_recIdx]; break;
            case M_ERR: g_dispVal = 0; break;
            default:    g_dispVal = g_height; break;
        }

        (void)now;
        ThisThread::sleep_for(10ms);
    }
}
