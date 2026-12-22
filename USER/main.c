#include "stm32f10x.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>

/* ============================================================
 * BusStopMonitor step8: LD2450 单模块调试固件（不含 MQTT/ADC/DHT11）
 *
 *   USART3 (PB10/PB11, 115200): 调试打印，CH340 -> XCOM
 *   USART1 (PA9=TX, PA10=RX, 256000 8N1): 接 LD2450
 *
 *   接线（测 LD2450 时先把 BC260Y 全部拔掉，腾出 CH340 的 5V 和 GND）：
 *     LD2450 5V  -> CH340 5V
 *     LD2450 GND -> 底排 GND
 *     LD2450 RX  -> PA9  (STM32 USART1_TX)
 *     LD2450 TX  -> PA10 (STM32 USART1_RX)
 *
 *   LD2450 输出帧（10 帧/秒，每帧 30 字节）：
 *     AA FF 03 00 | 目标1(8B) 目标2(8B) 目标3(8B) | 55 CC
 *     每个目标: X坐标(int16 符号位+数值, mm) Y坐标(同, mm)
 *               速度(同, cm/s) 距离分辨率(uint16, mm)
 *     注意：坐标/速度的最高位 1=正、0=负，其余 15 位是绝对值
 *
 *   LD2450_LOOPBACK_TEST = 1：自测模式，不需要雷达。
 *     用一根杜邦线把 PA9 和 PA10 短接，固件每 100ms 往 USART1
 *     发一帧手册示例帧（AA FF 03 00 0E 03 B1 86 10 00 40 01 ... 55 CC），
 *     回读后应解析出 T1: x=-782 y=1713 d=1883 v=-16。
 *     用来验证 USART1 收发 + 解析逻辑；正常接雷达时保持 0。
 * ============================================================ */
#define LD2450_LOOPBACK_TEST  0

/* ================= USART3: debug printf (CH340, 115200) ================= */
static void USART3_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = 115200;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART3, &USART_InitStructure);
    USART_Cmd(USART3, ENABLE);
}

int fputc(int ch, FILE *f)
{
    while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
    USART_SendData(USART3, (uint8_t)ch);
    return ch;
}

/* ================= USART1: LD2450 (256000 8N1) ================= */
#define RADAR_RB_SIZE  1024
static volatile uint8_t  radar_rb[RADAR_RB_SIZE];
static volatile uint16_t radar_w = 0;
static volatile uint16_t radar_r = 0;
static volatile uint32_t radar_rx_bytes = 0;

static void USART1_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX -> 雷达 RX */
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 = USART1_RX <- 雷达 TX */
    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = 256000;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET)
    {
        uint8_t  c = (uint8_t)USART_ReceiveData(USART1);
        uint16_t next = (uint16_t)((radar_w + 1) & (RADAR_RB_SIZE - 1));
        if (next != radar_r)                 /* 缓冲区满则丢弃新字节 */
        {
            radar_rb[radar_w] = c;
            radar_w = next;
        }
        radar_rx_bytes++;
    }
    /* 溢出错误：读 SR 再读 DR 清除，防止接收卡死 */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
    {
        volatile uint16_t dummy;
        dummy = USART1->SR;
        dummy = USART1->DR;
        (void)dummy;
    }
}

static int radar_pop(void)
{
    uint8_t c;
    if (radar_r == radar_w) return -1;
    c = radar_rb[radar_r];
    radar_r = (uint16_t)((radar_r + 1) & (RADAR_RB_SIZE - 1));
    return (int)c;
}

/* ================= LD2450 帧解析 ================= */
#define RADAR_FRAME_LEN  30

static uint8_t radar_frame[RADAR_FRAME_LEN];
static uint8_t radar_hdr_idx   = 0;   /* 0=找帧头, 1..3=匹配帧头中, 4=收帧内数据 */
static uint8_t radar_frame_len = 0;

typedef struct
{
    int32_t  x_mm;
    int32_t  y_mm;
    int32_t  speed_cms;
    uint16_t dist_res_mm;
    uint8_t  valid;
} RadarTarget;

/* 吃进一个字节；解析出完整一帧时 *frame_ready=1 并返回 1 */
static uint8_t LD2450_FeedByte(uint8_t c, uint8_t *frame_ready)
{
    static const uint8_t header[4] = {0xAA, 0xFF, 0x03, 0x00};

    *frame_ready = 0;

    if (radar_hdr_idx == 0)
    {
        if (c == 0xAA) { radar_frame[0] = c; radar_hdr_idx = 1; }
        return 0;
    }

    if (radar_hdr_idx < 4)
    {
        if (c == header[radar_hdr_idx])
        {
            radar_frame[radar_hdr_idx] = c;
            radar_hdr_idx++;
            if (radar_hdr_idx == 4) radar_frame_len = 4;
        }
        else
        {
            radar_hdr_idx = 0;               /* 帧头不匹配，重新找 */
            if (c == 0xAA) { radar_frame[0] = c; radar_hdr_idx = 1; }
        }
        return 0;
    }

    radar_frame[radar_frame_len++] = c;
    if (radar_frame_len >= RADAR_FRAME_LEN)
    {
        radar_frame_len = 0;
        radar_hdr_idx   = 0;
        if (radar_frame[28] == 0x55 && radar_frame[29] == 0xCC)
        {
            *frame_ready = 1;
            return 1;
        }
    }
    return 0;
}

/* 最高位 1=正，0=负，其余 15 位是绝对值 */
static int32_t LD2450_DecodeSignMag(uint16_t raw)
{
    int32_t mag = (int32_t)(raw & 0x7FFF);
    if (raw & 0x8000) return mag;
    return -mag;
}

static void LD2450_ParseFrame(const uint8_t *f, RadarTarget t[3])
{
    uint8_t i, k;
    for (i = 0; i < 3; i++)
    {
        const uint8_t *p = f + 4 + i * 8;
        uint8_t nonzero = 0;

        for (k = 0; k < 8; k++)
        {
            if (p[k] != 0) { nonzero = 1; break; }
        }

        t[i].valid       = 0;
        t[i].x_mm        = 0;
        t[i].y_mm        = 0;
        t[i].speed_cms   = 0;
        t[i].dist_res_mm = 0;

        if (nonzero)                         /* 8 字节全 0 = 该目标不存在 */
        {
            uint16_t rx = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
            uint16_t ry = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
            uint16_t rv = (uint16_t)p[4] | ((uint16_t)p[5] << 8);
            uint16_t rd = (uint16_t)p[6] | ((uint16_t)p[7] << 8);

            t[i].x_mm        = LD2450_DecodeSignMag(rx);
            t[i].y_mm        = LD2450_DecodeSignMag(ry);
            t[i].speed_cms   = LD2450_DecodeSignMag(rv);
            t[i].dist_res_mm = rd;
            t[i].valid       = 1;
        }
    }
}

/* 整数开方（算 距离 = sqrt(x^2+y^2)，单位 mm） */
static uint32_t isqrt_u32(uint32_t n)
{
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;
    while (bit > n) bit >>= 2;
    while (bit != 0)
    {
        if (n >= res + bit)
        {
            n -= res + bit;
            res = (res >> 1) + bit;
        }
        else
        {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

static void PrintTarget(uint8_t idx, const RadarTarget *t)
{
    uint32_t d;
    if (!t->valid) return;
    d = isqrt_u32((uint32_t)(t->x_mm * t->x_mm + t->y_mm * t->y_mm));
    printf(" T%u(x=%ld,y=%ld,d=%lumm,v=%ld)", (unsigned)idx,
           (long)t->x_mm, (long)t->y_mm,
           (unsigned long)d, (long)t->speed_cms);
}

#if LD2450_LOOPBACK_TEST
static const uint8_t selftest_frame[30] =
{
    0xAA, 0xFF, 0x03, 0x00,                 /* 帧头 */
    0x0E, 0x03, 0xB1, 0x86, 0x10, 0x00, 0x40, 0x01,  /* 目标1：x=-782, y=1713, v=-16, 分辨率=320 */
    0, 0, 0, 0, 0, 0, 0, 0,                 /* 目标2 无 */
    0, 0, 0, 0, 0, 0, 0, 0,                 /* 目标3 无 */
    0x55, 0xCC                              /* 帧尾 */
};

static void USART1_SendBuf(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
        USART_SendData(USART1, buf[i]);
    }
    while (USART_GetFlagStatus(USART1, USART_FLAG_TC) == RESET);
}
#endif

/* ================= main ================= */
int main(void)
{
    RadarTarget tgt[3], last[3];
    uint8_t  have_last = 0;
    uint32_t frames_total = 0;
    uint32_t frames_sec   = 0;
    uint32_t silent_cnt   = 0;
    uint64_t t_last_report;
#if LD2450_LOOPBACK_TEST
    uint64_t t_last_tx = 0;
#endif
    int c;

    Delay_Init();
    USART3_Init();
    USART1_Init();

    printf("\r\n====================================\r\n");
    printf("BusStopMonitor step8: LD2450 check\r\n");
#if LD2450_LOOPBACK_TEST
    printf("MODE = LOOPBACK SELFTEST (short PA9-PA10, no radar)\r\n");
#else
    printf("MODE = radar  USART1 256000 8N1  PA9=TX PA10=RX\r\n");
#endif
    printf("Debug: USART3 PB10/PB11 115200\r\n");
    printf("Power: unplug BC260Y; use CH340 5V + bottom GND\r\n");
    printf("====================================\r\n");

    t_last_report = GetTick();

    while (1)
    {
#if LD2450_LOOPBACK_TEST
        {
            uint64_t tx_now = GetTick();
            if (tx_now - t_last_tx >= 100)
            {
                t_last_tx = tx_now;
                USART1_SendBuf(selftest_frame, 30);
            }
        }
#endif

        /* 收字节 -> 拼帧 */
        while ((c = radar_pop()) >= 0)
        {
            uint8_t ready = 0;
            LD2450_FeedByte((uint8_t)c, &ready);
            if (ready)
            {
                LD2450_ParseFrame(radar_frame, tgt);
                memcpy(last, tgt, sizeof(last));
                have_last = 1;
                frames_total++;
                frames_sec++;
            }
        }

        {
            uint64_t now = GetTick();
            if (now - t_last_report >= 1000)
            {
                t_last_report = now;

                if (frames_sec > 0 && have_last)
                {
                    uint8_t i, n = 0;
                    for (i = 0; i < 3; i++)
                    {
                        if (last[i].valid) n++;
                    }
                    printf("[%lus] rate=%lu/s total=%lu | N=%u",
                           (unsigned long)(now / 1000),
                           (unsigned long)frames_sec,
                           (unsigned long)frames_total,
                           (unsigned)n);
                    for (i = 0; i < 3; i++) PrintTarget((uint8_t)(i + 1), &last[i]);
                    printf("\r\n");
                    silent_cnt = 0;
                }
                else
                {
                    silent_cnt++;
                    if (silent_cnt == 1 || (silent_cnt % 3) == 0)
                    {
                        printf("[%lus] no frame | rx=%lu B | check 5V/GND/RX/TX & 256000 8N1\r\n",
                               (unsigned long)(now / 1000),
                               (unsigned long)radar_rx_bytes);
                    }
                }
                frames_sec = 0;
            }
        }

        Delay(1);
    }
}
