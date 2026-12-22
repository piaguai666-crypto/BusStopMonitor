#include "stm32f10x.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>

/* ============ 参数：OneNET 三元组 ============ */
#define PRODUCT_ID   "7RHxUfMWFA"
#define DEVICE_NAME  "busstop001"
#define TOKEN        "version=2018-10-31&res=products%2F7RHxUfMWFA%2Fdevices%2Fbusstop001&et=2112765194&method=sha1&sign=Pw%2F2MJEfJ%2FwiFdP%2BXCByZwUmBC0%3D"
#define PUB_TOPIC    "$sys/" PRODUCT_ID "/" DEVICE_NAME "/thing/property/post"

/* ============ 尚未接入的传感器：先用标称值占位 ============ */
/* 温湿度：DHT11（PA6 单总线）  粉尘：预留 GP2Y1010(A4/PA5) */
/* 字符串下发，避免 MicroLIB 的 printf/sprintf 不支持 %f 的问题 */
#define DUST_STR   "35.0"     /* μg/m3 粉尘占位（GP2Y1010 未接） */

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

/* ================= USART2: BC260Y (9600) ================= */
#define RX_BUF_SIZE 800
static volatile char     rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_len = 0;

static void USART2_Init(void)
{
    GPIO_InitTypeDef  GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef  NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_3;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate            = 9600;
    USART_InitStructure.USART_WordLength          = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits            = USART_StopBits_1;
    USART_InitStructure.USART_Parity              = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    NVIC_InitStructure.NVIC_IRQChannel                   = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority        = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART2, ENABLE);
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        char c = (char)USART_ReceiveData(USART2);
        if (rx_len < RX_BUF_SIZE - 2) rx_buf[rx_len++] = c;
    }
}

static void USART2_SendString(const char *s)
{
    while (*s)
    {
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
        USART_SendData(USART2, (uint8_t)*s++);
    }
}

/* 等 expect 出现，成功返回 1 */
static uint8_t USART2_WaitFor(const char *expect, uint32_t timeout_ms)
{
    uint32_t t = 0;
    while (t < timeout_ms)
    {
        if (rx_len)
        {
            rx_buf[rx_len] = 0;
            if (strstr((char *)rx_buf, expect)) return 1;
        }
        Delay(10);
        t += 10;
    }
    return 0;
}

/* 发一条 AT 指令并等待应答 */
static uint8_t AT_Cmd(const char *cmd, const char *expect, uint32_t timeout_ms)
{
    rx_len = 0;
    USART2_SendString(cmd);
    USART2_SendString("\r\n");
    return USART2_WaitFor(expect, timeout_ms);
}

/* ================= ADC1: PA0 light, PA1 sound ================= */
static void ADC1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    ADC_InitTypeDef  ADC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    GPIO_InitStructure.GPIO_Pin  = GPIO_Pin_0 | GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_DeInit(ADC1);
    ADC_InitStructure.ADC_Mode               = ADC_Mode_Independent;
    ADC_InitStructure.ADC_ScanConvMode       = DISABLE;
    ADC_InitStructure.ADC_ContinuousConvMode = DISABLE;
    ADC_InitStructure.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    ADC_InitStructure.ADC_DataAlign          = ADC_DataAlign_Right;
    ADC_InitStructure.ADC_NbrOfChannel       = 1;
    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1));
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1));
}

static uint16_t ADC_Read(uint8_t channel)
{
    ADC_RegularChannelConfig(ADC1, channel, 1, ADC_SampleTime_55Cycles5);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
    while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET);
    return ADC_GetConversionValue(ADC1);
}

/* ================= DHT11: PA6 单总线 ================= */
#define DHT11_PORT   GPIOA
#define DHT11_PIN    GPIO_Pin_6

/* 用 DWT 周期计数器做微秒延时（72MHz -> 1us = 72 个周期） */
static void DHT11_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < ticks) { }
}

static void DHT11_SetMode(GPIOMode_TypeDef mode)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    GPIO_InitStructure.GPIO_Pin   = DHT11_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode  = mode;
    GPIO_Init(DHT11_PORT, &GPIO_InitStructure);
}

static void DHT11_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    DHT11_SetMode(GPIO_Mode_Out_PP);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);       /* 空闲总线为高 */
}

/* 等引脚变成 level：超时(us)返回 0 */
static uint8_t DHT11_WaitLevel(uint8_t level, uint32_t timeout_us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = timeout_us * (SystemCoreClock / 1000000);
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) != level)
    {
        if ((DWT->CYCCNT - start) > ticks) return 0;
    }
    return 1;
}

/* 测一个高电平持续的微秒数，超时返回 0xFFFF */
static uint16_t DHT11_HighWidth(void)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t us_per_tick = SystemCoreClock / 1000000;
    while (GPIO_ReadInputDataBit(DHT11_PORT, DHT11_PIN) != 0)
    {
        if ((DWT->CYCCNT - start) > 300 * us_per_tick) return 0xFFFF;
    }
    return (uint16_t)((DWT->CYCCNT - start) / us_per_tick);
}

/* 读一次温湿度，成功返回 1；humi/temp 均为 整数.小数 */
static uint8_t DHT11_Read(uint8_t *humi_i, uint8_t *humi_d,
                          uint8_t *temp_i, uint8_t *temp_d)
{
    uint8_t  buf[5], i, j, byte = 0;
    uint16_t w;

    /* 起始信号：拉低 20ms，再拉高 30us 后释放总线 */
    DHT11_SetMode(GPIO_Mode_Out_PP);
    GPIO_ResetBits(DHT11_PORT, DHT11_PIN);
    Delay(20);
    GPIO_SetBits(DHT11_PORT, DHT11_PIN);
    DHT11_DelayUs(30);

    DHT11_SetMode(GPIO_Mode_IPU);              /* 切回输入，等 DHT11 应答 */

    if (!DHT11_WaitLevel(0, 200)) return 0;    /* 80us 低电平应答 */
    if (!DHT11_WaitLevel(1, 200)) return 0;    /* 80us 低结束 */
    if (!DHT11_WaitLevel(0, 200)) return 0;    /* 80us 高结束，开始数据位 */

    for (i = 0; i < 5; i++)
    {
        byte = 0;
        for (j = 0; j < 8; j++)
        {
            if (!DHT11_WaitLevel(1, 200)) return 0;   /* 50us 低电平结束 */
            w = DHT11_HighWidth();
            byte <<= 1;
            if (w > 45) byte |= 1;         /* 高 26~28us=0，70us=1 */
        }
        buf[i] = byte;
    }

    if ((uint8_t)(buf[0] + buf[1] + buf[2] + buf[3]) != buf[4]) return 0; /* 校验 */

    *humi_i = buf[0];
    *humi_d = buf[1];
    *temp_i = buf[2];
    *temp_d = buf[3];
    return 1;
}

/* ================= main ================= */
int main(void)
{
    uint16_t light_adc, s, smin, smax;
    int32_t  lux, noise_db, pp, people, congestion;
    char     json[320];
    char     temp_str[10], humi_str[10];
    uint16_t len;
    uint8_t  ok;
    uint8_t  dht_ok, t_int = 25, t_dec = 0, h_int = 60, h_dec = 0;
    int      i;

    Delay_Init();
    USART3_Init();
    ADC1_Init();
    USART2_Init();
    DHT11_Init();

    printf("\r\n====================================\r\n");
    printf("BusStopMonitor step7: DHT11 + 7 properties upload\r\n");
    printf("====================================\r\n");

    printf("wait BC260Y boot 4s ...\r\n");
    Delay(4000);

    /* 1. 基础自检 */
    ok = 0;
    for (i = 0; i < 5 && !ok; i++) { ok = AT_Cmd("AT", "OK", 1000); }
    printf("[1] AT      : %s\r\n", ok ? "OK" : "FAIL");

    AT_Cmd("AT+QSCLK=0", "OK", 2000);        /* 关休眠 */
    Delay(300);

    /* 2. MQTT 版本 + 打开连接 */
    ok = AT_Cmd("AT+QMTCFG=\"version\",0,1", "OK", 2000);
    printf("[2] QMTCFG  : %s\r\n", ok ? "OK" : "FAIL");

    AT_Cmd("AT+QMTCLOSE=0", "OK", 2000);     /* 清掉可能残留的连接，ERROR 正常 */
    Delay(300);

    ok = AT_Cmd("AT+QMTOPEN=0,\"mqtts.heclouds.com\",1883", "+QMTOPEN: 0,0", 15000);
    printf("[3] QMTOPEN : %s\r\n", ok ? "OK" : "FAIL");

    /* 3. 连接 OneNET */
    ok = AT_Cmd("AT+QMTCONN=0,\"" DEVICE_NAME "\",\"" PRODUCT_ID "\",\"" TOKEN "\"",
                "+QMTCONN: 0,0,0", 15000);
    printf("[4] QMTCONN : %s\r\n", ok ? "OK" : "FAIL");

    if (!ok)
    {
        printf("MQTT connect failed, rx dump:\r\n");
        if (rx_len) { rx_buf[rx_len] = 0; printf("%s\r\n", (char *)rx_buf); }
        printf("stop here. check SIM / token.\r\n");
        while (1) { }
    }

    printf("MQTT ready, start upload every 10s\r\n");

    /* 4. 循环采集 + 上报 */
    while (1)
    {
        /* 光照 */
        light_adc = ADC_Read(ADC_Channel_0);
        lux = ((int32_t)(4095 - light_adc) * 1000) / 4095;   /* 0~1000 lux */

        /* 声音：取 100 次的峰峰值 */
        smin = 4095; smax = 0;
        for (i = 0; i < 100; i++)
        {
            s = ADC_Read(ADC_Channel_1);
            if (s < smin) smin = s;
            if (s > smax) smax = s;
            Delay(1);
        }
        pp = (int32_t)smax - (int32_t)smin;
        noise_db = 30 + pp / 50;                             /* 约 30~100 dB */
        if (noise_db > 100) noise_db = 100;
        if (noise_db < 0)   noise_db = 0;

        /* ---------- 拥挤度判别：按环境噪声峰峰值分级 ---------- */
        /* 实测(2026-12-22)：安静 pp≈110~140；拍手 pp≈530~920 */
        if (pp < 400)
        {
            people     = 1;      /* 安静：基本没人候车 */
            congestion = 0;      /* 0 = 空闲 */
        }
        else if (pp < 800)
        {
            people     = 3;
            congestion = 1;      /* 1 = 适中 */
        }
        else
        {
            people     = 6;
            congestion = 2;      /* 2 = 拥挤 */
        }

        /* ---------- 温湿度：DHT11 (PA6) ---------- */
        dht_ok = DHT11_Read(&h_int, &h_dec, &t_int, &t_dec);
        if (!dht_ok)
        {
            /* 读失败保留上一次的值（上电初值为 25.0 / 60.0） */
        }
        sprintf(temp_str, "%u.%u", (unsigned)t_int, (unsigned)t_dec);
        sprintf(humi_str, "%u.%u", (unsigned)h_int, (unsigned)h_dec);

        printf("light_adc=%u lux=%ld | pp=%ld noise=%ld dB | people=%ld cong=%ld | dht=%u.%uC %u.%u%% %s\r\n",
               (unsigned)light_adc, (long)lux, (long)pp, (long)noise_db,
               (long)people, (long)congestion,
               (unsigned)t_int, (unsigned)t_dec, (unsigned)h_int, (unsigned)h_dec,
               dht_ok ? "OK" : "FAIL");

        /* ---------- 拼 JSON：7 个属性一次上报 ---------- */
        sprintf(json,
                "{\"id\":\"1\",\"version\":\"1.0\",\"params\":{"
                "\"temperature\":{\"value\":%s},"
                "\"humidity\":{\"value\":%s},"
                "\"dust\":{\"value\":" DUST_STR "},"
                "\"noise\":{\"value\":%ld},"
                "\"light\":{\"value\":%ld},"
                "\"people\":{\"value\":%ld},"
                "\"congestion\":{\"value\":%ld}}}",
                temp_str, humi_str,
                (long)noise_db, (long)lux,
                (long)people, (long)congestion);
        len = (uint16_t)strlen(json);

        /* 发 QMTPUB 头 */
        rx_len = 0;
        {
            char cmd[160];
            sprintf(cmd, "AT+QMTPUB=0,0,0,0,\"" PUB_TOPIC "\",%u", (unsigned)len);
            USART2_SendString(cmd);
            USART2_SendString("\r\n");
        }

        if (USART2_WaitFor(">", 5000))
        {
            USART2_SendString(json);                 /* 固定长度发送，不加 \r\n */
            if (USART2_WaitFor("+QMTPUB: 0,0,0", 10000))
            {
                printf("  >> upload OK\r\n");
            }
            else
            {
                printf("  >> upload no ack\r\n");
            }
        }
        else
        {
            printf("  >> no '>' prompt\r\n");
        }

        Delay(10000);
    }
}
