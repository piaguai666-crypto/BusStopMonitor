#include "stm32f10x.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>

/* ============ 参数：OneNET 三元组 ============ */
#define PRODUCT_ID   "7RHxUfMWFA"
#define DEVICE_NAME  "busstop001"
#define TOKEN        "version=2018-10-31&res=products%2F7RHxUfMWFA%2Fdevices%2Fbusstop001&et=2112765194&method=sha1&sign=Pw%2F2MJEfJ%2FwiFdP%2BXCByZwUmBC0%3D"
#define PUB_TOPIC    "$sys/" PRODUCT_ID "/" DEVICE_NAME "/thing/property/post"

/* ============ 暂未接入的传感器：先用标称值占位 ============ */
/* 温度/湿度：预留 DHT11 单总线接口  粉尘：预留 GP2Y1010(A4/PA5) */
/* 这里用字符串下发，避免 MicroLIB 的 printf/sprintf 不支持 %f 的问题 */
#define TEMP_STR   "25.0"     /* ℃   */
#define HUMI_STR   "60.0"     /* %RH  */
#define DUST_STR   "35.0"     /* μg/m3 */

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

/* ================= main ================= */
int main(void)
{
    uint16_t light_adc, s, smin, smax;
    int32_t  lux, noise_db, pp, people, congestion;
    char     json[320];
    uint16_t len;
    uint8_t  ok;
    int      i;

    Delay_Init();
    USART3_Init();
    ADC1_Init();
    USART2_Init();

    printf("\r\n====================================\r\n");
    printf("BusStopMonitor step6: upload 7 properties\r\n");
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

        printf("light_adc=%u lux=%ld | pp=%ld noise=%ld dB | people=%ld cong=%ld\r\n",
               (unsigned)light_adc, (long)lux, (long)pp, (long)noise_db,
               (long)people, (long)congestion);

        /* ---------- 拼 JSON：7 个属性一次上报 ---------- */
        sprintf(json,
                "{\"id\":\"1\",\"version\":\"1.0\",\"params\":{"
                "\"temperature\":{\"value\":" TEMP_STR "},"
                "\"humidity\":{\"value\":" HUMI_STR "},"
                "\"dust\":{\"value\":" DUST_STR "},"
                "\"noise\":{\"value\":%ld},"
                "\"light\":{\"value\":%ld},"
                "\"people\":{\"value\":%ld},"
                "\"congestion\":{\"value\":%ld}}}",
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
