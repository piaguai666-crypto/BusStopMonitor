#include "stm32f10x.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>

/* ============================================================
 * BusStopMonitor step9: 1.3 寸 OLED (SH1106 128x64, 4 针 IIC) 显示自检
 *
 *   USART3 (PB10/PB11, 115200): 调试打印，CH340 -> XCOM
 *   OLED: VCC -> 底排 3.3（临时拔掉光敏借用）
 *         GND -> 顶排 ② GND（临时拔掉光敏借用）
 *         SCL -> PB6
 *         SDA -> PB7
 *
 *   软件 I2C（PB6/PB7 开漏 + 模块自带的上拉），自动探测地址 0x78 / 0x7A。
 *   上电后 OLED 显示 BusStop Monitor / OLED SH1106 OK / 接线 / 运行秒数。
 *   说明：本固件只做 OLED 显示自检，不连 BC260Y、不读 ADC/DHT11。
 * ============================================================ */
#define OLED_PORT      GPIOB
#define OLED_SCL_PIN   GPIO_Pin_6
#define OLED_SDA_PIN   GPIO_Pin_7

#define SCL_H()        GPIO_SetBits(OLED_PORT, OLED_SCL_PIN)
#define SCL_L()        GPIO_ResetBits(OLED_PORT, OLED_SCL_PIN)
#define SDA_H()        GPIO_SetBits(OLED_PORT, OLED_SDA_PIN)
#define SDA_L()        GPIO_ResetBits(OLED_PORT, OLED_SDA_PIN)
#define SDA_READ()     GPIO_ReadInputDataBit(OLED_PORT, OLED_SDA_PIN)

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

/* ================= 软件 I2C（PB6=SCL, PB7=SDA） ================= */
/* DWT 周期计数器做微秒延时（72MHz -> 1us = 72 个周期） */
static void I2C_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000);
    while ((DWT->CYCCNT - start) < ticks) { }
}

static void I2C_Delay(void)
{
    I2C_DelayUs(2);          /* 2us 半周期 -> SCL 约 125kHz */
}

static void I2C_Start(void)
{
    SDA_H(); SCL_H(); I2C_Delay();
    SDA_L();          I2C_Delay();
    SCL_L();          I2C_Delay();
}

static void I2C_Stop(void)
{
    SDA_L();          I2C_Delay();
    SCL_H();          I2C_Delay();
    SDA_H();          I2C_Delay();
}

/* 发一个字节，返回 1=收到 ACK，0=无 ACK */
static uint8_t I2C_WriteByte(uint8_t b)
{
    uint8_t i, ack;
    for (i = 0; i < 8; i++)
    {
        if (b & 0x80) SDA_H(); else SDA_L();
        b <<= 1;
        I2C_Delay();
        SCL_H(); I2C_Delay();
        SCL_L(); I2C_Delay();
    }
    SDA_H(); I2C_Delay();            /* 释放 SDA，等从机拉低 ACK */
    SCL_H(); I2C_Delay();
    ack = (SDA_READ() == Bit_RESET) ? 1 : 0;
    SCL_L(); I2C_Delay();
    return ack;
}

/* ================= SH1106 驱动 ================= */
static uint8_t oled_addr = 0;        /* 0x78 或 0x7A */
static uint8_t oled_buf[8][128];     /* 8 页 x 128 列，每列 1 字节（bit0 在上） */

/* 6x8 点阵字模：ASCII 0x20 ~ 0x7E（Terminal 6px，bit0=最上面一行） */
static const uint8_t font6x8[95][6] =
{
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x20 ' ' */
    { 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00 }, /* 0x21 '!' */
    { 0x04, 0x04, 0x00, 0x00, 0x00, 0x00 }, /* 0x22 '"' */
    { 0x38, 0x1C, 0x3C, 0x00, 0x00, 0x00 }, /* 0x23 '#' */
    { 0x24, 0x7E, 0x34, 0x00, 0x00, 0x00 }, /* 0x24 '$' */
    { 0x0C, 0x2C, 0x1C, 0x34, 0x30, 0x00 }, /* 0x25 '%' */
    { 0x30, 0x2C, 0x34, 0x30, 0x00, 0x00 }, /* 0x26 '&' */
    { 0x04, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x27 ''' */
    { 0x38, 0x44, 0x00, 0x00, 0x00, 0x00 }, /* 0x28 '(' */
    { 0x44, 0x38, 0x00, 0x00, 0x00, 0x00 }, /* 0x29 ')' */
    { 0x04, 0x04, 0x00, 0x00, 0x00, 0x00 }, /* 0x2A '*' */
    { 0x08, 0x1C, 0x08, 0x00, 0x00, 0x00 }, /* 0x2B '+' */
    { 0x00, 0x60, 0x00, 0x00, 0x00, 0x00 }, /* 0x2C ',' */
    { 0x10, 0x10, 0x00, 0x00, 0x00, 0x00 }, /* 0x2D '-' */
    { 0x00, 0x20, 0x00, 0x00, 0x00, 0x00 }, /* 0x2E '.' */
    { 0x38, 0x04, 0x00, 0x00, 0x00, 0x00 }, /* 0x2F '/' */
    { 0x3C, 0x24, 0x3C, 0x00, 0x00, 0x00 }, /* 0x30 '0' */
    { 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00 }, /* 0x31 '1' */
    { 0x24, 0x34, 0x2C, 0x00, 0x00, 0x00 }, /* 0x32 '2' */
    { 0x24, 0x2C, 0x3C, 0x00, 0x00, 0x00 }, /* 0x33 '3' */
    { 0x10, 0x1C, 0x30, 0x00, 0x00, 0x00 }, /* 0x34 '4' */
    { 0x2C, 0x2C, 0x3C, 0x00, 0x00, 0x00 }, /* 0x35 '5' */
    { 0x3C, 0x2C, 0x3C, 0x00, 0x00, 0x00 }, /* 0x36 '6' */
    { 0x04, 0x34, 0x0C, 0x00, 0x00, 0x00 }, /* 0x37 '7' */
    { 0x34, 0x2C, 0x3C, 0x00, 0x00, 0x00 }, /* 0x38 '8' */
    { 0x2C, 0x34, 0x3C, 0x00, 0x00, 0x00 }, /* 0x39 '9' */
    { 0x00, 0x20, 0x00, 0x00, 0x00, 0x00 }, /* 0x3A ':' */
    { 0x00, 0x60, 0x00, 0x00, 0x00, 0x00 }, /* 0x3B ';' */
    { 0x08, 0x18, 0x14, 0x00, 0x00, 0x00 }, /* 0x3C '<' */
    { 0x18, 0x18, 0x18, 0x00, 0x00, 0x00 }, /* 0x3D '=' */
    { 0x14, 0x18, 0x08, 0x00, 0x00, 0x00 }, /* 0x3E '>' */
    { 0x04, 0x34, 0x0C, 0x00, 0x00, 0x00 }, /* 0x3F '?' */
    { 0x38, 0x74, 0x6C, 0x74, 0x6C, 0x18 }, /* 0x40 '@' */
    { 0x20, 0x1C, 0x1C, 0x20, 0x00, 0x00 }, /* 0x41 'A' */
    { 0x3C, 0x2C, 0x2C, 0x14, 0x00, 0x00 }, /* 0x42 'B' */
    { 0x1C, 0x24, 0x24, 0x24, 0x00, 0x00 }, /* 0x43 'C' */
    { 0x3C, 0x24, 0x24, 0x1C, 0x00, 0x00 }, /* 0x44 'D' */
    { 0x3C, 0x2C, 0x2C, 0x24, 0x00, 0x00 }, /* 0x45 'E' */
    { 0x3C, 0x0C, 0x0C, 0x00, 0x00, 0x00 }, /* 0x46 'F' */
    { 0x1C, 0x24, 0x24, 0x34, 0x00, 0x00 }, /* 0x47 'G' */
    { 0x3C, 0x08, 0x08, 0x3C, 0x00, 0x00 }, /* 0x48 'H' */
    { 0x00, 0x3C, 0x00, 0x00, 0x00, 0x00 }, /* 0x49 'I' */
    { 0x20, 0x20, 0x1C, 0x00, 0x00, 0x00 }, /* 0x4A 'J' */
    { 0x3C, 0x08, 0x14, 0x24, 0x00, 0x00 }, /* 0x4B 'K' */
    { 0x3C, 0x20, 0x20, 0x00, 0x00, 0x00 }, /* 0x4C 'L' */
    { 0x3C, 0x1C, 0x30, 0x0C, 0x3C, 0x00 }, /* 0x4D 'M' */
    { 0x3C, 0x0C, 0x10, 0x3C, 0x00, 0x00 }, /* 0x4E 'N' */
    { 0x1C, 0x24, 0x24, 0x3C, 0x00, 0x00 }, /* 0x4F 'O' */
    { 0x3C, 0x14, 0x14, 0x0C, 0x00, 0x00 }, /* 0x50 'P' */
    { 0x1C, 0x24, 0x24, 0x3C, 0x00, 0x00 }, /* 0x51 'Q' */
    { 0x3C, 0x0C, 0x0C, 0x3C, 0x00, 0x00 }, /* 0x52 'R' */
    { 0x24, 0x2C, 0x2C, 0x34, 0x00, 0x00 }, /* 0x53 'S' */
    { 0x04, 0x3C, 0x04, 0x04, 0x00, 0x00 }, /* 0x54 'T' */
    { 0x1C, 0x20, 0x20, 0x3C, 0x00, 0x00 }, /* 0x55 'U' */
    { 0x04, 0x38, 0x18, 0x04, 0x00, 0x00 }, /* 0x56 'V' */
    { 0x0C, 0x30, 0x0C, 0x18, 0x38, 0x04 }, /* 0x57 'W' */
    { 0x24, 0x1C, 0x14, 0x24, 0x00, 0x00 }, /* 0x58 'X' */
    { 0x04, 0x38, 0x08, 0x04, 0x00, 0x00 }, /* 0x59 'Y' */
    { 0x24, 0x34, 0x2C, 0x20, 0x00, 0x00 }, /* 0x5A 'Z' */
    { 0x7C, 0x44, 0x00, 0x00, 0x00, 0x00 }, /* 0x5B '[' */
    { 0x0C, 0x30, 0x00, 0x00, 0x00, 0x00 }, /* 0x5C '\' */
    { 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x5D ']' */
    { 0x08, 0x04, 0x08, 0x00, 0x00, 0x00 }, /* 0x5E '^' */
    { 0x40, 0x40, 0x40, 0x00, 0x00, 0x00 }, /* 0x5F '_' */
    { 0x02, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x60 '`' */
    { 0x28, 0x38, 0x38, 0x00, 0x00, 0x00 }, /* 0x61 'a' */
    { 0x3C, 0x28, 0x38, 0x00, 0x00, 0x00 }, /* 0x62 'b' */
    { 0x38, 0x28, 0x28, 0x00, 0x00, 0x00 }, /* 0x63 'c' */
    { 0x38, 0x28, 0x3C, 0x00, 0x00, 0x00 }, /* 0x64 'd' */
    { 0x38, 0x38, 0x38, 0x00, 0x00, 0x00 }, /* 0x65 'e' */
    { 0x3C, 0x04, 0x00, 0x00, 0x00, 0x00 }, /* 0x66 'f' */
    { 0x78, 0x68, 0x78, 0x00, 0x00, 0x00 }, /* 0x67 'g' */
    { 0x3C, 0x08, 0x38, 0x00, 0x00, 0x00 }, /* 0x68 'h' */
    { 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x69 'i' */
    { 0x7C, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x6A 'j' */
    { 0x3C, 0x18, 0x28, 0x00, 0x00, 0x00 }, /* 0x6B 'k' */
    { 0x3C, 0x00, 0x00, 0x00, 0x00, 0x00 }, /* 0x6C 'l' */
    { 0x38, 0x08, 0x38, 0x08, 0x38, 0x00 }, /* 0x6D 'm' */
    { 0x38, 0x08, 0x38, 0x00, 0x00, 0x00 }, /* 0x6E 'n' */
    { 0x38, 0x28, 0x38, 0x00, 0x00, 0x00 }, /* 0x6F 'o' */
    { 0x78, 0x28, 0x38, 0x00, 0x00, 0x00 }, /* 0x70 'p' */
    { 0x38, 0x28, 0x78, 0x00, 0x00, 0x00 }, /* 0x71 'q' */
    { 0x38, 0x08, 0x00, 0x00, 0x00, 0x00 }, /* 0x72 'r' */
    { 0x28, 0x38, 0x38, 0x00, 0x00, 0x00 }, /* 0x73 's' */
    { 0x3C, 0x28, 0x00, 0x00, 0x00, 0x00 }, /* 0x74 't' */
    { 0x38, 0x20, 0x38, 0x00, 0x00, 0x00 }, /* 0x75 'u' */
    { 0x18, 0x20, 0x18, 0x00, 0x00, 0x00 }, /* 0x76 'v' */
    { 0x08, 0x30, 0x18, 0x38, 0x00, 0x00 }, /* 0x77 'w' */
    { 0x28, 0x10, 0x28, 0x00, 0x00, 0x00 }, /* 0x78 'x' */
    { 0x58, 0x60, 0x18, 0x00, 0x00, 0x00 }, /* 0x79 'y' */
    { 0x28, 0x38, 0x28, 0x00, 0x00, 0x00 }, /* 0x7A 'z' */
    { 0x10, 0x6C, 0x00, 0x00, 0x00, 0x00 }, /* 0x7B '{' */
    { 0x00, 0x7C, 0x00, 0x00, 0x00, 0x00 }, /* 0x7C '|' */
    { 0x6C, 0x10, 0x00, 0x00, 0x00, 0x00 }, /* 0x7D '}' */
    { 0x04, 0x04, 0x04, 0x00, 0x00, 0x00 }, /* 0x7E '~' */
};

static void OLED_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 先输出高电平再设为开漏，空闲时 SCL/SDA 都是高（模块上有上拉） */
    GPIO_SetBits(OLED_PORT, OLED_SCL_PIN | OLED_SDA_PIN);
    GPIO_InitStructure.GPIO_Pin   = OLED_SCL_PIN | OLED_SDA_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(OLED_PORT, &GPIO_InitStructure);

    /* 开启 DWT 周期计数器做微秒延时（和 DHT11 一样） */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint8_t OLED_Probe(uint8_t addr)
{
    uint8_t ack;
    I2C_Start();
    ack = I2C_WriteByte(addr);
    I2C_Stop();
    return ack;
}

static void OLED_WriteCmds(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    I2C_Start();
    if (I2C_WriteByte(oled_addr))
    {
        I2C_WriteByte(0x00);
        for (i = 0; i < len; i++) I2C_WriteByte(buf[i]);
    }
    I2C_Stop();
}

static void OLED_WriteData(const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    I2C_Start();
    if (I2C_WriteByte(oled_addr))
    {
        I2C_WriteByte(0x40);
        for (i = 0; i < len; i++) I2C_WriteByte(buf[i]);
    }
    I2C_Stop();
}

static void OLED_Clear(void)
{
    memset(oled_buf, 0, sizeof(oled_buf));
}

/* 把 oled_buf 8 页数据刷到屏幕上（SH1106 列偏移 2） */
static void OLED_Refresh(void)
{
    uint8_t page, cmds[3];
    for (page = 0; page < 8; page++)
    {
        cmds[0] = (uint8_t)(0xB0 | page);   /* 页地址 */
        cmds[1] = 0x02;                     /* 列低 4 位：2 */
        cmds[2] = 0x10;                     /* 列高 4 位：0 */
        OLED_WriteCmds(cmds, 3);
        OLED_WriteData(oled_buf[page], 128);
    }
}

/* 在 page(0~7)、col(像素列 0~127) 写一个字符串，6x8 字体 */
static void OLED_ShowString(uint8_t page, uint8_t col, const char *s)
{
    uint8_t i, c;
    if (page >= 8) return;
    for (i = 0; s[i] != '\0'; i++)
    {
        if ((uint16_t)col + 6 > 128) break;
        c = (uint8_t)s[i];
        if (c < 0x20 || c > 0x7E) c = '?';
        memcpy(&oled_buf[page][col], font6x8[c - 0x20], 6);
        col = (uint8_t)(col + 6);
    }
}

static uint8_t OLED_Init(void)
{
    static const uint8_t init_seq[] =
    {
        0xAE,              /* display off */
        0xD5, 0x80,        /* clock divide */
        0xA8, 0x3F,        /* multiplex 1/64 */
        0xD3, 0x00,        /* display offset 0 */
        0x40,              /* start line 0 */
        0xAD, 0x8B,        /* SH1106 internal DC-DC on */
        0x32,              /* pump voltage */
        0xA1,              /* segment remap */
        0xC8,              /* COM scan reverse */
        0xDA, 0x12,        /* COM pins */
        0x81, 0xCF,        /* contrast */
        0xD9, 0x25,        /* pre-charge */
        0xDB, 0x34,        /* VCOM deselect */
        0xA4,              /* resume from RAM */
        0xA6,              /* normal display */
        0xAF               /* display on */
    };

    OLED_GPIO_Init();
    Delay(50);

    oled_addr = 0;
    if (OLED_Probe(0x78)) oled_addr = 0x78;
    else if (OLED_Probe(0x7A)) oled_addr = 0x7A;

    if (oled_addr == 0) return 0;

    OLED_WriteCmds(init_seq, (uint16_t)sizeof(init_seq));
    OLED_Clear();
    OLED_Refresh();
    return oled_addr;
}

/* ================= main ================= */
int main(void)
{
    uint8_t  addr;
    char     line[24];
    uint32_t last_tick;
    uint32_t sec;
    uint64_t now;

    Delay_Init();
    USART3_Init();

    printf("\r\n====================================\r\n");
    printf("BusStopMonitor step9: OLED SH1106 check\r\n");
    printf("SCL=PB6  SDA=PB7  soft I2C\r\n");
    printf("OLED VCC=bottom 3.3, GND=top(2) (borrow from light sensor)\r\n");
    printf("====================================\r\n");

    addr = OLED_Init();
    while (addr == 0)
    {
        printf("OLED no ACK (tried 0x78/0x7A) -> check VCC/GND/SCL/SDA, retry 2s\r\n");
        Delay(2000);
        addr = OLED_Init();
    }
    printf("OLED ACK at 0x%02X, init done\r\n", (unsigned)addr);

    OLED_Clear();
    OLED_ShowString(0, 16, "BusStop Monitor");
    OLED_ShowString(1, 16, "----------------");
    OLED_ShowString(2, 22, "OLED SH1106 OK");
    OLED_ShowString(3, 19, "SCL=PB6 SDA=PB7");
    sprintf(line, "addr: 0x%02X", (unsigned)addr);
    OLED_ShowString(4, 22, line);
    OLED_ShowString(5, 19, "soft I2C 125kHz");
    OLED_ShowString(7, 19, "step9 OLED test");
    OLED_Refresh();
    printf("first frame sent, showing uptime ...\r\n");

    last_tick = (uint32_t)GetTick();
    while (1)
    {
        now = GetTick();
        if ((uint32_t)now - last_tick >= 1000)
        {
            last_tick = (uint32_t)now;
            sec = (uint32_t)(now / 1000);
            OLED_ShowString(6, 16, "                  ");
            sprintf(line, "uptime: %lu s", (unsigned long)sec);
            OLED_ShowString(6, 16, line);
            OLED_Refresh();
            printf("OLED refresh, uptime=%lu s\r\n", (unsigned long)sec);
        }
        Delay(10);
    }
}
