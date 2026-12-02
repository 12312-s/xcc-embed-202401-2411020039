/**
  ******************************************************************************
  * @file    main.c
  * @brief   1103_UART_Mobile_Web - COMBINED submission firmware.
  *
  *          One firmware joins both course labs:
  *            Lab A (base) : 7-byte USART1 time sync, DHT11 at PC13, ILI9341
  *                           LCD, TIM6 software clock, TIM7 7-segment scan,
  *                           PE0/PE1/PE2 = hour/minute/second keys.
  *            Lab B (web)  : USART1 text uplink to a PC HTTP gateway, phone
  *                           browser page, cached samples, time-sync confirm.
  *
  *          STM32F407ZET6, HSE 8MHz -> SYSCLK 168MHz, APB1=42MHz, TIMxCLK=84MHz.
  *          USART1 PA9/PA10 115200 8N1, no flow control.
  *
  *          Interrupt side (minimum work):
  *            USART1 RX    -> 1 byte into RX queue, re-arm RX IT
  *            USART1 TX    -> drain the TX queue (non-blocking line output)
  *            EXTI0/1/2    -> key flags only (PE0=hour, PE1=min, PE2=sec)
  *            EXTI15_10    -> DHT11 pulse-width capture (see dht11.c)
  *            TIM6 1 Hz    -> software clock hh:mm:ss
  *            TIM7 1 kHz   -> refresh one 7-segment digit (see seg.c)
  *
  *          Main loop (all decisions):
  *            drain RX bytes, group into 7-byte packets, validate the WHOLE
  *            packet, commit all 7 fields atomically, answer EVERY byte,
  *            run the non-blocking DHT11 state machine, emit ENV/ERR, refresh
  *            LCD and feed the digit display buffer.
  *
  *          Wire protocol is selected by UART_LEGACY_BINARY_ACK (main.h):
  *            0 (default) : ACK,<n> / TIME,OK / TIME,INVALID / ENV / ERR /
  *                          BOOT,OK   -> use with host/server.py + phone page
  *            1           : one raw cumulative-count byte per received byte,
  *                          no text lines -> base lab T8 = exactly 280 bytes
  *          Both builds keep the same uint8 cumulative counter (255 -> 0).
  *
  *          Time packet: year(0..99 -> 2000..2099), month(1..12), day(1..31
  *          checked against month and leap year), weekday(1..7 = Mon..Sun),
  *          hour(0..23), minute(0..59), second(0..59). No header, no length,
  *          no sequence number, no checksum, no CR/LF appended.
  ******************************************************************************
  */
#include "main.h"
#include "dht11.h"
#include "lcd.h"
#include "seg.h"
#include <stdio.h>
#include <string.h>

/* ---------------- UART queues ----------------------------------------------- */
typedef struct
{
    __IO uint16_t head;                 /* written by RX IRQ                     */
    __IO uint16_t tail;                 /* read by main loop                     */
    __IO uint16_t overflow;             /* queue-full overflow counter           */
    uint8_t buf[UART_RX_QUEUE_SIZE];
} UART_RX_Queue;

typedef struct
{
    uint16_t head;                      /* written by main loop                  */
    uint16_t tail;                      /* written by TX-complete callback       */
    uint8_t buf[UART_TX_QUEUE_SIZE];
} UART_TX_Queue;

static UART_RX_Queue s_rxq;
static UART_TX_Queue s_txq;
static uint8_t  s_rx_byte;              /* single-byte receive staging buffer    */
static uint8_t  s_tx_chunk[UART_TX_CHUNK_SIZE];
static volatile uint8_t s_tx_busy = 0u;

UART_HandleTypeDef huart1;   /* global: referenced from stm32f4xx_it.c */
TIM_HandleTypeDef  htim6;
TIM_HandleTypeDef  htim7;

/* ---------------- seven-byte time state ------------------------------------- */
static uint8_t  s_packet[TIME_PACKET_LEN];
static uint8_t  s_pos   = 0u;            /* 0..6 grouping position                */
static uint8_t  s_ack   = 0u;            /* cumulative ACK counter (uint8 wrap)   */
static uint32_t s_rx_last_tick = 0u;     /* for lost-boundary recovery            */
static uint8_t  s_env_seq = 0u;          /* ENV sequence counter, wraps at 255    */

typedef struct
{
    uint8_t year;                       /* 0..99 -> 2000..2099                   */
    uint8_t mon;                        /* 1..12                                 */
    uint8_t day;                        /* 1..31 (checked against month/leap)    */
    uint8_t week;                       /* 1..7  (Monday..Sunday)                */
    uint8_t hour;                       /* 0..23                                 */
    uint8_t min;                        /* 0..59                                 */
    uint8_t sec;                        /* 0..59                                 */
} TimeState;

static volatile TimeState s_time;

/* Full weekday names are required by T2 (Saturday) and T6 (Wednesday -> Monday).
   Shortening them is allowed, but the whole date row must be cleared first.   */
static const char * const WeekName[7] = {
    "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"
};

/* ---------------- debug counters (watch in debugger) ------------------------- */
volatile uint32_t uart_bytes     = 0u;   /* bytes received                      */
volatile uint32_t uart_frames    = 0u;   /* complete 7-byte groups seen         */
volatile uint32_t uart_accepted  = 0u;   /* legal groups committed              */
volatile uint32_t uart_rejected  = 0u;   /* illegal groups refused              */
volatile uint32_t uart_acks      = 0u;   /* cumulative answers produced         */
volatile uint32_t uart_errors    = 0u;   /* UART peripheral errors              */
volatile uint32_t uart_overflows = 0u;   /* RX queue overflows                  */
volatile uint32_t uart_tx_drops  = 0u;   /* TX queue full (host too slow)       */

/* ---------------- LCD refresh cache ----------------------------------------- */
static uint8_t s_last_hour = 0xFFu, s_last_min = 0xFFu, s_last_sec = 0xFFu;
static uint8_t s_last_date[5] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static char    s_last_temp[40], s_last_humi[40], s_last_stat[40];
static uint8_t s_lcd_init = 0u;

/* ---------------- key edge flags (set in EXTI ISRs) -------------------------- */
extern volatile uint8_t key_flag_hour;   /* PE0 / EXTI0 */
extern volatile uint8_t key_flag_min;    /* PE1 / EXTI1 */
extern volatile uint8_t key_flag_sec;    /* PE2 / EXTI2 */

/* ---------------- prototypes ------------------------------------------------- */
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM7_Init(void);
static void MX_NVIC_Init(void);
static void TX_Start(void);
static void TX_PutByte(uint8_t b);
static void TX_PutString(const char *s);
static void SendAck(void);
static void SendTimeResult(uint8_t ok);
static void SendSampleReport(uint8_t status);
static void Key_Task(void);
static void LCD_ShowClock(void);
static void LCD_ShowDate(void);
static void LCD_ShowDHT11(void);
static uint8_t DaysInMonth(uint8_t mon, uint8_t year);
static uint8_t Time_Commit(const uint8_t *p);
static uint16_t CenterX(const char *s, uint8_t size);

/* ============================================================================ */
/*  UART RX helper (IRQ safe: only head/overflow touched in IRQ)                */
/* ============================================================================ */
void App_RxIRQ(uint8_t byte)
{
    uint16_t next = (uint16_t)((s_rxq.head + 1u) & UART_RX_QUEUE_MASK);
    if (next == s_rxq.tail)
    {
        s_rxq.overflow++;
        uart_overflows++;
        return;
    }
    s_rxq.buf[s_rxq.head] = byte;
    s_rxq.head = next;
    uart_bytes++;
}

/* ============================================================================ */
/*  UART TX helpers: main loop enqueues, TX-complete IRQ drains.                */
/*  Nothing here blocks, so an unplugged or slow host cannot freeze the LCD,   */
/*  the software clock, the digit scan or the UART receiver.                    */
/* ============================================================================ */
static void TX_Start(void)
{
    uint16_t n = 0u;

    if (s_tx_busy) return;
    while ((s_txq.tail != s_txq.head) && (n < (uint16_t)UART_TX_CHUNK_SIZE))
    {
        s_tx_chunk[n++] = s_txq.buf[s_txq.tail];
        s_txq.tail = (uint16_t)((s_txq.tail + 1u) & UART_TX_QUEUE_MASK);
    }
    if (n == 0u) return;

    s_tx_busy = 1u;
    if (HAL_UART_Transmit_IT(&huart1, s_tx_chunk, n) != HAL_OK)
    {
        s_tx_busy = 0u;                  /* a later call will retry the queue   */
    }
}

static void TX_PutByte(uint8_t b)
{
    uint16_t next = (uint16_t)((s_txq.head + 1u) & UART_TX_QUEUE_MASK);
    if (next == s_txq.tail) { uart_tx_drops++; return; }
    s_txq.buf[s_txq.head] = b;
    s_txq.head = next;
    TX_Start();
}

static void TX_PutString(const char *s)
{
    while (*s != '\0')
    {
        uint16_t next = (uint16_t)((s_txq.head + 1u) & UART_TX_QUEUE_MASK);
        if (next == s_txq.tail)
        {
            uart_tx_drops++;             /* host too slow: drop rather than block */
            break;
        }
        s_txq.buf[s_txq.head] = (uint8_t)(*s++);
        s_txq.head = next;
    }
    TX_Start();
}

/* Cumulative byte answer: NOT an echo, NOT a validity confirmation.
   uint8_t wraps 255 -> 0 automatically. The wire format is the ONLY thing
   that differs between the two protocol builds.                               */
static void SendAck(void)
{
    s_ack++;
#if UART_LEGACY_BINARY_ACK
    TX_PutByte(s_ack);                              /* 1 raw byte, T8 = 280    */
#else
    {
        char line[16];
        (void)snprintf(line, sizeof(line), "ACK,%u\n", (unsigned)s_ack);
        TX_PutString(line);
    }
#endif
    uart_acks++;
}

/* The PC gateway waits for TIME,OK before it reports "sync succeeded".
   HTTP 202 only means the sync job was queued. */
static void SendTimeResult(uint8_t ok)
{
#if UART_LEGACY_BINARY_ACK
    (void)ok;
#else
    TX_PutString(ok ? "TIME,OK\n" : "TIME,INVALID\n");
#endif
}

/* One line per completed DHT11 sample. A failed sample keeps the last valid
   raw values; the gateway also keeps the last valid reading and only changes
   its sensor status. */
static void SendSampleReport(uint8_t status)
{
#if UART_LEGACY_BINARY_ACK
    (void)status;                       /* legacy build: pure binary ACK only   */
#else
    char line[64];

    if (status == DHT11_STATUS_OK)
    {
        uint8_t hum_int   = dht11.raw[0];
        uint8_t hum_frac  = (uint8_t)(dht11.raw[1] & 0x0Fu);
        uint8_t mag       = (uint8_t)(dht11.raw[2] & 0x7Fu);
        int16_t temp_int  = (dht11.raw[2] & 0x80u) ? -(int16_t)mag : (int16_t)mag;
        uint8_t temp_frac = (uint8_t)(dht11.raw[3] & 0x0Fu);

        (void)snprintf(line, sizeof(line), "ENV,%u,%d.%u,%u.%u,OK\n",
                       (unsigned)s_env_seq, (int)temp_int, (unsigned)temp_frac,
                       (unsigned)hum_int, (unsigned)hum_frac);
        s_env_seq++;
    }
    else
    {
        (void)snprintf(line, sizeof(line), "ERR,DHT11,%u\n", (unsigned)status);
    }
    TX_PutString(line);
#endif
}

/* ============================================================================ */
/*  Calendar helpers                                                            */
/* ============================================================================ */
static uint8_t DaysInMonth(uint8_t mon, uint8_t year)
{
    static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    /* year is 0..99, i.e. 2000..2099. 2000 is a leap year, 2100 is out of
       range, so testing the low two digits is sufficient and correct.          */
    uint16_t full = (uint16_t)(2000u + year);
    uint8_t leap = (uint8_t)(((full % 4u == 0u) && (full % 100u != 0u)) ||
                              (full % 400u == 0u));
    if (mon < 1u || mon > 12u) return 0u;
    if (mon == 2u && leap) return 29u;
    return mdays[mon - 1u];
}

/* Non-blocking key service: ISR only sets a flag; a 120 ms time window removes
   contact bounce. No HAL_Delay and no busy-wait for key release, so the
   software clock, UART RX and digit scan can never be blocked by a key.       */
static void Key_Task(void)
{
    static uint32_t last_ms = 0u;
    uint32_t now = HAL_GetTick();
    uint8_t fh, fm, fs;

    fh = key_flag_hour; fm = key_flag_min; fs = key_flag_sec;
    if (!(fh | fm | fs)) return;
    key_flag_hour = 0u; key_flag_min = 0u; key_flag_sec = 0u;

    if ((now - last_ms) < 120u) return;      /* debounce window */
    last_ms = now;

    if (fh) { if (++s_time.hour > 23u) s_time.hour = 0u; s_last_hour = 0xFFu; }
    if (fm) { if (++s_time.min  > 59u) s_time.min  = 0u; s_last_min  = 0xFFu; }
    if (fs) { if (++s_time.sec  > 59u) s_time.sec  = 0u; s_last_sec  = 0xFFu; }
}

/* ============================================================================ */
/*  Application task: parse, validate, answer, DHT11, LCD, digit buffer        */
/* ============================================================================ */
void App_Task(void)
{
    uint32_t now = HAL_GetTick();

    Key_Task();
    DHT11_Task();

    if (dht11.report_pending)
    {
        dht11.report_pending = 0u;
        SendSampleReport(dht11.report_status);
    }

#if !UART_LEGACY_BINARY_ACK
    /* Text build: recover a lost 7-byte boundary after 3 s of silence.
       The legacy build deliberately does NOT do this - the base manual says a
       misaligned stream must be reset. The PC gateway additionally sends 0xFF
       probes to close the current group before a real time packet.            */
    if ((s_pos != 0u) && ((now - s_rx_last_tick) > UART_RX_GROUP_TIMEOUT_MS))
    {
        s_pos = 0u;
    }
#endif

    /* drain a small batch per pass (never block the loop or starve the LCD) */
    {
        uint16_t batch = 0u;
        while ((s_rxq.tail != s_rxq.head) && (batch < 8u))
        {
            uint8_t b = s_rxq.buf[s_rxq.tail];
            uint8_t complete;

            s_rxq.tail = (uint16_t)((s_rxq.tail + 1u) & UART_RX_QUEUE_MASK);
            batch++;
            s_rx_last_tick = HAL_GetTick();

            s_packet[s_pos++] = b;
            complete = (s_pos >= TIME_PACKET_LEN) ? 1u : 0u;
            if (complete) s_pos = 0u;

            SendAck();                   /* ACK counts every byte, valid or not */
            if (complete)
            {
                uint8_t ok = Time_Commit(s_packet);
                if (ok) uart_accepted++;
                else    uart_rejected++;
                uart_frames++;
                SendTimeResult(ok);      /* only a complete group produces TIME */
            }
        }
    }

    LCD_ShowClock();
    LCD_ShowDate();
    LCD_ShowDHT11();
    SEG_SetTime(s_time.hour, s_time.min, s_time.sec);
}

/* Validate a complete 7-byte packet and (if legal) commit ALL seven fields.
   TIM6 update interrupt is briefly masked so the clock cannot tick between
   writing the fields. Returns 1 when accepted, 0 when the whole group is
   rejected. A rejected group leaves the running clock completely untouched.   */
static uint8_t Time_Commit(const uint8_t *p)
{
    uint8_t y = p[0], m = p[1], d = p[2], w = p[3], h = p[4], mi = p[5], s = p[6];

    if (y > 99u) return 0u;                    /* 2000..2099 only (T2 0x1A=26) */
    if (m < 1u || m > 12u) return 0u;          /* T3: 0x0D=13 rejected         */
    if (d < 1u || d > DaysInMonth(m, y)) return 0u;  /* T4: 2026-02-30 rejected */
    if (w < 1u || w > 7u) return 0u;          /* T5: week=0, no array overrun  */
    if (h > 23u || mi > 59u || s > 59u) return 0u;

    __HAL_TIM_DISABLE_IT(&htim6, TIM_IT_UPDATE);
    s_time.year = y; s_time.mon = m; s_time.day = d; s_time.week = w;
    s_time.hour = h; s_time.min = mi; s_time.sec = s;
    __HAL_TIM_ENABLE_IT(&htim6, TIM_IT_UPDATE);

    s_last_hour = 0xFFu; s_last_min = 0xFFu; s_last_sec = 0xFFu;
    s_last_date[0] = 0xFFu;                   /* force a full date-row redraw  */
    return 1u;
}

/* ============================================================================ */
/*  LCD layout: upper half white, lower half blue (base manual section 3)       */
/* ============================================================================ */
static uint16_t CenterX(const char *s, uint8_t size)
{
    uint16_t cw = (size > 24u) ? 16u : 8u;   /* LCD_ShowString glyph width    */
    uint16_t total = (uint16_t)(strlen(s) * cw);
    uint16_t W = LCD_GetWidth();
    if (total >= W) return 0u;
    return (uint16_t)((W - total) / 2u);
}

static void LCD_ShowClock(void)
{
    char buf[16];
    uint16_t x;
    if (s_time.hour == s_last_hour && s_time.min == s_last_min &&
        s_time.sec == s_last_sec) return;
    s_last_hour = s_time.hour; s_last_min = s_time.min; s_last_sec = s_time.sec;

    (void)snprintf(buf, sizeof(buf), "%02u:%02u:%02u",
                   (unsigned)s_time.hour, (unsigned)s_time.min,
                   (unsigned)s_time.sec);
    x = CenterX(buf, 32u);
    LCD_Fill(x, 64u, (uint16_t)(x + 8u * 16u), 96u, LCD_COLOR_GREEN);
    LCD_ShowString(x, 64u, buf, LCD_COLOR_RED, LCD_COLOR_GREEN, 32u);
}

static void LCD_ShowDate(void)
{
    char buf[48];
    uint8_t changed = 0u;
    uint8_t cur[5] = { s_time.year, s_time.mon, s_time.day, s_time.week, 0u };
    int i;

    for (i = 0; i < 5; i++)
        if (s_last_date[i] != cur[i]) { changed = 1u; break; }
    if (!changed) return;
    for (i = 0; i < 5; i++) s_last_date[i] = cur[i];

    /* Clear the ENTIRE row first. Wednesday -> Monday (T6) or any shortened
       weekday name must not leave stale characters behind.                    */
    LCD_Fill(0u, 100u, LCD_GetWidth(), 116u, LCD_COLOR_WHITE);

    if (s_time.week >= 1u && s_time.week <= 7u)
        (void)snprintf(buf, sizeof(buf), "20%02u-%02u-%02u  %s",
                       (unsigned)s_time.year, (unsigned)s_time.mon,
                       (unsigned)s_time.day, WeekName[s_time.week - 1u]);
    else
        (void)snprintf(buf, sizeof(buf), "20%02u-%02u-%02u",
                       (unsigned)s_time.year, (unsigned)s_time.mon,
                       (unsigned)s_time.day);

    LCD_ShowString(CenterX(buf, 16u), 100u, buf,
                   LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16u);
}

static void LCD_ShowDHT11(void)
{
    char temp[40], humi[40], stat[40];
    const char *err;
    uint8_t hum_i, hum_d, tmp_d, neg;
    int16_t tmp_i;

    /* One single decoder for both the LCD and the ENV line, so the screen and
       the phone page can never disagree. raw[] is only overwritten on a
       checksum-valid read (see dht11.c), so a failed read keeps the last good
       sample on screen. */
    hum_i = dht11.raw[0];
    hum_d = (uint8_t)(dht11.raw[1] & 0x0Fu);
    neg   = (uint8_t)(dht11.raw[2] & 0x80u);
    tmp_i = neg ? -(int16_t)(dht11.raw[2] & 0x7Fu) : (int16_t)(dht11.raw[2] & 0x7Fu);
    tmp_d = (uint8_t)(dht11.raw[3] & 0x0Fu);

    if (dht11.valid)
    {
        (void)snprintf(temp, sizeof(temp), "Temp : %d.%u C",
                       (int)tmp_i, (unsigned)tmp_d);
        (void)snprintf(humi, sizeof(humi), "Humi : %u.%u %%RH",
                       (unsigned)hum_i, (unsigned)hum_d);
    }
    else
    {
        (void)snprintf(temp, sizeof(temp), "Temp : --.- C");
        (void)snprintf(humi, sizeof(humi), "Humi : --.- %%RH");
    }

    switch (dht11.status)
    {
    case DHT11_STATUS_OK:          err = "OK";      break;
    case DHT11_STATUS_TIMEOUT:     err = "TIMEOUT"; break;
    case DHT11_STATUS_PULSE_RANGE: err = "PULSE";   break;
    case DHT11_STATUS_CHECKSUM:    err = "CHKSUM";  break;
    case DHT11_STATUS_IDLE:        err = "WAIT";    break;
    default:                       err = "ERR";     break;
    }
    if (!dht11.valid)
        (void)snprintf(stat, sizeof(stat), "DHT11: NO DATA (%s)", err);
    else if (dht11.status == DHT11_STATUS_OK)
        (void)snprintf(stat, sizeof(stat), "DHT11: OK");
    else
        (void)snprintf(stat, sizeof(stat), "DHT11: ERR %s (last kept)", err);

    /* Redraw only when text actually changed; clear each row first so a
       shorter string never leaves residue.                                    */
    if (!s_lcd_init || strcmp(temp, s_last_temp) != 0)
    {
        LCD_Fill(0u, 128u, LCD_GetWidth(), 160u, LCD_COLOR_BLUE);
        LCD_ShowString(16u, 128u, temp, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24u);
        (void)snprintf(s_last_temp, sizeof(s_last_temp), "%s", temp);
    }
    if (!s_lcd_init || strcmp(humi, s_last_humi) != 0)
    {
        LCD_Fill(0u, 160u, LCD_GetWidth(), 192u, LCD_COLOR_BLUE);
        LCD_ShowString(16u, 160u, humi, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 24u);
        (void)snprintf(s_last_humi, sizeof(s_last_humi), "%s", humi);
    }
    if (!s_lcd_init || strcmp(stat, s_last_stat) != 0)
    {
        LCD_Fill(0u, 204u, LCD_GetWidth(), 220u, LCD_COLOR_BLUE);
        LCD_ShowString(16u, 204u, stat, LCD_COLOR_WHITE, LCD_COLOR_BLUE, 16u);
        (void)snprintf(s_last_stat, sizeof(s_last_stat), "%s", stat);
    }
    s_lcd_init = 1u;
}

/* ============================================================================ */
/*  Main                                                                        */
/* ============================================================================ */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_TIM6_Init();
    MX_TIM7_Init();
    MX_NVIC_Init();

    LCD_Init();                     /* also enables FSMC sector3 for the display */
    SEG_Init();

    /* static layout, drawn once */
    LCD_Clear(LCD_COLOR_WHITE);
    LCD_Fill(0u, 120u, LCD_GetWidth(), LCD_GetHeight(), LCD_COLOR_BLUE);
    {
        const char *title = "USART Clock + DHT11 Monitor";
        const char *sub   = "1103 UART Mobile Web";
        LCD_ShowString(CenterX(title, 16u), 24u, title,
                       LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16u);
        LCD_ShowString(CenterX(sub, 16u), 44u, sub,
                       LCD_COLOR_BLUE, LCD_COLOR_WHITE, 16u);
    }

    DHT11_Init();

    /* reset value: 2026-11-28 Saturday 00:00:00. There is no RTC, so the
       date/time must be set again from the PC after every reset (T10).        */
    s_time.year = 26u; s_time.mon = 11u; s_time.day = 28u; s_time.week = 6u;
    s_time.hour = 0u;  s_time.min = 0u;  s_time.sec = 0u;

    HAL_TIM_Base_Start_IT(&htim6);          /* 1 Hz software clock             */
    HAL_TIM_Base_Start_IT(&htim7);          /* 1 kHz digit scan                */

    if (HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u) != HAL_OK)
        Error_Handler();

    s_rx_last_tick = HAL_GetTick();
#if !UART_LEGACY_BINARY_ACK
    TX_PutString("BOOT,OK\n");      /* tells the gateway to clear an old prompt */
#endif

    while (1)
    {
        App_Task();
    }
}

/* ============================================================================ */
/*  USART1 callbacks: RX always re-armed, TX drains the queue                    */
/* ============================================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        App_RxIRQ(s_rx_byte);
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);   /* MUST re-arm          */
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_tx_busy = 0u;
        TX_Start();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        uart_errors++;
        HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);   /* recover             */
    }
}

/* ============================================================================ */
/*  TIM6 1 Hz: increment hh:mm:ss. TIM7 1 kHz: one digit per tick.            */
/* ============================================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        s_time.sec++;
        if (s_time.sec >= 60u) { s_time.sec = 0u; s_time.min++; }
        if (s_time.min >= 60u) { s_time.min = 0u; s_time.hour++; }
        if (s_time.hour >= 24u) { s_time.hour = 0u; /* date deliberately stays */ }
        /* LCD_ShowClock() detects the changed second via its own cache */
    }
    else if (htim->Instance == TIM7)
    {
        SEG_Scan();
    }
}

/* ============================================================================ */
/*  Clock configuration: HSE 8MHz -> PLL 168MHz, APB1 42MHz (TIM 84MHz)        */
/* ============================================================================ */
static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState            = RCC_HSE_ON;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM            = 8u;    /* 8MHz / 8 = 1MHz */
    osc.PLL.PLLN            = 336u;  /* 1MHz * 336 = 336MHz */
    osc.PLL.PLLP            = RCC_PLLP_DIV2; /* 336/2 = 168MHz SYSCLK */
    osc.PLL.PLLQ            = 7u;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;     /* HCLK = 168MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV4;       /* PCLK1 = 42MHz, TIMxCLK = 84MHz */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;       /* PCLK2 = 84MHz */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

/* ============================================================================ */
/*  GPIO: USART1 PA9/PA10, EXTI keys PE0(h)/PE1(m)/PE2(s)                      */
/* ============================================================================ */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef g;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();      /* PC13 DHT11                            */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    g.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    /* PE0/PE1/PE2: adjust hour/minute/second, pull-up, falling edge */
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    g.Mode = GPIO_MODE_IT_FALLING;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &g);

    HAL_NVIC_SetPriority(EXTI0_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    HAL_NVIC_SetPriority(EXTI1_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
    HAL_NVIC_SetPriority(EXTI2_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
}

/* ============================================================================ */
/*  USART1: 115200 8N1 no flow control                                         */
/* ============================================================================ */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance        = USART1;
    huart1.Init.BaudRate   = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits   = UART_STOPBITS_1;
    huart1.Init.Parity     = UART_PARITY_NONE;
    huart1.Init.Mode       = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl  = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

/* ============================================================================ */
/*  TIM6: PSC=8399, ARR=9999 -> 84MHz/8400/10000 = 1Hz                         */
/*  TIM7: PSC=83,   ARR=999  -> 84MHz/84/1000   = 1kHz                         */
/* ============================================================================ */
static void MX_TIM6_Init(void)
{
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 8399u;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 9999u;
    htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
}

static void MX_TIM7_Init(void)
{
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = 83u;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = 999u;
    htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    if (HAL_TIM_Base_Init(&htim7) != HAL_OK) Error_Handler();
}

static void MX_NVIC_Init(void)
{
    HAL_NVIC_SetPriority(USART1_IRQn, 5u, 0u);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 7u, 0u);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    HAL_NVIC_SetPriority(TIM7_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
}

/* ============================================================================ */
/*  MSP init (called by HAL): clocks for USART1/TIM6/TIM7                       */
/* ============================================================================ */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) __HAL_RCC_USART1_CLK_ENABLE();
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) __HAL_RCC_TIM6_CLK_ENABLE();
    if (htim->Instance == TIM7) __HAL_RCC_TIM7_CLK_ENABLE();
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) { }
}
