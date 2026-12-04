/* ============================================================================
 * Лабораторна робота №2. UART (SCB): консоль із таблицею команд
 * Варіант 9: Baud = 38400, формат 8N1, нова команда  max <a> <b> <c>
 *
 * UART_1 (SCB mode): Standard, TX+RX, 38400, 8 data, None parity, 1 stop,
 *   OVS = 12, Interrupt = Internal, RX/TX buffer = 64, flow control off
 *   UART_1:rx -> P4_0, UART_1:tx -> P4_1
 * Pin_LED_R -> P0_2, Pin_LED_G -> P0_3, Pin_LED_B -> P1_6
 *   (Digital Output, Strong, Initial drive state = High, HW connection off)
 * ========================================================================== */
#include "project.h"
#include <string.h>

#define LINE_MAX_LEN      (48u)
#define MAX_TOKENS        (4u)
#define LED_COUNT         (3u)
#define LED_ON_LEVEL      (0u)      /* світлодіоди плати активні низьким рівнем */
#define LED_ALL           (3u)
#define LED_INVALID       (0xFFu)
#define BLINK_MIN_MS      (10u)
#define BLINK_MAX_MS      (60000u)

typedef uint8 (*CommandHandler)(uint8 argc, char *argv[]);

typedef struct
{
    const char     *name;
    const char     *help;
    CommandHandler  handler;
} Command;

static volatile uint32 uptimeMs = 0u;

static char  lineBuf[LINE_MAX_LEN];
static uint8 lineLen = 0u;
static uint8 lastWasCr = 0u;
static uint8 ledOn[LED_COUNT];

static uint32 blinkIntervalMs[LED_COUNT];   /* 0 = миготіння вимкнене */
static uint32 blinkNextMs[LED_COUNT];

static uint32 rxByteCount = 0u;
static uint32 cmdOkCount = 0u;
static uint32 cmdErrCount = 0u;
static uint32 lineOverflowCount = 0u;

static void SysTickTick(void)
{
    uptimeMs++;
}

static void Print(const char *text)
{
    UART_1_UartPutString(text);
}

static void PrintU32(uint32 value)
{
    char  digits[11];
    uint8 pos = (uint8)sizeof(digits);

    digits[--pos] = '\0';
    do
    {
        digits[--pos] = (char)('0' + (value % 10u));
        value /= 10u;
    } while (value != 0u);

    Print(&digits[pos]);
}

/* Розбір десяткового числа: 1 - успіх, 0 - помилка (не цифра або переповнення). */
static uint8 ParseU32(const char *text, uint32 *result)
{
    uint32 value = 0u;
    uint32 digit;

    if (*text == '\0')
    {
        return 0u;
    }
    while (*text != '\0')
    {
        if ((*text < '0') || (*text > '9'))
        {
            return 0u;
        }
        digit = (uint32)(*text - '0');
        if (value > ((0xFFFFFFFFu - digit) / 10u))
        {
            return 0u;
        }
        value = (value * 10u) + digit;
        text++;
    }
    *result = value;
    return 1u;
}

/* Друкує повідомлення про помилку й повертає 0 ("команда не виконана"). */
static uint8 ErrorUsage(const char *usage)
{
    Print("ERR usage: ");
    Print(usage);
    Print("\r\n");
    return 0u;
}

/* Керування виводом світлодіода: index 0 = R, 1 = G, 2 = B. */
static void LedWriteHw(uint8 index, uint8 on)
{
    uint8 level = on ? LED_ON_LEVEL : (uint8)(1u - LED_ON_LEVEL);

    switch (index)
    {
        case 0u:  Pin_LED_R_Write(level); break;
        case 1u:  Pin_LED_G_Write(level); break;
        default:  Pin_LED_B_Write(level); break;
    }
}

/* "r" -> 0, "g" -> 1, "b" -> 2, "all" -> LED_ALL (якщо allowAll), інакше LED_INVALID */
static uint8 LedIndex(const char *name, uint8 allowAll)
{
    if (strcmp(name, "r") == 0) { return 0u; }
    if (strcmp(name, "g") == 0) { return 1u; }
    if (strcmp(name, "b") == 0) { return 2u; }
    if (allowAll && (strcmp(name, "all") == 0)) { return LED_ALL; }
    return LED_INVALID;
}

static void LedSet(uint8 index, uint8 on)
{
    ledOn[index] = on;
    LedWriteHw(index, on);
}

/* ---------- Готові команди ---------- */
static uint8 CmdHelp(uint8 argc, char *argv[]);

static uint8 CmdPing(uint8 argc, char *argv[])
{
    (void)argc; (void)argv;
    Print("pong\r\n");
    return 1u;
}

static uint8 CmdInfo(uint8 argc, char *argv[])
{
    (void)argc; (void)argv;
    Print("Lab_2 UART console\r\nSYSCLK: ");
    PrintU32((uint32)CYDEV_BCLK__SYSCLK__MHZ);
    Print(" MHz\r\nSysTick: 1 ms\r\n");
    return 1u;
}

static uint8 CmdUptime(uint8 argc, char *argv[])
{
    (void)argc; (void)argv;
    PrintU32(uptimeMs);
    Print(" ms\r\n");
    return 1u;
}

static uint8 CmdReboot(uint8 argc, char *argv[])
{
    (void)argc; (void)argv;
    Print("rebooting...\r\n");
    CyDelay(20u);           /* дати час на передавання тексту перед скиданням */
    CySoftwareReset();
    return 1u;
}

/* ===== Дописані команди (п. 6.3) ===== */

/* echo <текст...> - повертає прийнятий текст (токени через один пробіл) */
static uint8 CmdEcho(uint8 argc, char *argv[])
{
    uint8 i;

    for (i = 1u; i < argc; i++)
    {
        if (i > 1u)
        {
            Print(" ");
        }
        Print(argv[i]);
    }
    Print("\r\n");
    return 1u;
}

/* led <r|g|b|all> <on|off|toggle> */
static uint8 CmdLed(uint8 argc, char *argv[])
{
    static const char usage[] = "led <r|g|b|all> <on|off|toggle>";
    uint8 idx;
    uint8 first;
    uint8 last;
    uint8 action;           /* 0 = off, 1 = on, 2 = toggle */
    uint8 i;

    if (argc != 3u)
    {
        return ErrorUsage(usage);
    }
    idx = LedIndex(argv[1], 1u);
    if (idx == LED_INVALID)
    {
        return ErrorUsage(usage);
    }
    if (strcmp(argv[2], "on") == 0)          { action = 1u; }
    else if (strcmp(argv[2], "off") == 0)    { action = 0u; }
    else if (strcmp(argv[2], "toggle") == 0) { action = 2u; }
    else
    {
        return ErrorUsage(usage);
    }

    first = (idx == LED_ALL) ? 0u : idx;
    last  = (idx == LED_ALL) ? (uint8)(LED_COUNT - 1u) : idx;
    for (i = first; i <= last; i++)
    {
        blinkIntervalMs[i] = 0u;            /* led скасовує миготіння */
        LedSet(i, (action == 2u) ? (uint8)(!ledOn[i]) : action);
    }
    Print("OK\r\n");
    return 1u;
}

/* stats - значення лічильників */
static uint8 CmdStats(uint8 argc, char *argv[])
{
    (void)argc; (void)argv;
    Print("rx bytes: ");       PrintU32(rxByteCount);       Print("\r\n");
    Print("cmd ok: ");         PrintU32(cmdOkCount);        Print("\r\n");
    Print("cmd err: ");        PrintU32(cmdErrCount);       Print("\r\n");
    Print("line overflow: ");  PrintU32(lineOverflowCount); Print("\r\n");
    return 1u;
}

/* blink <r|g|b> <ms|off> - неблокуюче миготіння, півперіод 10..60000 мс */
static uint8 CmdBlink(uint8 argc, char *argv[])
{
    static const char usage[] = "blink <r|g|b> <10..60000 ms|off>";
    uint8  idx;
    uint32 ms;

    if (argc != 3u)
    {
        return ErrorUsage(usage);
    }
    idx = LedIndex(argv[1], 0u);
    if (idx == LED_INVALID)
    {
        return ErrorUsage(usage);
    }
    if (strcmp(argv[2], "off") == 0)
    {
        blinkIntervalMs[idx] = 0u;
        LedSet(idx, 0u);
        Print("OK\r\n");
        return 1u;
    }
    if ((!ParseU32(argv[2], &ms)) || (ms < BLINK_MIN_MS) || (ms > BLINK_MAX_MS))
    {
        return ErrorUsage(usage);
    }
    blinkIntervalMs[idx] = ms;
    blinkNextMs[idx] = uptimeMs + ms;
    LedSet(idx, 1u);
    Print("OK\r\n");
    return 1u;
}

/* Варіант 9: max <a> <b> <c> - найбільше з трьох чисел uint32 */
static uint8 CmdMax(uint8 argc, char *argv[])
{
    static const char usage[] = "max <a> <b> <c>";
    uint32 v[3];
    uint32 result;
    uint8  i;

    if (argc != 4u)
    {
        return ErrorUsage(usage);
    }
    for (i = 0u; i < 3u; i++)
    {
        if (!ParseU32(argv[1u + i], &v[i]))
        {
            return ErrorUsage(usage);   /* не число або > 4294967295 */
        }
    }
    result = v[0];
    if (v[1] > result) { result = v[1]; }
    if (v[2] > result) { result = v[2]; }

    PrintU32(result);
    Print("\r\n");
    return 1u;
}

/* Неблокуюче обслуговування миготіння - викликається в головному циклі */
static void BlinkService(void)
{
    uint8 i;

    for (i = 0u; i < LED_COUNT; i++)
    {
        if ((blinkIntervalMs[i] != 0u) && ((int32)(uptimeMs - blinkNextMs[i]) >= 0))
        {
            LedSet(i, (uint8)(!ledOn[i]));
            blinkNextMs[i] += blinkIntervalMs[i];
        }
    }
}

static const Command commandTable[] =
{
    { "help",   "list commands",                  CmdHelp   },
    { "ping",   "reply pong",                     CmdPing   },
    { "info",   "clock and build info",           CmdInfo   },
    { "uptime", "time since reset, ms",           CmdUptime },
    { "reboot", "software reset",                 CmdReboot },
    { "echo",   "echo <text...>",                 CmdEcho   },
    { "led",    "led <r|g|b|all> <on|off|toggle>", CmdLed   },
    { "stats",  "rx/cmd/overflow counters",       CmdStats  },
    { "blink",  "blink <r|g|b> <10..60000|off>",  CmdBlink  },
    { "max",    "max <a> <b> <c> - largest of 3", CmdMax    },
};

#define COMMAND_COUNT (sizeof(commandTable) / sizeof(commandTable[0]))

static uint8 CmdHelp(uint8 argc, char *argv[])
{
    uint8 i;

    (void)argc; (void)argv;
    for (i = 0u; i < COMMAND_COUNT; i++)
    {
        Print("  ");
        Print(commandTable[i].name);
        Print(" - ");
        Print(commandTable[i].help);
        Print("\r\n");
    }
    return 1u;
}

/* ---------- Командний рядок ---------- */

/* Розбиває lineBuf на токени (замінює пробіли на '\0') і викликає обробник. */
static void ExecuteLine(void)
{
    char  *argv[MAX_TOKENS];
    uint8  argc = 0u;
    uint8  inToken = 0u;
    uint8  i;
    uint8  ok = 0u;
    uint8  found = 0u;
    char  *p = lineBuf;

    for (; *p != '\0'; p++)
    {
        if (*p == ' ')
        {
            *p = '\0';
            inToken = 0u;
        }
        else if (!inToken)
        {
            if (argc == MAX_TOKENS)
            {
                Print("ERR too many arguments\r\n");
                cmdErrCount++;
                return;
            }
            argv[argc++] = p;
            inToken = 1u;
        }
    }

    if (argc == 0u)
    {
        return;
    }

    for (i = 0u; i < COMMAND_COUNT; i++)
    {
        if (strcmp(argv[0], commandTable[i].name) == 0)
        {
            found = 1u;
            ok = commandTable[i].handler(argc, argv);
            break;
        }
    }

    if (!found)
    {
        Print("ERR unknown command, type help\r\n");
    }

    if (found && ok)
    {
        cmdOkCount++;
    }
    else
    {
        cmdErrCount++;
    }
}

/* Обробка одного прийнятого байта: ехо, Backspace, Enter, переповнення рядка. */
static void ProcessChar(uint8 c)
{
    rxByteCount++;

    if ((c == '\n') && lastWasCr)
    {
        lastWasCr = 0u;                 /* друга половина CR+LF */
        return;
    }

    if ((c == '\r') || (c == '\n'))
    {
        lastWasCr = (uint8)(c == '\r');
        Print("\r\n");
        lineBuf[lineLen] = '\0';
        ExecuteLine();
        lineLen = 0u;
        Print("> ");
        return;
    }

    lastWasCr = 0u;

    if ((c == 0x08u) || (c == 0x7Fu))
    {
        if (lineLen > 0u)
        {
            lineLen--;
            Print("\b \b");
        }
    }
    else if ((c >= 0x20u) && (c < 0x7Fu))
    {
        if (lineLen < (LINE_MAX_LEN - 1u))
        {
            lineBuf[lineLen++] = (char)c;
            UART_1_UartPutChar(c);      /* ехо символу з боку плати */
        }
        else
        {
            lineOverflowCount++;
        }
    }
}

int main(void)
{
    uint8 i;

    CyGlobalIntEnable;

    CySysTickStart();
    (void)CySysTickSetCallback(0u, SysTickTick);

    for (i = 0u; i < LED_COUNT; i++)
    {
        ledOn[i] = 0u;
        blinkIntervalMs[i] = 0u;
        LedWriteHw(i, 0u);
    }

    UART_1_Start();
    Print("\r\n=== Lab_2 UART console ===\r\nType help\r\n> ");

    for (;;)
    {
        while (UART_1_SpiUartGetRxBufferSize() > 0u)
        {
            ProcessChar((uint8)UART_1_SpiUartReadRxData());
        }
        BlinkService();
    }
}

/* [] END OF FILE */
