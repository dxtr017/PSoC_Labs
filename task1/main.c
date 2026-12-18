#include "project.h"

#define I2C_TIMEOUT_MS      (5u)
#define I2C_WAIT_STEP_US    (10u)
#define I2C_WAIT_STEPS      (500u) /* 500 * 10 мкс = 5 мс */
#define I2C_MAX_PAYLOAD     (16u)
#define USE_REPEATED_START  (1u)   /* 0 = окремі транзакції з STOP між записом адреси регістра та читанням */

typedef enum
{
    I2C_RES_OK = 0,
    I2C_RES_NACK,
    I2C_RES_BUS,
    I2C_RES_TIMEOUT
} I2cResult;

static uint8 txBuf[I2C_MAX_PAYLOAD + 1u];

static void Print(const char *text)
{
    SW_Tx_UART_PutString(text);
}

static void PrintHex8(uint8 value)
{
    static const char digits[] = "0123456789ABCDEF";
    SW_Tx_UART_PutChar((uint8)digits[value >> 4]);
    SW_Tx_UART_PutChar((uint8)digits[value & 0x0Fu]);
}

static void PrintI32(int32 value)
{
    char buf[12];
    uint8 pos = (uint8)sizeof(buf);
    uint32 u;

    if (value < 0)
    {
        SW_Tx_UART_PutChar((uint8)'-');
        u = (uint32)(-(value + 1)) + 1u;
    }
    else
    {
        u = (uint32)value;
    }

    buf[--pos] = '\0';
    do
    {
        buf[--pos] = (char)('0' + (u % 10u));
        u /= 10u;
    } while (u != 0u);

    Print(&buf[pos]);
}

/* Значення в сотих частках: 2537 -> 25.37 */
static void PrintFixed2(int32 hundredths)
{
    int32 absValue = (hundredths < 0) ? -hundredths : hundredths;

    if (hundredths < 0)
    {
        SW_Tx_UART_PutChar((uint8)'-');
    }

    PrintI32(absValue / 100);
    SW_Tx_UART_PutChar((uint8)'.');
    SW_Tx_UART_PutChar((uint8)('0' + ((absValue / 10) % 10)));
    SW_Tx_UART_PutChar((uint8)('0' + (absValue % 10)));
}

static const char *ResultName(I2cResult result)
{
    switch (result)
    {
        case I2C_RES_OK:      return "OK";
        case I2C_RES_NACK:    return "NACK";
        case I2C_RES_BUS:     return "BUS";
        default:              return "TIMEOUT";
    }
}

/* Чекає завершення транзакції: успіх, помилка або тайм-аут. */
static I2cResult I2cWaitDone(uint32 doneMask)
{
    uint32 steps = I2C_WAIT_STEPS;
    uint32 status;

    for (;;)
    {
        status = I2C_I2CMasterStatus();
        if (0u != (status & (doneMask | I2C_I2C_MSTAT_ERR_XFER)))
        {
            break;
        }

        if (steps == 0u)
        {
            return I2C_RES_TIMEOUT;
        }

        steps--;
        CyDelayUs(I2C_WAIT_STEP_US);
    }

    if (0u != (status & I2C_I2C_MSTAT_ERR_ADDR_NAK))
    {
        return I2C_RES_NACK;
    }

    if (0u != (status & I2C_I2C_MSTAT_ERR_MASK))
    {
        return I2C_RES_BUS;
    }

    return I2C_RES_OK;
}

static I2cResult I2cWriteRaw(uint8 addr, uint8 *data, uint32 len, uint32 mode)
{
    (void)I2C_I2CMasterClearStatus();
    if (I2C_I2C_MSTR_NO_ERROR != I2C_I2CMasterWriteBuf(addr, data, len, mode))
    {
        return I2C_RES_BUS;
    }
    return I2cWaitDone(I2C_I2C_MSTAT_WR_CMPLT);
}

static I2cResult I2cReadRaw(uint8 addr, uint8 *data, uint32 len, uint32 mode)
{
    (void)I2C_I2CMasterClearStatus();
    if (I2C_I2C_MSTR_NO_ERROR != I2C_I2CMasterReadBuf(addr, data, len, mode))
    {
        return I2C_RES_BUS;
    }
    return I2cWaitDone(I2C_I2C_MSTAT_RD_CMPLT);
}

/* S Addr+W Reg Data... P. Pin_Mark = 1 на час усієї транзакції. */
static I2cResult I2cWriteReg(uint8 addr, uint8 reg, const uint8 *data, uint8 len)
{
    I2cResult result;
    uint8 i;

    if (len > I2C_MAX_PAYLOAD)
    {
        return I2C_RES_BUS;
    }

    txBuf[0] = reg;
    for (i = 0u; i < len; i++)
    {
        txBuf[1u + i] = data[i];
    }

    Pin_Mark_Write(1u);
    result = I2cWriteRaw(addr, txBuf, (uint32)len + 1u, I2C_I2C_MODE_COMPLETE_XFER);
    Pin_Mark_Write(0u);

    return result;
}

static I2cResult I2cWriteReg8(uint8 addr, uint8 reg, uint8 value)
{
    return I2cWriteReg(addr, reg, &value, 1u);
}

/* S Addr+W Reg Sr Addr+R Data... P (або зі STOP між частинами, якщо USE_REPEATED_START = 0) */
static I2cResult I2cReadReg(uint8 addr, uint8 reg, uint8 *data, uint8 len)
{
    I2cResult result;

    txBuf[0] = reg;

    Pin_Mark_Write(1u);
#if USE_REPEATED_START
    result = I2cWriteRaw(addr, txBuf, 1u, I2C_I2C_MODE_NO_STOP);
    if (result == I2C_RES_OK)
    {
        result = I2cReadRaw(addr, data, len, I2C_I2C_MODE_REPEAT_START);
    }
#else
    result = I2cWriteRaw(addr, txBuf, 1u, I2C_I2C_MODE_COMPLETE_XFER);
    if (result == I2C_RES_OK)
    {
        result = I2cReadRaw(addr, data, len, I2C_I2C_MODE_COMPLETE_XFER);
    }
#endif
    Pin_Mark_Write(0u);

    return result;
}

/* Лише адреса: S Addr+W P. Повертає 1, якщо пристрій відповів ACK. */
static uint8 I2cProbe(uint8 addr)
{
    uint32 status;

    Pin_Mark_Write(1u);
    status = I2C_I2CMasterSendStart(addr, I2C_I2C_WRITE_XFER_MODE, I2C_TIMEOUT_MS);
    (void)I2C_I2CMasterSendStop(I2C_TIMEOUT_MS);
    Pin_Mark_Write(0u);

    return (uint8)(I2C_I2C_MSTR_NO_ERROR == status);
}

/* 16-бітне знакове число з двох байтів (молодший першим) */
static int16 S16Le(const uint8 *p)
{
    return (int16)(((uint16)p[1] << 8) | p[0]);
}

static const char *KnownDevice(uint8 addr)
{
    switch (addr)
    {
        case 0x6Au: return "LSM6DS3TR-C";
        case 0x1Cu: return "LIS3MDL";
        case 0x76u: return "BMP280";
        case 0x24u: return "PCF8574 (LCD1602)";
        default:    return "unknown";
    }
}

static void ScanBus(void)
{
    uint8 addr;
    uint8 found = 0u;

    Print("Scan 0x08..0x77\r\n");
    for (addr = 0x08u; addr <= 0x77u; addr++)
    {
        if (I2cProbe(addr))
        {
            Print(" 0x");
            PrintHex8(addr);
            Print(" ");
            Print(KnownDevice(addr));
            Print("\r\n");
            found++;
        }
    }
    Print("Found: ");
    PrintI32(found);
    Print("\r\n");
}

static void ReadOneId(const char *name, uint8 addr, uint8 reg, uint8 expected)
{
    uint8 id = 0u;
    I2cResult result = I2cReadReg(addr, reg, &id, 1u);

    Print(name);
    Print(": ");

    if (result != I2C_RES_OK)
    {
        Print(ResultName(result));
    }
    else
    {
        PrintHex8(id);
        Print((id == expected) ? " OK" : " WRONG");
    }

    Print("\r\n");
}

static void ReadIds(void)
{
    ReadOneId("LSM WHO_AM_I", 0x6Au, 0x0Fu, 0x69u);
    ReadOneId("LIS WHO_AM_I", 0x1Cu, 0x0Fu, 0x3Du);
    ReadOneId("BMP ID",       0x76u, 0xD0u, 0x58u);
}

int main(void)
{
    CyGlobalIntEnable;

    Pin_Mark_Write(0u);
    SW_Tx_UART_Start();
    I2C_Start();

    Print("\r\n=== Lab_3 I2C ===\r\n");
    ScanBus();
    ReadIds();
    /* ТУТ: ScanBus(), ReadIds() та ініціалізація сенсорів */

    for (;;)
    {
        /* ТУТ: періодичне читання та виведення даних сенсорів */
        CyDelay(500u);
    }
}

