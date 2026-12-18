#include "project.h"

#define I2C_TIMEOUT_MS      (5u)
#define I2C_WAIT_STEP_US    (10u)
#define I2C_WAIT_STEPS      (500u) /* 500 * 10 мкс = 5 мс */
#define I2C_MAX_PAYLOAD     (16u)
#define USE_REPEATED_START  (1u)   /* 0 = окремі транзакції з STOP між записом адреси регістра та читанням */

#define LIS3MDL_ADDR        (0x1Cu)
#define LIS3MDL_WHO_AM_I    (0x0Fu)
#define LIS3MDL_CTRL_REG1   (0x20u)
#define LIS3MDL_CTRL_REG2   (0x21u)
#define LIS3MDL_CTRL_REG3   (0x22u)
#define LIS3MDL_CTRL_REG4   (0x23u)
#define LIS3MDL_OUT_X_L     (0x28u)

typedef enum
{
    I2C_RES_OK = 0,
    I2C_RES_NACK,
    I2C_RES_BUS,
    I2C_RES_TIMEOUT
} I2cResult;

static uint8 txBuf[I2C_MAX_PAYLOAD + 1u];
static uint8 lisReady = 0u;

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

static uint8 I2cProbe(uint8 addr)
{
    uint32 status;

    Pin_Mark_Write(1u);
    status = I2C_I2CMasterSendStart(addr, I2C_I2C_WRITE_XFER_MODE, I2C_TIMEOUT_MS);
    (void)I2C_I2CMasterSendStop(I2C_TIMEOUT_MS);
    Pin_Mark_Write(0u);

    return (uint8)(I2C_I2C_MSTR_NO_ERROR == status);
}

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
    ReadOneId("LIS WHO_AM_I", LIS3MDL_ADDR, LIS3MDL_WHO_AM_I, 0x3Du);
}

/* --- LIS3MDL (0x1C) --- */
static void LisInit(void)
{
    (void)I2cWriteReg8(LIS3MDL_ADDR, LIS3MDL_CTRL_REG2, 0x04u); /* SOFT_RST */
    CyDelay(10u);
    (void)I2cWriteReg8(LIS3MDL_ADDR, LIS3MDL_CTRL_REG1, 0x70u); /* UHP XY, 10 Гц */
    (void)I2cWriteReg8(LIS3MDL_ADDR, LIS3MDL_CTRL_REG2, 0x00u); /* +-4 gauss */
    (void)I2cWriteReg8(LIS3MDL_ADDR, LIS3MDL_CTRL_REG3, 0x00u); /* безперервний режим */
    (void)I2cWriteReg8(LIS3MDL_ADDR, LIS3MDL_CTRL_REG4, 0x0Cu); /* UHP Z */

    lisReady = 1u;
}

/*
 * Власна реалізація atan2(y, x) у сотих частках градуса [0 .. 35999].
 * Апроксимація atan(t) у градусах для |t| <= 1:
 * atan(t) ≈ t * (45 - (|t| - 1) * (14 + 3.83 * |t|)).
 */
static int32 Atan2Deg100(int32 y, int32 x)
{
    int32 absX = (x < 0) ? -x : x;
    int32 absY = (y < 0) ? -y : y;
    int32 t1000;
    int32 poly1000;
    int32 atanDeg100;
    int32 deg100;

    if ((absX == 0) && (absY == 0))
    {
        return 0;
    }

    while ((absX > 32767) || (absY > 32767))
    {
        absX >>= 1;
        absY >>= 1;
    }

    if (absY <= absX)
    {
        t1000 = (absY * 1000) / ((absX == 0) ? 1 : absX);
        poly1000 = 45000 - (((t1000 - 1000) * (14000 + ((3830 * t1000) / 1000))) / 1000);
        atanDeg100 = (t1000 * poly1000) / 1000;
    }
    else
    {
        t1000 = (absX * 1000) / ((absY == 0) ? 1 : absY);
        poly1000 = 45000 - (((t1000 - 1000) * (14000 + ((3830 * t1000) / 1000))) / 1000);
        atanDeg100 = 9000 - ((t1000 * poly1000) / 1000);
    }

    if (x >= 0)
    {
        deg100 = (y >= 0) ? atanDeg100 : (36000 - atanDeg100);
    }
    else
    {
        deg100 = (y >= 0) ? (18000 - atanDeg100) : (18000 + atanDeg100);
    }

    while (deg100 < 0)      { deg100 += 36000; }
    while (deg100 >= 36000) { deg100 -= 36000; }

    return deg100;
}

/* --- Варіант 11: Курс за магнітним полем LIS3MDL (100 кбіт/с) --- */
static void VariantTask(void)
{
    uint8 d[6];
    I2cResult res;
    int32 mx;
    int32 my;
    int32 mz;
    int32 headingDeg100;

    if (!lisReady)
    {
        return;
    }

    /* Burst-читання 6 байтів X/Y/Z з автоінкрементом (0x28 | 0x80 = 0xA8) */
    res = I2cReadReg(LIS3MDL_ADDR, (uint8)(LIS3MDL_OUT_X_L | 0x80u), d, 6u);
    if (res != I2C_RES_OK)
    {
        Print("LIS read error: ");
        Print(ResultName(res));
        Print("\r\n");
        return;
    }

    /* Чутливість +-4 gauss = 6842 LSB/gauss -> переводимо в мГс (mG) */
    mx = ((int32)S16Le(&d[0]) * 1000) / 6842;
    my = ((int32)S16Le(&d[2]) * 1000) / 6842;
    mz = ((int32)S16Le(&d[4]) * 1000) / 6842;

    headingDeg100 = Atan2Deg100(my, mx);

    Print("LIS mag [mG] ");
    PrintI32(mx);
    Print(" ");
    PrintI32(my);
    Print(" ");
    PrintI32(mz);
    Print(" | heading [deg] ");
    PrintFixed2(headingDeg100);
    Print("\r\n");
}

int main(void)
{
    CyGlobalIntEnable;

    Pin_Mark_Write(0u);
    SW_Tx_UART_Start();
    I2C_Start();

    Print("\r\n=== Lab_3 I2C Variant 11 ===\r\n");
    ScanBus();
    ReadIds();
    LisInit();

    for (;;)
    {
        VariantTask();
        CyDelay(500u);
    }
}