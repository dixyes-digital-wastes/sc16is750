// SPDX-License-Identifier: AGPL-3.0-or-later
//
// sc16is750_logic.h — OS-independent pure-C11 hardware protocol & math for NXP SC16IS750 UART
//

#ifndef SC16IS750_LOGIC_H
#define SC16IS750_LOGIC_H

#ifdef _KERNEL_MODE
#ifndef PLAT_KERNEL_STDINT_DEFINED
#define PLAT_KERNEL_STDINT_DEFINED
typedef INT8   int8_t;
typedef UINT8  uint8_t;
typedef INT16  int16_t;
typedef UINT16 uint16_t;
typedef INT32  int32_t;
typedef UINT32 uint32_t;
typedef INT64  int64_t;
typedef UINT64 uint64_t;
#ifndef _INTPTR_T_DEFINED
#define _INTPTR_T_DEFINED
typedef LONG_PTR intptr_t;
#endif
#ifndef _UINTPTR_T_DEFINED
#define _UINTPTR_T_DEFINED
typedef ULONG_PTR uintptr_t;
#endif
#ifndef _SIZE_T_DEFINED
#define _SIZE_T_DEFINED
typedef SIZE_T size_t;
#endif
#ifndef INT32_MIN
#define INT32_MIN   (-2147483647 - 1)
#endif
#ifndef INT32_MAX
#define INT32_MAX   2147483647
#endif
#ifndef UINT32_MAX
#define UINT32_MAX  0xFFFFFFFFu
#endif
#ifndef INT64_MIN
#define INT64_MIN   (-9223372036854775807LL - 1)
#endif
#ifndef INT64_MAX
#define INT64_MAX   9223372036854775807LL
#endif
#ifndef UINT64_MAX
#define UINT64_MAX  0xFFFFFFFFFFFFFFFFULL
#endif
#if !defined(__cplusplus) && !defined(bool) && !defined(__bool_true_false_are_defined) && (!defined(__STDC_VERSION__) || __STDC_VERSION__ < 202311L)
#define bool  _Bool
#define true  1
#define false 0
#define __bool_true_false_are_defined 1
#endif
#endif
#else
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

//
// Hardware constants
//
#define SC16IS750_FIFO_SIZE                 64u
#define SC16IS750_DEFAULT_I2C_CLOCK_HZ      24000000u
#define SC16IS750_DEFAULT_SPI_CLOCK_HZ      64000000u
#define SC16IS750_DEFAULT_BAUD_RATE         115200u
#define SC16IS750_DIVISOR_MIN               1u
#define SC16IS750_DIVISOR_MAX               65535u

//
// NXP SC16IS750 / SC16IS752 register indices (4-bit address in subaddress bits [6:3])
// Note: per NXP SC16IS740/750/760 datasheet Table 10:
//   0x0E = IOControl (SRESET = bit 3)
//   0x0F = EFCR (9-bit, RXDISABLE, TXDISABLE, Auto RS-485 RTS)
//
#define SC16IS750_REG_RHR                   0x00u   // Read  (LCR[7]=0)
#define SC16IS750_REG_THR                   0x00u   // Write (LCR[7]=0)
#define SC16IS750_REG_DLL                   0x00u   // R/W   (LCR[7]=1, LCR!=0xBF)
#define SC16IS750_REG_IER                   0x01u   // R/W   (LCR[7]=0)
#define SC16IS750_REG_DLH                   0x01u   // R/W   (LCR[7]=1, LCR!=0xBF)
#define SC16IS750_REG_IIR                   0x02u   // Read  (LCR[7]=0)
#define SC16IS750_REG_FCR                   0x02u   // Write (LCR[7]=0)
#define SC16IS750_REG_EFR                   0x02u   // R/W   (LCR==0xBF)
#define SC16IS750_REG_LCR                   0x03u   // R/W
#define SC16IS750_REG_MCR                   0x04u   // R/W   (LCR!=0xBF)
#define SC16IS750_REG_XON1                  0x04u   // R/W   (LCR==0xBF)
#define SC16IS750_REG_LSR                   0x05u   // Read  (LCR!=0xBF)
#define SC16IS750_REG_XON2                  0x05u   // R/W   (LCR==0xBF)
#define SC16IS750_REG_MSR                   0x06u   // Read  (LCR!=0xBF, TCR_TLR=0)
#define SC16IS750_REG_TCR                   0x06u   // R/W   (EFR[4]=1, MCR[2]=1)
#define SC16IS750_REG_XOFF1                 0x06u   // R/W   (LCR==0xBF)
#define SC16IS750_REG_SPR                   0x07u   // R/W   (LCR!=0xBF, TCR_TLR=0)
#define SC16IS750_REG_TLR                   0x07u   // R/W   (EFR[4]=1, MCR[2]=1)
#define SC16IS750_REG_XOFF2                 0x07u   // R/W   (LCR==0xBF)
#define SC16IS750_REG_TXLVL                 0x08u   // Read  (0..64 free TX FIFO slots)
#define SC16IS750_REG_RXLVL                 0x09u   // Read  (0..64 pending RX FIFO bytes)
#define SC16IS750_REG_IODIR                 0x0Au   // R/W
#define SC16IS750_REG_IOSTATE               0x0Bu   // R/W
#define SC16IS750_REG_IOINTENA              0x0Cu   // R/W
#define SC16IS750_REG_IOCONTROL             0x0Eu   // R/W
#define SC16IS750_REG_EFCR                  0x0Fu   // R/W

//
// IER bit definitions
//
#define SC16IS750_IER_RHR                   0x01u
#define SC16IS750_IER_THR                   0x02u
#define SC16IS750_IER_RLS                   0x04u
#define SC16IS750_IER_MSR                   0x08u
#define SC16IS750_IER_SLEEP                 0x10u
#define SC16IS750_IER_XOFF                  0x20u
#define SC16IS750_IER_RTS                   0x40u
#define SC16IS750_IER_CTS                   0x80u

//
// IIR bit definitions
//
#define SC16IS750_IIR_NO_INT_BIT            0x01u
#define SC16IS750_IIR_ID_MASK               0x3Fu
#define SC16IS750_IIR_FIFO_ENABLED_MASK     0xC0u
#define SC16IS750_IIR_CODE_MSR              0x00u
#define SC16IS750_IIR_CODE_THR              0x02u
#define SC16IS750_IIR_CODE_RHR              0x04u
#define SC16IS750_IIR_CODE_RLS              0x06u
#define SC16IS750_IIR_CODE_RTO              0x0Cu
#define SC16IS750_IIR_CODE_XOFF             0x10u
#define SC16IS750_IIR_CODE_CTS_RTS          0x20u
#define SC16IS750_IIR_CODE_IO_PIN           0x30u

//
// FCR bit definitions
//
#define SC16IS750_FCR_FIFO_EN               0x01u
#define SC16IS750_FCR_RX_RESET              0x02u
#define SC16IS750_FCR_TX_RESET              0x04u
#define SC16IS750_FCR_TX_TRIG_SHIFT         4u
#define SC16IS750_FCR_TX_TRIG_MASK          0x30u
#define SC16IS750_FCR_RX_TRIG_SHIFT         6u
#define SC16IS750_FCR_RX_TRIG_MASK          0xC0u

// FCR trigger codes (2-bit fields)
#define SC16IS750_FCR_RX_TRIG_8             0u
#define SC16IS750_FCR_RX_TRIG_16            1u
#define SC16IS750_FCR_RX_TRIG_56            2u
#define SC16IS750_FCR_RX_TRIG_60            3u

#define SC16IS750_FCR_TX_TRIG_8             0u
#define SC16IS750_FCR_TX_TRIG_16            1u
#define SC16IS750_FCR_TX_TRIG_32            2u
#define SC16IS750_FCR_TX_TRIG_56            3u

//
// EFR bit definitions (accessible when LCR == 0xBF)
//
#define SC16IS750_EFR_ENHANCED_EN           0x10u
#define SC16IS750_EFR_SPECIAL_CHAR          0x20u
#define SC16IS750_EFR_AUTO_RTS              0x40u
#define SC16IS750_EFR_AUTO_CTS              0x80u

//
// LCR bit definitions
//
#define SC16IS750_LCR_WLEN_5                0x00u
#define SC16IS750_LCR_WLEN_6                0x01u
#define SC16IS750_LCR_WLEN_7                0x02u
#define SC16IS750_LCR_WLEN_8                0x03u
#define SC16IS750_LCR_STOP_2                0x04u
#define SC16IS750_LCR_PARITY_EN             0x08u
#define SC16IS750_LCR_EVEN_PARITY           0x10u
#define SC16IS750_LCR_FORCE_PARITY          0x20u
#define SC16IS750_LCR_SET_BREAK             0x40u
#define SC16IS750_LCR_DLAB                  0x80u
#define SC16IS750_LCR_ENHANCED_UNLOCK       0xBFu

//
// MCR bit definitions
//
#define SC16IS750_MCR_DTR                   0x01u
#define SC16IS750_MCR_RTS                   0x02u
#define SC16IS750_MCR_TCR_TLR_EN            0x04u
#define SC16IS750_MCR_LOOPBACK              0x10u
#define SC16IS750_MCR_XON_ANY               0x20u
#define SC16IS750_MCR_IRDA_EN               0x40u
#define SC16IS750_MCR_CLK_DIV4              0x80u

//
// TCR bit definitions (accessible when EFR[4]=1 and MCR[2]=1)
// Per NXP SC16IS750 datasheet §8.11:
//   bits [7:4] = RX FIFO resume trigger level (0..15, in multiples of 4 bytes)
//   bits [3:0] = RX FIFO halt trigger level (0..15, in multiples of 4 bytes)
//   hardware requires TCR[3:0] > TCR[7:4] (halt > resume)
//
#define SC16IS750_TCR_MAX_LEVEL             15u
#define SC16IS750_TCR_RESUME_SHIFT          4u
#define SC16IS750_TCR_HALT_MASK             0x0Fu
#define SC16IS750_TCR_DEFAULT_RESUME_LEVELS 4u      // 4 * 4 = 16 bytes
#define SC16IS750_TCR_DEFAULT_HALT_LEVELS   12u     // 12 * 4 = 48 bytes
#define SC16IS750_TCR_DEFAULT               0x4Cu   // resume=16B (0x4), halt=48B (0xC)

//
// LSR bit definitions
//
#define SC16IS750_LSR_DR                    0x01u
#define SC16IS750_LSR_OE                    0x02u
#define SC16IS750_LSR_PE                    0x04u
#define SC16IS750_LSR_FE                    0x08u
#define SC16IS750_LSR_BI                    0x10u
#define SC16IS750_LSR_THRE                  0x20u
#define SC16IS750_LSR_TEMT                  0x40u
#define SC16IS750_LSR_FIFO_ERR              0x80u

//
// MSR bit definitions
//
#define SC16IS750_MSR_DCTS                  0x01u
#define SC16IS750_MSR_DDSR                  0x02u
#define SC16IS750_MSR_TERI                  0x04u
#define SC16IS750_MSR_DDCD                  0x08u
#define SC16IS750_MSR_CTS                   0x10u
#define SC16IS750_MSR_DSR                   0x20u
#define SC16IS750_MSR_RI                    0x40u
#define SC16IS750_MSR_DCD                   0x80u
#define SC16IS750_MSR_STATE_MASK            0xF0u

//
// IOCONTROL (0x0E) & EFCR (0x0F) bit definitions
//
#define SC16IS750_IOCONTROL_LATCH           0x01u
#define SC16IS750_IOCONTROL_MODEM_A         0x02u
#define SC16IS750_IOCONTROL_MODEM_B         0x04u
#define SC16IS750_IOCONTROL_SRESET          0x08u

#define SC16IS750_EFCR_MODE_9BIT            0x01u
#define SC16IS750_EFCR_RX_DISABLE           0x02u
#define SC16IS750_EFCR_TX_DISABLE           0x04u
#define SC16IS750_EFCR_AUTO_RS485_RTS       0x10u
#define SC16IS750_EFCR_RTS_INVERT           0x20u
#define SC16IS750_EFCR_IRDA_FAST            0x80u

//
// Line control values matching Windows ntddser.h (STOP_BIT_* / *_PARITY)
//
#define SC16IS750_STOP_1                    0u
#define SC16IS750_STOP_1_5                  1u
#define SC16IS750_STOP_2                    2u

#define SC16IS750_PARITY_NONE               0u
#define SC16IS750_PARITY_ODD                1u
#define SC16IS750_PARITY_EVEN               2u
#define SC16IS750_PARITY_MARK               3u
#define SC16IS750_PARITY_SPACE              4u

//
// Windows SERIAL_ERROR_* and SERIAL_EV_* compatible bitmasks
//
#define SC16IS750_SERIAL_ERROR_BREAK        0x00000001u
#define SC16IS750_SERIAL_ERROR_FRAMING      0x00000002u
#define SC16IS750_SERIAL_ERROR_OVERRUN      0x00000004u
#define SC16IS750_SERIAL_ERROR_QUEUEOVERRUN 0x00000008u
#define SC16IS750_SERIAL_ERROR_PARITY       0x00000010u

#define SC16IS750_SERIAL_EV_RXCHAR          0x0001u
#define SC16IS750_SERIAL_EV_TXEMPTY         0x0004u
#define SC16IS750_SERIAL_EV_CTS             0x0008u
#define SC16IS750_SERIAL_EV_DSR             0x0010u
#define SC16IS750_SERIAL_EV_RLSD            0x0020u
#define SC16IS750_SERIAL_EV_BREAK           0x0040u
#define SC16IS750_SERIAL_EV_ERR             0x0080u
#define SC16IS750_SERIAL_EV_RING            0x0100u

//
// Windows SERIAL_HANDFLOW compatible masks
//
#define SC16IS750_HF_DTR_MASK               0x00000003u
#define SC16IS750_HF_DTR_CONTROL            0x00000001u
#define SC16IS750_HF_DTR_HANDSHAKE          0x00000002u
#define SC16IS750_HF_CTS_HANDSHAKE          0x00000008u
#define SC16IS750_HF_CONTROL_INVALID        0x7FFFFF84u
#define SC16IS750_HF_RTS_MASK               0x000000C0u
#define SC16IS750_HF_RTS_CONTROL            0x00000040u
#define SC16IS750_HF_RTS_HANDSHAKE          0x00000080u
#define SC16IS750_HF_TRANSMIT_TOGGLE        0x000000C0u
#define SC16IS750_HF_FLOW_INVALID           0x7FFFFF20u

typedef enum _SC16IS750_BUS_TYPE {
    Sc16is750BusUnknown = 0,
    Sc16is750BusI2c     = 1,
    Sc16is750BusSpi     = 2
} SC16IS750_BUS_TYPE;

typedef enum _SC16IS750_INT_SOURCE {
    Sc16is750IntNone = 0,
    Sc16is750IntRls,
    Sc16is750IntRhr,
    Sc16is750IntRto,
    Sc16is750IntThr,
    Sc16is750IntMsr,
    Sc16is750IntIoPin,
    Sc16is750IntXoff,
    Sc16is750IntCtsRts,
    Sc16is750IntUnknown
} SC16IS750_INT_SOURCE;

typedef struct _SC16IS750_BAUD_CONFIG {
    uint16_t divisor;       // 1..65535
    uint8_t  dll;           // divisor & 0xFF
    uint8_t  dlh;           // (divisor >> 8) & 0xFF
    uint8_t  prescaler;     // 1 (MCR[7]=0) or 4 (MCR[7]=1)
    bool     useDiv4;       // true if MCR[7] must be set
    uint32_t actualBaud;    // resulting baud rate (rounded Hz)
} SC16IS750_BAUD_CONFIG;

typedef struct _SC16IS750_HANDFLOW_PLAN {
    bool autoCts;
    bool autoRts;
    bool dtrActive;
    bool rtsActive;
} SC16IS750_HANDFLOW_PLAN;

//
// Default crystal frequency fallback for a given SPB transport
//
static inline uint32_t
Sc16is750DefaultClockHz(SC16IS750_BUS_TYPE busType)
{
    if (busType == Sc16is750BusSpi) {
        return SC16IS750_DEFAULT_SPI_CLOCK_HZ;
    }
    return SC16IS750_DEFAULT_I2C_CLOCK_HZ;
}

//
// Subaddress byte framing for I2C and SPI transports
//   I2C: [0 | reg[3:0] | ch[1:0] | 0]
//   SPI: [R/!W | reg[3:0] | ch[1:0] | 0]
//
static inline uint8_t
Sc16is750EncodeI2cSubaddr(uint8_t reg, uint8_t channel)
{
    return (uint8_t)(((uint32_t)(reg & 0x0Fu) << 3) | ((uint32_t)(channel & 0x03u) << 1));
}

static inline uint8_t
Sc16is750EncodeSpiSubaddr(uint8_t reg, uint8_t channel, bool isRead)
{
    return (uint8_t)((isRead ? 0x80u : 0x00u) |
                     ((uint32_t)(reg & 0x0Fu) << 3) |
                     ((uint32_t)(channel & 0x03u) << 1));
}

static inline uint8_t
Sc16is750EncodeSubaddr(SC16IS750_BUS_TYPE busType, uint8_t reg, uint8_t channel, bool isRead)
{
    if (busType == Sc16is750BusSpi) {
        return Sc16is750EncodeSpiSubaddr(reg, channel, isRead);
    }
    return Sc16is750EncodeI2cSubaddr(reg, channel);
}

//
// Compute optimal baud divisor and prescaler (/1 vs /4) for SC16IS750.
// Chooses (prescaler, divisor) in {1, 4} x [1..65535] minimizing relative frequency error
// (tie-break: prefer prescaler=1). Rejects zero clock/baud or out-of-range rates.
//
static inline bool
Sc16is750ComputeBaud(
    uint32_t xtalHz,
    uint32_t baudRate,
    SC16IS750_BAUD_CONFIG *outCfg
)
{
    static const uint8_t kPrescalers[2] = { 1u, 4u };
    bool found = false;
    uint8_t bestPrescaler = 1u;
    uint16_t bestDivisor = 1u;
    uint64_t bestErrNum = 0u;
    uint64_t bestErrDen = 1u;
    uint32_t bestActual = 0u;
    size_t pIdx;

    if (outCfg == NULL || xtalHz == 0u || baudRate == 0u) {
        return false;
    }

    // Cannot exceed maximum hardware rate (prescaler=1, divisor=1 -> xtalHz / 16).
    if ((uint64_t)baudRate * 16u > (uint64_t)xtalHz) {
        return false;
    }

    for (pIdx = 0u; pIdx < 2u; pIdx++) {
        uint8_t prescaler = kPrescalers[pIdx];
        uint64_t denom = (uint64_t)prescaler * 16u * (uint64_t)baudRate;
        uint64_t divFloor;
        uint64_t candidates[2];
        size_t cIdx;

        // Skip prescaler if requested baud exceeds max rate for this prescaler.
        if (denom > (uint64_t)xtalHz) {
            continue;
        }

        divFloor = (uint64_t)xtalHz / denom;
        candidates[0] = divFloor;
        candidates[1] = divFloor + 1u;

        for (cIdx = 0u; cIdx < 2u; cIdx++) {
            uint64_t div = candidates[cIdx];
            uint64_t product;
            uint64_t target;
            uint64_t errNum;
            uint64_t errDen;
            uint32_t actual;

            if (div < SC16IS750_DIVISOR_MIN || div > SC16IS750_DIVISOR_MAX) {
                continue;
            }

            // Relative error: |xtalHz / product - baudRate| / baudRate
            //               = |xtalHz - baudRate * product| / (baudRate * product)
            // Since baudRate is constant across candidates, compare errNum / product.
            product = (uint64_t)prescaler * 16u * div;
            target = (uint64_t)baudRate * product;
            errNum = (target >= (uint64_t)xtalHz)
                         ? (target - (uint64_t)xtalHz)
                         : ((uint64_t)xtalHz - target);
            errDen = product;
            actual = (uint32_t)(((uint64_t)xtalHz + (product / 2u)) / product);

            if (!found || (errNum * bestErrDen < bestErrNum * errDen)) {
                found = true;
                bestPrescaler = prescaler;
                bestDivisor = (uint16_t)div;
                bestErrNum = errNum;
                bestErrDen = errDen;
                bestActual = actual;
            }
        }
    }

    if (!found) {
        return false;
    }

    outCfg->divisor = bestDivisor;
    outCfg->dll = (uint8_t)(bestDivisor & 0xFFu);
    outCfg->dlh = (uint8_t)((bestDivisor >> 8) & 0xFFu);
    outCfg->prescaler = bestPrescaler;
    outCfg->useDiv4 = (bestPrescaler == 4u);
    outCfg->actualBaud = bestActual;
    return true;
}

//
// Encode Line Control Register (LCR) from data bits, stop bits, parity, and break state.
// Enforces 16550/SC16IS750 hardware rules:
//   - wordLength in {5, 6, 7, 8}
//   - 1.5 stop bits valid ONLY with 5-bit word length
//   - 2 stop bits valid ONLY with 6/7/8-bit word length
//   - parity in {NONE, ODD, EVEN, MARK, SPACE}
//
static inline bool
Sc16is750BuildLcr(
    uint8_t wordLength,
    uint8_t stopBits,
    uint8_t parity,
    bool setBreak,
    uint8_t *outLcr
)
{
    uint8_t lcr = 0u;

    if (outLcr == NULL) {
        return false;
    }

    switch (wordLength) {
    case 5u:
        lcr |= SC16IS750_LCR_WLEN_5;
        break;
    case 6u:
        lcr |= SC16IS750_LCR_WLEN_6;
        break;
    case 7u:
        lcr |= SC16IS750_LCR_WLEN_7;
        break;
    case 8u:
        lcr |= SC16IS750_LCR_WLEN_8;
        break;
    default:
        return false;
    }

    switch (stopBits) {
    case SC16IS750_STOP_1:
        break;
    case SC16IS750_STOP_1_5:
        if (wordLength != 5u) {
            return false;
        }
        lcr |= SC16IS750_LCR_STOP_2;
        break;
    case SC16IS750_STOP_2:
        if (wordLength == 5u) {
            return false;
        }
        lcr |= SC16IS750_LCR_STOP_2;
        break;
    default:
        return false;
    }

    switch (parity) {
    case SC16IS750_PARITY_NONE:
        break;
    case SC16IS750_PARITY_ODD:
        lcr |= SC16IS750_LCR_PARITY_EN;
        break;
    case SC16IS750_PARITY_EVEN:
        lcr |= (SC16IS750_LCR_PARITY_EN | SC16IS750_LCR_EVEN_PARITY);
        break;
    case SC16IS750_PARITY_MARK:
        lcr |= (SC16IS750_LCR_PARITY_EN | SC16IS750_LCR_FORCE_PARITY);
        break;
    case SC16IS750_PARITY_SPACE:
        lcr |= (SC16IS750_LCR_PARITY_EN | SC16IS750_LCR_EVEN_PARITY | SC16IS750_LCR_FORCE_PARITY);
        break;
    default:
        return false;
    }

    if (setBreak) {
        lcr |= SC16IS750_LCR_SET_BREAK;
    }

    *outLcr = lcr;
    return true;
}

//
// Classify SC16IS750 Interrupt Identification Register (IIR)
//
static inline SC16IS750_INT_SOURCE
Sc16is750DecodeIir(uint8_t iir)
{
    if ((iir & SC16IS750_IIR_NO_INT_BIT) != 0u) {
        return Sc16is750IntNone;
    }

    switch (iir & SC16IS750_IIR_ID_MASK) {
    case SC16IS750_IIR_CODE_RLS:
        return Sc16is750IntRls;
    case SC16IS750_IIR_CODE_RHR:
        return Sc16is750IntRhr;
    case SC16IS750_IIR_CODE_RTO:
        return Sc16is750IntRto;
    case SC16IS750_IIR_CODE_THR:
        return Sc16is750IntThr;
    case SC16IS750_IIR_CODE_MSR:
        return Sc16is750IntMsr;
    case SC16IS750_IIR_CODE_IO_PIN:
        return Sc16is750IntIoPin;
    case SC16IS750_IIR_CODE_XOFF:
        return Sc16is750IntXoff;
    case SC16IS750_IIR_CODE_CTS_RTS:
        return Sc16is750IntCtsRts;
    default:
        return Sc16is750IntUnknown;
    }
}

static inline bool
Sc16is750IirIsFifoEnabled(uint8_t iir)
{
    return (iir & SC16IS750_IIR_FIFO_ENABLED_MASK) == SC16IS750_IIR_FIFO_ENABLED_MASK;
}

//
// Map LSR error bits to Windows SERIAL_ERROR_* bitmask
//
static inline uint32_t
Sc16is750LsrToSerialErrors(uint8_t lsr)
{
    uint32_t errors = 0u;

    if ((lsr & SC16IS750_LSR_OE) != 0u) {
        errors |= SC16IS750_SERIAL_ERROR_OVERRUN;
    }
    if ((lsr & SC16IS750_LSR_PE) != 0u) {
        errors |= SC16IS750_SERIAL_ERROR_PARITY;
    }
    if ((lsr & SC16IS750_LSR_FE) != 0u) {
        errors |= SC16IS750_SERIAL_ERROR_FRAMING;
    }
    if ((lsr & SC16IS750_LSR_BI) != 0u) {
        errors |= SC16IS750_SERIAL_ERROR_BREAK;
    }

    return errors;
}

//
// Map LSR error/break bits to Windows SERIAL_EV_* wait events
//
static inline uint32_t
Sc16is750LsrToWaitEvents(uint8_t lsr)
{
    uint32_t events = 0u;

    if ((lsr & (SC16IS750_LSR_OE | SC16IS750_LSR_PE | SC16IS750_LSR_FE)) != 0u) {
        events |= SC16IS750_SERIAL_EV_ERR;
    }
    if ((lsr & SC16IS750_LSR_BI) != 0u) {
        events |= SC16IS750_SERIAL_EV_BREAK;
    }

    return events;
}

//
// Map MSR delta bits to Windows SERIAL_EV_* wait events
//
static inline uint32_t
Sc16is750MsrToWaitEvents(uint8_t msr)
{
    uint32_t events = 0u;

    if ((msr & SC16IS750_MSR_DCTS) != 0u) {
        events |= SC16IS750_SERIAL_EV_CTS;
    }
    if ((msr & SC16IS750_MSR_DDSR) != 0u) {
        events |= SC16IS750_SERIAL_EV_DSR;
    }
    if ((msr & SC16IS750_MSR_TERI) != 0u) {
        events |= SC16IS750_SERIAL_EV_RING;
    }
    if ((msr & SC16IS750_MSR_DDCD) != 0u) {
        events |= SC16IS750_SERIAL_EV_RLSD;
    }

    return events;
}

//
// Extract modem input pin state (CTS/DSR/RI/DCD) matching SERIAL_*_STATE flags
//
static inline uint32_t
Sc16is750MsrToModemStatus(uint8_t msr)
{
    return (uint32_t)(msr & SC16IS750_MSR_STATE_MASK);
}

//
// Register builders for FCR, IER, MCR, EFR
//
static inline uint8_t
Sc16is750BuildFcr(
    bool enableFifo,
    bool resetRx,
    bool resetTx,
    uint8_t rxTriggerCode,
    uint8_t txTriggerCode
)
{
    uint8_t fcr = 0u;

    if (enableFifo) {
        fcr |= SC16IS750_FCR_FIFO_EN;
        fcr |= (uint8_t)(((uint32_t)(rxTriggerCode & 0x03u)) << SC16IS750_FCR_RX_TRIG_SHIFT);
        fcr |= (uint8_t)(((uint32_t)(txTriggerCode & 0x03u)) << SC16IS750_FCR_TX_TRIG_SHIFT);
    }
    if (resetRx) {
        fcr |= SC16IS750_FCR_RX_RESET;
    }
    if (resetTx) {
        fcr |= SC16IS750_FCR_TX_RESET;
    }

    return fcr;
}

static inline uint8_t
Sc16is750BuildIer(
    bool rxReady,
    bool txEmpty,
    bool rxLineStatus,
    bool modemStatus,
    bool sleepMode
)
{
    uint8_t ier = 0u;

    if (rxReady) {
        ier |= SC16IS750_IER_RHR;
    }
    if (txEmpty) {
        ier |= SC16IS750_IER_THR;
    }
    if (rxLineStatus) {
        ier |= SC16IS750_IER_RLS;
    }
    if (modemStatus) {
        ier |= SC16IS750_IER_MSR;
    }
    if (sleepMode) {
        ier |= SC16IS750_IER_SLEEP;
    }

    return ier;
}

static inline uint8_t
Sc16is750BuildMcr(
    bool dtr,
    bool rts,
    bool loopback,
    bool div4Prescaler,
    bool tcrTlrEnable
)
{
    uint8_t mcr = 0u;

    if (dtr) {
        mcr |= SC16IS750_MCR_DTR;
    }
    if (rts) {
        mcr |= SC16IS750_MCR_RTS;
    }
    if (tcrTlrEnable) {
        mcr |= SC16IS750_MCR_TCR_TLR_EN;
    }
    if (loopback) {
        mcr |= SC16IS750_MCR_LOOPBACK;
    }
    if (div4Prescaler) {
        mcr |= SC16IS750_MCR_CLK_DIV4;
    }

    return mcr;
}

static inline uint8_t
Sc16is750BuildEfr(bool enhancedEnable, bool autoRts, bool autoCts)
{
    uint8_t efr = 0u;

    if (enhancedEnable) {
        efr |= SC16IS750_EFR_ENHANCED_EN;
    }
    if (autoRts) {
        efr |= SC16IS750_EFR_AUTO_RTS;
    }
    if (autoCts) {
        efr |= SC16IS750_EFR_AUTO_CTS;
    }

    return efr;
}

//
// Encode Transmission Control Register (TCR) for Auto-RTS hardware flow control.
// Validates resumeLevels <= 15, haltLevels <= 15, and haltLevels > resumeLevels
// per NXP SC16IS750 datasheet §8.11 (each unit represents 4 bytes in RX FIFO).
//
static inline bool
Sc16is750BuildTcr(
    uint8_t resumeLevels,
    uint8_t haltLevels,
    uint8_t *outTcr
)
{
    if (outTcr == NULL) {
        return false;
    }

    if (resumeLevels > SC16IS750_TCR_MAX_LEVEL ||
        haltLevels > SC16IS750_TCR_MAX_LEVEL ||
        haltLevels <= resumeLevels) {
        return false;
    }

    *outTcr = (uint8_t)(((uint32_t)resumeLevels << SC16IS750_TCR_RESUME_SHIFT) |
                        ((uint32_t)haltLevels & SC16IS750_TCR_HALT_MASK));
    return true;
}

//
// Validate & translate Windows SERIAL_HANDFLOW fields into SC16IS750 hardware settings
//
static inline bool
Sc16is750PlanHandflow(
    uint32_t controlHandShake,
    uint32_t flowReplace,
    SC16IS750_HANDFLOW_PLAN *outPlan
)
{
    uint32_t dtrMode;
    uint32_t rtsMode;

    if (outPlan == NULL) {
        return false;
    }

    if ((controlHandShake & SC16IS750_HF_CONTROL_INVALID) != 0u ||
        (flowReplace & SC16IS750_HF_FLOW_INVALID) != 0u) {
        return false;
    }

    dtrMode = controlHandShake & SC16IS750_HF_DTR_MASK;
    if (dtrMode == SC16IS750_HF_DTR_MASK) {
        // Invalid combined DTR_CONTROL | DTR_HANDSHAKE
        return false;
    }

    rtsMode = flowReplace & SC16IS750_HF_RTS_MASK;

    outPlan->autoCts = (controlHandShake & SC16IS750_HF_CTS_HANDSHAKE) != 0u;
    outPlan->autoRts = (rtsMode == SC16IS750_HF_RTS_HANDSHAKE);
    outPlan->dtrActive = (dtrMode == SC16IS750_HF_DTR_CONTROL ||
                          dtrMode == SC16IS750_HF_DTR_HANDSHAKE);
    outPlan->rtsActive = (rtsMode == SC16IS750_HF_RTS_CONTROL ||
                          rtsMode == SC16IS750_HF_RTS_HANDSHAKE);
    return true;
}

//
// Clamp raw TXLVL/RXLVL register reading to [0..64] and plan a safe single-burst transfer size
//
static inline uint8_t
Sc16is750ClampFifoLevel(uint8_t rawLevel)
{
    return (rawLevel > SC16IS750_FIFO_SIZE) ? (uint8_t)SC16IS750_FIFO_SIZE : rawLevel;
}

static inline uint32_t
Sc16is750PlanFifoBurst(uint32_t requestedBytes, uint8_t availLevel)
{
    uint32_t cap = (uint32_t)Sc16is750ClampFifoLevel(availLevel);
    return (requestedBytes < cap) ? requestedBytes : cap;
}

//
// Power-of-2 shadow ring buffer (1024 B) for non-blocking SerCx2 PIO at <= DISPATCH_LEVEL
//
#define SC16IS750_RING_CAPACITY             1024u
#define SC16IS750_RING_MASK                 (SC16IS750_RING_CAPACITY - 1u)

typedef struct _SC16IS750_RING_BUFFER {
    uint32_t head;
    uint32_t tail;
    uint32_t count;
    uint8_t  data[SC16IS750_RING_CAPACITY];
} SC16IS750_RING_BUFFER, Sc16is750RingBuffer;

static inline void
Sc16is750RingInit(Sc16is750RingBuffer *rb)
{
    if (rb == NULL) {
        return;
    }
    rb->head = 0u;
    rb->tail = 0u;
    rb->count = 0u;
}

static inline void
Sc16is750RingClear(Sc16is750RingBuffer *rb)
{
    Sc16is750RingInit(rb);
}

static inline uint32_t
Sc16is750RingCount(const Sc16is750RingBuffer *rb)
{
    if (rb == NULL) {
        return 0u;
    }
    return (rb->count > SC16IS750_RING_CAPACITY) ? SC16IS750_RING_CAPACITY : rb->count;
}

static inline uint32_t
Sc16is750RingFree(const Sc16is750RingBuffer *rb)
{
    if (rb == NULL) {
        return 0u;
    }
    return SC16IS750_RING_CAPACITY - Sc16is750RingCount(rb);
}

static inline bool
Sc16is750RingIsEmpty(const Sc16is750RingBuffer *rb)
{
    return Sc16is750RingCount(rb) == 0u;
}

static inline bool
Sc16is750RingIsFull(const Sc16is750RingBuffer *rb)
{
    return Sc16is750RingFree(rb) == 0u;
}

static inline uint32_t
Sc16is750RingPush(
    Sc16is750RingBuffer *rb,
    const uint8_t *src,
    uint32_t len
)
{
    uint32_t freeSpace;
    uint32_t toWrite;
    uint32_t idx;

    if (rb == NULL || src == NULL || len == 0u) {
        return 0u;
    }

    freeSpace = Sc16is750RingFree(rb);
    toWrite = (len < freeSpace) ? len : freeSpace;

    for (idx = 0u; idx < toWrite; idx++) {
        rb->data[rb->tail & SC16IS750_RING_MASK] = src[idx];
        rb->tail = (rb->tail + 1u) & SC16IS750_RING_MASK;
    }
    rb->count += toWrite;
    return toWrite;
}

static inline uint32_t
Sc16is750RingPop(
    Sc16is750RingBuffer *rb,
    uint8_t *dst,
    uint32_t len
)
{
    uint32_t avail;
    uint32_t toRead;
    uint32_t idx;

    if (rb == NULL || dst == NULL || len == 0u) {
        return 0u;
    }

    avail = Sc16is750RingCount(rb);
    toRead = (len < avail) ? len : avail;

    for (idx = 0u; idx < toRead; idx++) {
        dst[idx] = rb->data[rb->head & SC16IS750_RING_MASK];
        rb->head = (rb->head + 1u) & SC16IS750_RING_MASK;
    }
    rb->count -= toRead;
    return toRead;
}

//
// Validate a Windows Ports class PortName (UTF-16 code units, e.g. L"COM2").
// Accepts 1..31 characters strictly in [A-Za-z0-9_-].
//
#define SC16IS750_PORT_NAME_MAX_CHARS       31u

static inline bool
Sc16is750ValidatePortNameW(
    const uint16_t *chars,
    size_t charCount
)
{
    size_t idx;

    if (chars == NULL || charCount == 0u || charCount > SC16IS750_PORT_NAME_MAX_CHARS) {
        return false;
    }

    for (idx = 0u; idx < charCount; idx++) {
        uint16_t ch = chars[idx];
        bool isUpper = (ch >= (uint16_t)'A' && ch <= (uint16_t)'Z');
        bool isLower = (ch >= (uint16_t)'a' && ch <= (uint16_t)'z');
        bool isDigit = (ch >= (uint16_t)'0' && ch <= (uint16_t)'9');
        bool isPunct = (ch == (uint16_t)'_' || ch == (uint16_t)'-');

        if (!isUpper && !isLower && !isDigit && !isPunct) {
            return false;
        }
    }

    return true;
}

#ifdef __cplusplus
}
#endif

#endif // SC16IS750_LOGIC_H
