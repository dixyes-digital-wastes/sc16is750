// SPDX-License-Identifier: AGPL-3.0-or-later
//
// test_sc16is750.c — Unit tests for SC16IS750 UART pure-C11 hardware logic
//

#include "test_framework.h"
#include "sc16is750_logic.h"

static void
TestRegisterIndicesAndConstants(void)
{
    ASSERT_EQ(SC16IS750_REG_RHR, 0x00u);
    ASSERT_EQ(SC16IS750_REG_THR, 0x00u);
    ASSERT_EQ(SC16IS750_REG_DLL, 0x00u);
    ASSERT_EQ(SC16IS750_REG_IER, 0x01u);
    ASSERT_EQ(SC16IS750_REG_DLH, 0x01u);
    ASSERT_EQ(SC16IS750_REG_IIR, 0x02u);
    ASSERT_EQ(SC16IS750_REG_FCR, 0x02u);
    ASSERT_EQ(SC16IS750_REG_EFR, 0x02u);
    ASSERT_EQ(SC16IS750_REG_LCR, 0x03u);
    ASSERT_EQ(SC16IS750_REG_MCR, 0x04u);
    ASSERT_EQ(SC16IS750_REG_LSR, 0x05u);
    ASSERT_EQ(SC16IS750_REG_MSR, 0x06u);
    ASSERT_EQ(SC16IS750_REG_SPR, 0x07u);
    ASSERT_EQ(SC16IS750_REG_TXLVL, 0x08u);
    ASSERT_EQ(SC16IS750_REG_RXLVL, 0x09u);
    // NXP SC16IS750 datasheet Table 10: IOControl=0x0E (SRESET bit 3), EFCR=0x0F
    ASSERT_EQ(SC16IS750_REG_IOCONTROL, 0x0Eu);
    ASSERT_EQ(SC16IS750_REG_EFCR, 0x0Fu);
    ASSERT_EQ(SC16IS750_FIFO_SIZE, 64u);

    ASSERT_EQ(Sc16is750DefaultClockHz(Sc16is750BusI2c), 24000000u);
    ASSERT_EQ(Sc16is750DefaultClockHz(Sc16is750BusSpi), 64000000u);
    ASSERT_EQ(Sc16is750DefaultClockHz(Sc16is750BusUnknown), 24000000u);
}

static void
TestI2cSubaddressFraming(void)
{
    // I2C: (reg << 3) | (ch << 1), bit 7 and bit 0 always 0
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_RHR, 0u), 0x00u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_LCR, 0u), 0x18u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_LSR, 0u), 0x28u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_TXLVL, 0u), 0x40u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_RXLVL, 0u), 0x48u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_IOCONTROL, 0u), 0x70u);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_EFCR, 0u), 0x78u);

    // Channel 1 (SC16IS752 compatibility)
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_LCR, 1u), 0x1Au);
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(SC16IS750_REG_EFCR, 3u), 0x7Eu);

    // Out-of-range bits masked cleanly
    ASSERT_EQ(Sc16is750EncodeI2cSubaddr(0xFFu, 0xFFu), 0x7Eu);

    // Generic dispatcher ignores isRead for I2C (R/W is in I2C address byte)
    ASSERT_EQ(Sc16is750EncodeSubaddr(Sc16is750BusI2c, SC16IS750_REG_SPR, 0u, false), 0x38u);
    ASSERT_EQ(Sc16is750EncodeSubaddr(Sc16is750BusI2c, SC16IS750_REG_SPR, 0u, true), 0x38u);
}

static void
TestSpiSubaddressFraming(void)
{
    // SPI write (bit 7 = 0)
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_THR, 0u, false), 0x00u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_LCR, 0u, false), 0x18u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_IOCONTROL, 0u, false), 0x70u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_EFCR, 0u, false), 0x78u);

    // SPI read (bit 7 = 1)
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_RHR, 0u, true), 0x80u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_LSR, 0u, true), 0xA8u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_TXLVL, 0u, true), 0xC0u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_RXLVL, 0u, true), 0xC8u);
    ASSERT_EQ(Sc16is750EncodeSpiSubaddr(SC16IS750_REG_EFCR, 1u, true), 0xFAu);

    // Generic dispatcher sets bit 7 on SPI read
    ASSERT_EQ(Sc16is750EncodeSubaddr(Sc16is750BusSpi, SC16IS750_REG_SPR, 0u, false), 0x38u);
    ASSERT_EQ(Sc16is750EncodeSubaddr(Sc16is750BusSpi, SC16IS750_REG_SPR, 0u, true), 0xB8u);
}

static void
TestBaud24MHzCommonRates(void)
{
    SC16IS750_BAUD_CONFIG cfg;

    // 300 baud @ 24 MHz -> 24000000 / (16 * 300) = 5000 exact, prescaler=1
    ASSERT_TRUE(Sc16is750ComputeBaud(24000000u, 300u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_FALSE(cfg.useDiv4);
    ASSERT_EQ(cfg.divisor, 5000u);
    ASSERT_EQ(cfg.dll, 0x88u);
    ASSERT_EQ(cfg.dlh, 0x13u);
    ASSERT_EQ(cfg.actualBaud, 300u);

    // 9600 baud @ 24 MHz -> 24000000 / (16 * 9600) = 156.25 -> div=156 (tie with div4/39 -> prefer /1)
    ASSERT_TRUE(Sc16is750ComputeBaud(24000000u, 9600u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_FALSE(cfg.useDiv4);
    ASSERT_EQ(cfg.divisor, 156u);
    ASSERT_EQ(cfg.actualBaud, 9615u);

    // 115200 baud @ 24 MHz -> 24000000 / (16 * 115200) = 13.0208 -> div=13
    ASSERT_TRUE(Sc16is750ComputeBaud(24000000u, 115200u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_EQ(cfg.divisor, 13u);
    ASSERT_EQ(cfg.dll, 13u);
    ASSERT_EQ(cfg.dlh, 0u);
    ASSERT_EQ(cfg.actualBaud, 115385u);

    // 1500000 baud @ 24 MHz -> 24000000 / (16 * 1500000) = 1 exact
    ASSERT_TRUE(Sc16is750ComputeBaud(24000000u, 1500000u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_EQ(cfg.divisor, 1u);
    ASSERT_EQ(cfg.actualBaud, 1500000u);
}

static void
TestBaud64MHzCommonRatesAndPrescaler4(void)
{
    SC16IS750_BAUD_CONFIG cfg;

    // 300 baud @ 64 MHz -> 64000000 / (16 * 300) = 13333.33 -> div=13333, prescaler=1
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 300u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_FALSE(cfg.useDiv4);
    ASSERT_EQ(cfg.divisor, 13333u);
    ASSERT_EQ(cfg.actualBaud, 300u);

    // 115200 baud @ 64 MHz -> 64000000 / (16 * 115200) = 34.722 -> div=35
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 115200u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_EQ(cfg.divisor, 35u);
    ASSERT_EQ(cfg.actualBaud, 114286u);

    // 1500000 baud @ 64 MHz -> 64000000 / (16 * 1500000) = 2.667 -> div=3 (1333333 Hz, closer than div=2)
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 1500000u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_EQ(cfg.divisor, 3u);
    ASSERT_EQ(cfg.actualBaud, 1333333u);

    // 4000000 baud @ 64 MHz -> max rate, div=1 exact
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 4000000u, &cfg));
    ASSERT_EQ(cfg.prescaler, 1u);
    ASSERT_EQ(cfg.divisor, 1u);
    ASSERT_EQ(cfg.actualBaud, 4000000u);

    // Low baud requiring /4 prescaler: 50 baud @ 64 MHz
    //   /1 needs divisor=80000 (>65535, impossible)
    //   /4 needs divisor=20000 (exact!)
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 50u, &cfg));
    ASSERT_EQ(cfg.prescaler, 4u);
    ASSERT_TRUE(cfg.useDiv4);
    ASSERT_EQ(cfg.divisor, 20000u);
    ASSERT_EQ(cfg.dll, 0x20u);
    ASSERT_EQ(cfg.dlh, 0x4Eu);
    ASSERT_EQ(cfg.actualBaud, 50u);

    // Low baud requiring /4 prescaler on 24 MHz: 20 baud
    //   /1 needs divisor=75000 (>65535)
    //   /4 needs divisor=18750 (exact)
    ASSERT_TRUE(Sc16is750ComputeBaud(24000000u, 20u, &cfg));
    ASSERT_EQ(cfg.prescaler, 4u);
    ASSERT_TRUE(cfg.useDiv4);
    ASSERT_EQ(cfg.divisor, 18750u);
    ASSERT_EQ(cfg.actualBaud, 20u);
}

static void
TestBaudInvalidAndBoundaryRates(void)
{
    SC16IS750_BAUD_CONFIG cfg;

    // NULL output, zero xtal, zero baud
    ASSERT_FALSE(Sc16is750ComputeBaud(24000000u, 115200u, NULL));
    ASSERT_FALSE(Sc16is750ComputeBaud(0u, 115200u, &cfg));
    ASSERT_FALSE(Sc16is750ComputeBaud(24000000u, 0u, &cfg));

    // Faster than xtalHz / 16
    ASSERT_FALSE(Sc16is750ComputeBaud(24000000u, 1500001u, &cfg));
    ASSERT_FALSE(Sc16is750ComputeBaud(64000000u, 4000001u, &cfg));
    ASSERT_FALSE(Sc16is750ComputeBaud(24000000u, 0xFFFFFFFFu, &cfg));

    // Too slow even for prescaler=4, divisor=65535
    // 24 MHz / (64 * 65535) = 5.72 Hz -> baud=5 needs div=75000 -> reject
    ASSERT_FALSE(Sc16is750ComputeBaud(24000000u, 5u, &cfg));
    // 64 MHz / (64 * 65535) = 15.26 Hz -> baud=15 needs div=66667 -> reject
    ASSERT_FALSE(Sc16is750ComputeBaud(64000000u, 15u, &cfg));
    // baud=16 @ 64 MHz -> /4 needs div=62500 -> valid!
    ASSERT_TRUE(Sc16is750ComputeBaud(64000000u, 16u, &cfg));
    ASSERT_EQ(cfg.prescaler, 4u);
    ASSERT_EQ(cfg.divisor, 62500u);
    ASSERT_EQ(cfg.actualBaud, 16u);
}

static void
TestBuildLcrValidAndInvalidCombinations(void)
{
    uint8_t lcr = 0u;

    // 8N1 (default)
    ASSERT_TRUE(Sc16is750BuildLcr(8u, SC16IS750_STOP_1, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_EQ(lcr, 0x03u);

    // 7E1
    ASSERT_TRUE(Sc16is750BuildLcr(7u, SC16IS750_STOP_1, SC16IS750_PARITY_EVEN, false, &lcr));
    ASSERT_EQ(lcr, 0x1Au);

    // 6O2
    ASSERT_TRUE(Sc16is750BuildLcr(6u, SC16IS750_STOP_2, SC16IS750_PARITY_ODD, false, &lcr));
    ASSERT_EQ(lcr, 0x0Du);

    // 5-bit with 1.5 stop bits + MARK parity
    ASSERT_TRUE(Sc16is750BuildLcr(5u, SC16IS750_STOP_1_5, SC16IS750_PARITY_MARK, false, &lcr));
    ASSERT_EQ(lcr, 0x2Cu);

    // 8-bit with SPACE parity + BREAK asserted
    ASSERT_TRUE(Sc16is750BuildLcr(8u, SC16IS750_STOP_1, SC16IS750_PARITY_SPACE, true, &lcr));
    ASSERT_EQ(lcr, 0x7Bu);

    // Built LCR must never equal enhanced unlock key 0xBF (DLAB is always 0)
    ASSERT_TRUE(lcr != SC16IS750_LCR_ENHANCED_UNLOCK);

    // Invalid: 1.5 stop bits with 6/7/8-bit word lengths
    ASSERT_FALSE(Sc16is750BuildLcr(6u, SC16IS750_STOP_1_5, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(7u, SC16IS750_STOP_1_5, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(8u, SC16IS750_STOP_1_5, SC16IS750_PARITY_NONE, false, &lcr));

    // Invalid: 2 stop bits with 5-bit word length
    ASSERT_FALSE(Sc16is750BuildLcr(5u, SC16IS750_STOP_2, SC16IS750_PARITY_NONE, false, &lcr));

    // Invalid word lengths, stop bits, parity, NULL pointer
    ASSERT_FALSE(Sc16is750BuildLcr(4u, SC16IS750_STOP_1, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(9u, SC16IS750_STOP_1, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(8u, 3u, SC16IS750_PARITY_NONE, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(8u, SC16IS750_STOP_1, 5u, false, &lcr));
    ASSERT_FALSE(Sc16is750BuildLcr(8u, SC16IS750_STOP_1, SC16IS750_PARITY_NONE, false, NULL));
}

static void
TestDecodeIirSources(void)
{
    // Bit 0 == 1 means NO_INT regardless of upper FIFO bits
    ASSERT_EQ(Sc16is750DecodeIir(0x01u), Sc16is750IntNone);
    ASSERT_EQ(Sc16is750DecodeIir(0xC1u), Sc16is750IntNone);
    ASSERT_TRUE(Sc16is750IirIsFifoEnabled(0xC1u));
    ASSERT_FALSE(Sc16is750IirIsFifoEnabled(0x01u));

    // All defined interrupt codes with FIFO bits [7:6] = 0b11
    ASSERT_EQ(Sc16is750DecodeIir(0xC6u), Sc16is750IntRls);
    ASSERT_EQ(Sc16is750DecodeIir(0xC4u), Sc16is750IntRhr);
    ASSERT_EQ(Sc16is750DecodeIir(0xCCu), Sc16is750IntRto);
    ASSERT_EQ(Sc16is750DecodeIir(0xC2u), Sc16is750IntThr);
    ASSERT_EQ(Sc16is750DecodeIir(0xC0u), Sc16is750IntMsr);
    ASSERT_EQ(Sc16is750DecodeIir(0xF0u), Sc16is750IntIoPin);
    ASSERT_EQ(Sc16is750DecodeIir(0xD0u), Sc16is750IntXoff);
    ASSERT_EQ(Sc16is750DecodeIir(0xE0u), Sc16is750IntCtsRts);

    // Unrecognized even interrupt ID
    ASSERT_EQ(Sc16is750DecodeIir(0xC8u), Sc16is750IntUnknown);
}

static void
TestLsrAndMsrMapping(void)
{
    // Clean LSR (DR | THRE | TEMT) -> zero errors, zero events
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_DR | SC16IS750_LSR_THRE | SC16IS750_LSR_TEMT), 0u);
    ASSERT_EQ(Sc16is750LsrToWaitEvents(SC16IS750_LSR_DR | SC16IS750_LSR_THRE | SC16IS750_LSR_TEMT), 0u);

    // Individual error bits
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_OE), SC16IS750_SERIAL_ERROR_OVERRUN);
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_PE), SC16IS750_SERIAL_ERROR_PARITY);
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_FE), SC16IS750_SERIAL_ERROR_FRAMING);
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_BI), SC16IS750_SERIAL_ERROR_BREAK);

    // Combined errors + break
    ASSERT_EQ(Sc16is750LsrToSerialErrors(SC16IS750_LSR_OE | SC16IS750_LSR_PE | SC16IS750_LSR_FE | SC16IS750_LSR_BI),
              SC16IS750_SERIAL_ERROR_OVERRUN | SC16IS750_SERIAL_ERROR_PARITY |
              SC16IS750_SERIAL_ERROR_FRAMING | SC16IS750_SERIAL_ERROR_BREAK);
    ASSERT_EQ(Sc16is750LsrToWaitEvents(SC16IS750_LSR_FE | SC16IS750_LSR_BI),
              SC16IS750_SERIAL_EV_ERR | SC16IS750_SERIAL_EV_BREAK);
    ASSERT_EQ(Sc16is750LsrToWaitEvents(SC16IS750_LSR_BI), SC16IS750_SERIAL_EV_BREAK);

    // MSR delta -> wait events and upper nibble -> modem status
    ASSERT_EQ(Sc16is750MsrToWaitEvents(0xF0u), 0u);
    ASSERT_EQ(Sc16is750MsrToWaitEvents(SC16IS750_MSR_DCTS | SC16IS750_MSR_DDSR |
                                       SC16IS750_MSR_TERI | SC16IS750_MSR_DDCD),
              SC16IS750_SERIAL_EV_CTS | SC16IS750_SERIAL_EV_DSR |
              SC16IS750_SERIAL_EV_RING | SC16IS750_SERIAL_EV_RLSD);
    ASSERT_EQ(Sc16is750MsrToModemStatus(0xA5u), 0xA0u);
}

static void
TestRegisterBuildersAndHandflow(void)
{
    SC16IS750_HANDFLOW_PLAN plan;

    // FCR
    ASSERT_EQ(Sc16is750BuildFcr(true, false, false, SC16IS750_FCR_RX_TRIG_16, SC16IS750_FCR_TX_TRIG_32),
              0x61u);
    ASSERT_EQ(Sc16is750BuildFcr(true, true, true, SC16IS750_FCR_RX_TRIG_8, SC16IS750_FCR_TX_TRIG_8),
              0x07u);
    ASSERT_EQ(Sc16is750BuildFcr(false, true, false, SC16IS750_FCR_RX_TRIG_60, SC16IS750_FCR_TX_TRIG_56),
              0x02u);

    // IER
    ASSERT_EQ(Sc16is750BuildIer(true, false, true, true, false),
              SC16IS750_IER_RHR | SC16IS750_IER_RLS | SC16IS750_IER_MSR);
    ASSERT_EQ(Sc16is750BuildIer(true, true, true, true, true), 0x1Fu);
    ASSERT_EQ(Sc16is750BuildIer(false, false, false, false, false), 0x00u);

    // MCR
    ASSERT_EQ(Sc16is750BuildMcr(true, true, false, false, false), 0x03u);
    ASSERT_EQ(Sc16is750BuildMcr(false, false, true, true, true), 0x94u);

    // EFR
    ASSERT_EQ(Sc16is750BuildEfr(true, false, false), 0x10u);
    ASSERT_EQ(Sc16is750BuildEfr(true, true, true), 0xD0u);

    // Handflow: RTS/CTS auto hardware flow control + DTR active
    ASSERT_TRUE(Sc16is750PlanHandflow(SC16IS750_HF_DTR_CONTROL | SC16IS750_HF_CTS_HANDSHAKE,
                                      SC16IS750_HF_RTS_HANDSHAKE,
                                      &plan));
    ASSERT_TRUE(plan.autoCts);
    ASSERT_TRUE(plan.autoRts);
    ASSERT_TRUE(plan.dtrActive);
    ASSERT_TRUE(plan.rtsActive);

    // Handflow: Manual DTR off, RTS on, no auto flow
    ASSERT_TRUE(Sc16is750PlanHandflow(0u, SC16IS750_HF_RTS_CONTROL, &plan));
    ASSERT_FALSE(plan.autoCts);
    ASSERT_FALSE(plan.autoRts);
    ASSERT_FALSE(plan.dtrActive);
    ASSERT_TRUE(plan.rtsActive);

    // Handflow: Invalid flags rejected
    ASSERT_FALSE(Sc16is750PlanHandflow(SC16IS750_HF_DTR_MASK, 0u, &plan));
    ASSERT_FALSE(Sc16is750PlanHandflow(0x00000004u, 0u, &plan));
    ASSERT_FALSE(Sc16is750PlanHandflow(0u, 0x00000020u, &plan));
    ASSERT_FALSE(Sc16is750PlanHandflow(0u, 0u, NULL));
}

static void
TestBuildTcrValidAndInvalid(void)
{
    uint8_t tcr = 0u;

    // Default: resume=4 (16B), halt=12 (48B) -> 0x4C
    ASSERT_EQ(SC16IS750_TCR_DEFAULT, 0x4Cu);
    ASSERT_TRUE(Sc16is750BuildTcr(SC16IS750_TCR_DEFAULT_RESUME_LEVELS,
                                  SC16IS750_TCR_DEFAULT_HALT_LEVELS,
                                  &tcr));
    ASSERT_EQ(tcr, SC16IS750_TCR_DEFAULT);

    // Boundary valid values: (0, 1) -> 0x01, (14, 15) -> 0xEF, (0, 15) -> 0x0F
    ASSERT_TRUE(Sc16is750BuildTcr(0u, 1u, &tcr));
    ASSERT_EQ(tcr, 0x01u);
    ASSERT_TRUE(Sc16is750BuildTcr(14u, 15u, &tcr));
    ASSERT_EQ(tcr, 0xEFu);
    ASSERT_TRUE(Sc16is750BuildTcr(0u, 15u, &tcr));
    ASSERT_EQ(tcr, 0x0Fu);

    // Invalid: halt == resume (violates NXP datasheet §8.11 TCR[3:0] > TCR[7:4])
    ASSERT_FALSE(Sc16is750BuildTcr(0u, 0u, &tcr));
    ASSERT_FALSE(Sc16is750BuildTcr(4u, 4u, &tcr));
    ASSERT_FALSE(Sc16is750BuildTcr(15u, 15u, &tcr));

    // Invalid: halt < resume
    ASSERT_FALSE(Sc16is750BuildTcr(12u, 4u, &tcr));
    ASSERT_FALSE(Sc16is750BuildTcr(1u, 0u, &tcr));

    // Invalid: out of 4-bit range (> 15)
    ASSERT_FALSE(Sc16is750BuildTcr(4u, 16u, &tcr));
    ASSERT_FALSE(Sc16is750BuildTcr(16u, 17u, &tcr));
    ASSERT_FALSE(Sc16is750BuildTcr(255u, 255u, &tcr));

    // Invalid: NULL output
    ASSERT_FALSE(Sc16is750BuildTcr(4u, 12u, NULL));
}

static void
TestFifoBurstPlanner(void)
{
    ASSERT_EQ(Sc16is750PlanFifoBurst(0u, 64u), 0u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(32u, 0u), 0u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(16u, 40u), 16u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(100u, 40u), 40u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(100u, 64u), 64u);

    // Corrupt/saturated bus level > 64 safely clamped to 64
    ASSERT_EQ(Sc16is750ClampFifoLevel(0xFFu), 64u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(128u, 0xFFu), 64u);
    ASSERT_EQ(Sc16is750PlanFifoBurst(10u, 0xFFu), 10u);
}

static void
TestRingBufferBasicAndBounds(void)
{
    Sc16is750RingBuffer rb;
    uint8_t inBuf[16];
    uint8_t outBuf[16];
    uint32_t i;

    // Power-of-2 capacity check
    ASSERT_EQ(SC16IS750_RING_CAPACITY, 1024u);
    ASSERT_EQ((SC16IS750_RING_CAPACITY & SC16IS750_RING_MASK), 0u);

    // NULL / zero-length safety
    Sc16is750RingInit(NULL);
    Sc16is750RingClear(NULL);
    ASSERT_EQ(Sc16is750RingCount(NULL), 0u);
    ASSERT_EQ(Sc16is750RingFree(NULL), 0u);
    ASSERT_TRUE(Sc16is750RingIsEmpty(NULL));
    ASSERT_TRUE(Sc16is750RingIsFull(NULL));
    ASSERT_EQ(Sc16is750RingPush(NULL, inBuf, 4u), 0u);
    ASSERT_EQ(Sc16is750RingPop(NULL, outBuf, 4u), 0u);

    Sc16is750RingInit(&rb);
    ASSERT_TRUE(Sc16is750RingIsEmpty(&rb));
    ASSERT_FALSE(Sc16is750RingIsFull(&rb));
    ASSERT_EQ(Sc16is750RingCount(&rb), 0u);
    ASSERT_EQ(Sc16is750RingFree(&rb), SC16IS750_RING_CAPACITY);
    ASSERT_EQ(Sc16is750RingPush(&rb, NULL, 4u), 0u);
    ASSERT_EQ(Sc16is750RingPush(&rb, inBuf, 0u), 0u);
    ASSERT_EQ(Sc16is750RingPop(&rb, NULL, 4u), 0u);
    ASSERT_EQ(Sc16is750RingPop(&rb, outBuf, 0u), 0u);
    ASSERT_EQ(Sc16is750RingPop(&rb, outBuf, sizeof(outBuf)), 0u);

    for (i = 0u; i < sizeof(inBuf); i++) {
        inBuf[i] = (uint8_t)(0xA0u + i);
    }

    // Partial push/pop
    ASSERT_EQ(Sc16is750RingPush(&rb, inBuf, 10u), 10u);
    ASSERT_EQ(Sc16is750RingCount(&rb), 10u);
    ASSERT_EQ(Sc16is750RingFree(&rb), SC16IS750_RING_CAPACITY - 10u);
    ASSERT_FALSE(Sc16is750RingIsEmpty(&rb));

    memset(outBuf, 0, sizeof(outBuf));
    ASSERT_EQ(Sc16is750RingPop(&rb, outBuf, 4u), 4u);
    ASSERT_MEM_EQ(outBuf, inBuf, 4u);
    ASSERT_EQ(Sc16is750RingCount(&rb), 6u);

    // Popping more than available returns only remaining bytes
    ASSERT_EQ(Sc16is750RingPop(&rb, outBuf, 16u), 6u);
    ASSERT_MEM_EQ(outBuf, &inBuf[4], 6u);
    ASSERT_TRUE(Sc16is750RingIsEmpty(&rb));

    // Purge resets count/head/tail cleanly
    ASSERT_EQ(Sc16is750RingPush(&rb, inBuf, 12u), 12u);
    Sc16is750RingClear(&rb);
    ASSERT_TRUE(Sc16is750RingIsEmpty(&rb));
    ASSERT_EQ(Sc16is750RingCount(&rb), 0u);
    ASSERT_EQ(Sc16is750RingFree(&rb), SC16IS750_RING_CAPACITY);
    ASSERT_EQ(rb.head, 0u);
    ASSERT_EQ(rb.tail, 0u);
}

static void
TestRingBufferFullPartialAndWrapAround(void)
{
    Sc16is750RingBuffer rb;
    uint8_t bigIn[SC16IS750_RING_CAPACITY + 128u];
    uint8_t bigOut[SC16IS750_RING_CAPACITY + 128u];
    uint32_t i;

    for (i = 0u; i < sizeof(bigIn); i++) {
        bigIn[i] = (uint8_t)((i * 37u + 13u) & 0xFFu);
    }

    Sc16is750RingInit(&rb);

    // Oversized push clamps to exact capacity
    ASSERT_EQ(Sc16is750RingPush(&rb, bigIn, (uint32_t)sizeof(bigIn)), SC16IS750_RING_CAPACITY);
    ASSERT_TRUE(Sc16is750RingIsFull(&rb));
    ASSERT_EQ(Sc16is750RingCount(&rb), SC16IS750_RING_CAPACITY);
    ASSERT_EQ(Sc16is750RingFree(&rb), 0u);

    // Further push when full returns 0
    ASSERT_EQ(Sc16is750RingPush(&rb, bigIn, 1u), 0u);

    // Pop 700 bytes to advance head near end of buffer
    memset(bigOut, 0, sizeof(bigOut));
    ASSERT_EQ(Sc16is750RingPop(&rb, bigOut, 700u), 700u);
    ASSERT_MEM_EQ(bigOut, bigIn, 700u);
    ASSERT_EQ(Sc16is750RingCount(&rb), SC16IS750_RING_CAPACITY - 700u);
    ASSERT_EQ(Sc16is750RingFree(&rb), 700u);

    // Push 800 bytes -> only 700 fit, wrapping tail across boundary 1024 -> 0
    ASSERT_EQ(Sc16is750RingPush(&rb, &bigIn[100], 800u), 700u);
    ASSERT_TRUE(Sc16is750RingIsFull(&rb));
    ASSERT_EQ(rb.head, 700u);
    ASSERT_EQ(rb.tail, 700u);

    // Pop entire wrapped ring in one oversized read and verify exact byte sequence
    memset(bigOut, 0, sizeof(bigOut));
    ASSERT_EQ(Sc16is750RingPop(&rb, bigOut, (uint32_t)sizeof(bigOut)), SC16IS750_RING_CAPACITY);
    ASSERT_TRUE(Sc16is750RingIsEmpty(&rb));
    ASSERT_MEM_EQ(bigOut, &bigIn[700], SC16IS750_RING_CAPACITY - 700u);
    ASSERT_MEM_EQ(&bigOut[SC16IS750_RING_CAPACITY - 700u], &bigIn[100], 700u);

    // Multi-cycle streaming wrap-around with prime chunk sizes (53 push / 37 pop)
    uint32_t nextWriteSeq = 0u;
    uint32_t nextReadSeq = 0u;
    uint8_t chunkIn[53];
    uint8_t chunkOut[37];
    uint32_t cycle;

    for (cycle = 0u; cycle < 100u; cycle++) {
        for (i = 0u; i < sizeof(chunkIn); i++) {
            chunkIn[i] = (uint8_t)((nextWriteSeq + i) & 0xFFu);
        }
        uint32_t pushed = Sc16is750RingPush(&rb, chunkIn, (uint32_t)sizeof(chunkIn));
        nextWriteSeq += pushed;

        uint32_t popped = Sc16is750RingPop(&rb, chunkOut, (uint32_t)sizeof(chunkOut));
        for (i = 0u; i < popped; i++) {
            ASSERT_EQ(chunkOut[i], (uint8_t)((nextReadSeq + i) & 0xFFu));
        }
        nextReadSeq += popped;
    }

    // Drain remaining bytes and verify exact FIFO ordering
    while (!Sc16is750RingIsEmpty(&rb)) {
        uint32_t popped = Sc16is750RingPop(&rb, chunkOut, (uint32_t)sizeof(chunkOut));
        ASSERT_TRUE(popped > 0u);
        for (i = 0u; i < popped; i++) {
            ASSERT_EQ(chunkOut[i], (uint8_t)((nextReadSeq + i) & 0xFFu));
        }
        nextReadSeq += popped;
    }
    ASSERT_EQ(nextReadSeq, nextWriteSeq);
}

static void
TestValidatePortNameW(void)
{
    static const uint16_t kCom1[] = { 'C', 'O', 'M', '1' };
    static const uint16_t kCom2[] = { 'C', 'O', 'M', '2' };
    static const uint16_t kCom128[] = { 'C', 'O', 'M', '1', '2', '8' };
    static const uint16_t kSingle[] = { 'A' };
    static const uint16_t kAllowedPunct[] = { 'c', 'o', 'm', '_', '0', '9', '-', 'Z', 'a', 'z' };
    static const uint16_t kDot[] = { '.' };
    static const uint16_t kDotDot[] = { '.', '.' };
    static const uint16_t kComDot[] = { 'C', 'O', 'M', '.', '1' };
    static const uint16_t kStar[] = { 'C', 'O', 'M', '*' };
    static const uint16_t kQuestion[] = { 'C', 'O', 'M', '?' };
    static const uint16_t kLt[] = { 'C', 'O', '<', '1' };
    static const uint16_t kGt[] = { 'C', 'O', '>', '1' };
    static const uint16_t kQuote[] = { 'C', 'O', '"', '1' };
    static const uint16_t kPipe[] = { 'C', 'O', '|', '1' };
    static const uint16_t kBang[] = { '!', 'C', 'O', 'M' };
    static const uint16_t kTilde[] = { 'C', 'O', 'M', '~' };
    static const uint16_t kEmbeddedNul[] = { 'C', 'O', 0x0000u, '1' };
    static const uint16_t kTrailingNul[] = { 'C', 'O', 'M', '1', 0x0000u };
    static const uint16_t kSpaceMid[] = { 'C', 'O', 'M', ' ', '1' };
    static const uint16_t kSpaceLead[] = { ' ', 'C', 'O', 'M', '1' };
    static const uint16_t kCtrlChar[] = { 'C', 'O', '\t', '1' };
    static const uint16_t kDelChar[] = { 'C', 'O', 0x007Fu, '1' };
    static const uint16_t kTraversal[] = { '.', '.', '\\', 'C', 'O', 'M', '1' };
    static const uint16_t kColon[] = { 'C', 'O', 'M', '1', ':' };
    static const uint16_t kSlash[] = { 'A', '/', 'B' };
    static const uint16_t kNonAscii80[] = { 'C', 'O', 'M', 0x0080u };
    static const uint16_t kNonAsciiWide[] = { 'C', 'O', 'M', 0x4E2Du };
    uint16_t len31[31];
    uint16_t len32[32];
    size_t i;

    for (i = 0u; i < 31u; i++) {
        len31[i] = (uint16_t)('A' + (i % 26u));
    }
    for (i = 0u; i < 32u; i++) {
        len32[i] = (uint16_t)('A' + (i % 26u));
    }

    // Valid names ([A-Za-z0-9_-], length 1..31)
    ASSERT_TRUE(Sc16is750ValidatePortNameW(kCom1, 4u));
    ASSERT_TRUE(Sc16is750ValidatePortNameW(kCom2, 4u));
    ASSERT_TRUE(Sc16is750ValidatePortNameW(kCom128, 6u));
    ASSERT_TRUE(Sc16is750ValidatePortNameW(kSingle, 1u));
    ASSERT_TRUE(Sc16is750ValidatePortNameW(kAllowedPunct, sizeof(kAllowedPunct) / sizeof(kAllowedPunct[0])));
    ASSERT_TRUE(Sc16is750ValidatePortNameW(len31, 31u));

    // NULL and empty
    ASSERT_FALSE(Sc16is750ValidatePortNameW(NULL, 0u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(NULL, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kCom1, 0u));

    // Too long (32 chars)
    ASSERT_FALSE(Sc16is750ValidatePortNameW(len32, 32u));

    // Disallowed Win32 / NT path metacharacters & punctuation
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kDot, 1u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kDotDot, 2u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kComDot, 5u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kStar, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kQuestion, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kLt, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kGt, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kQuote, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kPipe, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kBang, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kTilde, 4u));

    // Embedded / trailing NUL
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kEmbeddedNul, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kTrailingNul, 5u));

    // Spaces and control characters
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kSpaceMid, 5u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kSpaceLead, 5u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kCtrlChar, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kDelChar, 4u));

    // Path separators / traversal
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kTraversal, 7u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kColon, 5u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kSlash, 3u));

    // Non-ASCII
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kNonAscii80, 4u));
    ASSERT_FALSE(Sc16is750ValidatePortNameW(kNonAsciiWide, 4u));
}

int
main(void)
{
    RUN_TEST(TestRegisterIndicesAndConstants);
    RUN_TEST(TestI2cSubaddressFraming);
    RUN_TEST(TestSpiSubaddressFraming);
    RUN_TEST(TestBaud24MHzCommonRates);
    RUN_TEST(TestBaud64MHzCommonRatesAndPrescaler4);
    RUN_TEST(TestBaudInvalidAndBoundaryRates);
    RUN_TEST(TestBuildLcrValidAndInvalidCombinations);
    RUN_TEST(TestDecodeIirSources);
    RUN_TEST(TestLsrAndMsrMapping);
    RUN_TEST(TestRegisterBuildersAndHandflow);
    RUN_TEST(TestBuildTcrValidAndInvalid);
    RUN_TEST(TestFifoBurstPlanner);
    RUN_TEST(TestRingBufferBasicAndBounds);
    RUN_TEST(TestRingBufferFullPartialAndWrapAround);
    RUN_TEST(TestValidatePortNameW);

    TEST_SUMMARY();
    return (gTestsFailed == 0) ? 0 : 1;
}
