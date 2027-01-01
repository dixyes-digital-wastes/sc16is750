// SPDX-License-Identifier: AGPL-3.0-or-later
//
// sc16is750.c — SerCx2 KMDF 1.33 driver for NXP SC16IS750 UART over SpbCx (I2C & SPI)
//

#include <ntddk.h>
#include <wdf.h>

#define RESHUB_USE_HELPER_ROUTINES
#include <reshub.h>
#include <spb.h>
#include <acpiioct.h>
#include <ntddser.h>
#include <sercx.h>

#include "sc16is750_logic.h"

C_ASSERT(sizeof(WCHAR) == sizeof(uint16_t));

typedef SPB_TRANSFER_LIST_AND_ENTRIES(2) SC16IS750_SPB_SEQ2;
C_ASSERT(sizeof(SC16IS750_SPB_SEQ2) ==
         sizeof(SPB_TRANSFER_LIST) + sizeof(SPB_TRANSFER_LIST_ENTRY));

#define SC16IS750_POOL_TAG              '71CS'
#define SC16IS750_SPB_TIMEOUT_MS        500
#define SC16IS750_DRAIN_POLL_MS         2
#define SC16IS750_MAX_ISR_LOOPS         32
#define SC16IS750_MAX_PUMP_ITERS        ((SC16IS750_RING_CAPACITY / SC16IS750_FIFO_SIZE) + 2u)
#define SC16IS750_DSD_BUFFER_SIZE       1024
#define SC16IS750_MIN_CLOCK_HZ          1000000u
#define SC16IS750_MAX_CLOCK_HZ          80000000u
#define SC16IS750_DOS_SYMLINK_CHARS     64u
#define SC16IS750_PDO_NAME_CHARS        112u
#define SC16IS750_SERIALCOMM_KEY_CHARS  128u

C_ASSERT(SC16IS750_SERIALCOMM_KEY_CHARS >= SC16IS750_PDO_NAME_CHARS + 6u);

// ACPI _DSD Device Properties UUID: daffd814-6eba-4d8c-8a91-bc9bbf4aa301
static const UCHAR kAcpiDsdDevicePropsUuid[16] = {
    0x14, 0xd8, 0xff, 0xda, 0xba, 0x6e, 0x8c, 0x4d,
    0x8a, 0x91, 0xbc, 0x9b, 0xbf, 0x4a, 0xa3, 0x01
};

typedef struct _SC16IS750_DEVICE_CONTEXT {
    WDFDEVICE               device;
    WDFIOTARGET             spbTarget;
    WDFINTERRUPT            interrupt;
    WDFWAITLOCK             hwLock;
    WDFSPINLOCK             ringLock;
    WDFWORKITEM             workItem;
    WDFTIMER                drainTimer;

    SERCX2PIORECEIVE        pioReceive;
    SERCX2PIOTRANSMIT       pioTransmit;

    LARGE_INTEGER           spbConnId;
    SC16IS750_BUS_TYPE      busType;
    ULONG                   clockHz;
    UCHAR                   channel;

    BOOLEAN                 hwReady;
    BOOLEAN                 symLinkCreated;
    BOOLEAN                 serialCommRegistered;
    BOOLEAN                 comPortUnavailable;
    WCHAR                   dosSymLinkName[SC16IS750_DOS_SYMLINK_CHARS];
    WCHAR                   serialCommKeyName[SC16IS750_SERIALCOMM_KEY_CHARS];

    // Shadow ring buffers for non-blocking PIO at <= DISPATCH_LEVEL (guarded by ringLock)
    Sc16is750RingBuffer     rxRing;
    Sc16is750RingBuffer     txRing;

    // UART line & flow configuration (guarded by hwLock)
    ULONG                   baudRate;
    SERIAL_LINE_CONTROL     lineControl;
    SERIAL_HANDFLOW         handFlow;
    SERIAL_CHARS            specialChars;
    BOOLEAN                 breakOn;
    BOOLEAN                 dtrActive;
    BOOLEAN                 rtsActive;
    BOOLEAN                 autoRts;
    BOOLEAN                 autoCts;
    UCHAR                   cachedIer;
    UCHAR                   cachedFcr;

    // Lock-free state flags shared between SerCx2 callbacks, ISR, and workitem
    volatile LONG           stopping;
    volatile LONG           isOpen;
    volatile LONG           breakClearPending;
    volatile LONG           rxReadyNotifyPending;
    volatile LONG           txReadyNotifyPending;
    volatile LONG           txDrainPending;
    volatile LONG           txPurgePending;
    volatile LONG           txEmptyEventArmed;
    volatile LONG           purgeBytesSubmitted;
    volatile LONG           waitMask;
    volatile LONG           pendingWaitEvents;
    volatile LONG           serialErrors;
} SC16IS750_DEVICE_CONTEXT, *PSC16IS750_DEVICE_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(SC16IS750_DEVICE_CONTEXT, Sc16is750GetDeviceContext)

typedef struct _SC16IS750_PIO_CONTEXT {
    PSC16IS750_DEVICE_CONTEXT devCtx;
} SC16IS750_PIO_CONTEXT, *PSC16IS750_PIO_CONTEXT;

WDF_DECLARE_CONTEXT_TYPE_WITH_NAME(SC16IS750_PIO_CONTEXT, Sc16is750GetPioContext)

//
// Forward declarations
//
DRIVER_INITIALIZE DriverEntry;
static EVT_WDF_DRIVER_DEVICE_ADD Sc16is750EvtDriverDeviceAdd;
static EVT_WDF_DEVICE_PREPARE_HARDWARE Sc16is750EvtDevicePrepareHardware;
static EVT_WDF_DEVICE_RELEASE_HARDWARE Sc16is750EvtDeviceReleaseHardware;
static EVT_WDF_DEVICE_D0_ENTRY Sc16is750EvtDeviceD0Entry;
static EVT_WDF_DEVICE_D0_EXIT Sc16is750EvtDeviceD0Exit;
static EVT_WDF_INTERRUPT_ISR Sc16is750EvtInterruptIsr;
static EVT_WDF_WORKITEM Sc16is750EvtWorkItem;
static EVT_WDF_TIMER Sc16is750EvtDrainTimer;

static EVT_SERCX2_FILEOPEN Sc16is750EvtFileOpen;
static EVT_SERCX2_FILECLOSE Sc16is750EvtFileClose;
static EVT_SERCX2_SET_WAIT_MASK Sc16is750EvtSetWaitMask;
static EVT_SERCX2_PURGE_FIFOS Sc16is750EvtPurgeFifos;
static EVT_SERCX2_CONTROL Sc16is750EvtControl;
static EVT_SERCX2_APPLY_CONFIG Sc16is750EvtApplyConfig;

static EVT_SERCX2_PIO_RECEIVE_READ_BUFFER Sc16is750EvtPioReceiveReadBuffer;
static EVT_SERCX2_PIO_RECEIVE_ENABLE_READY_NOTIFICATION Sc16is750EvtPioReceiveEnableReadyNotification;
static EVT_SERCX2_PIO_RECEIVE_CANCEL_READY_NOTIFICATION Sc16is750EvtPioReceiveCancelReadyNotification;

static EVT_SERCX2_PIO_TRANSMIT_WRITE_BUFFER Sc16is750EvtPioTransmitWriteBuffer;
static EVT_SERCX2_PIO_TRANSMIT_ENABLE_READY_NOTIFICATION Sc16is750EvtPioTransmitEnableReadyNotification;
static EVT_SERCX2_PIO_TRANSMIT_CANCEL_READY_NOTIFICATION Sc16is750EvtPioTransmitCancelReadyNotification;
static EVT_SERCX2_PIO_TRANSMIT_DRAIN_FIFO Sc16is750EvtPioTransmitDrainFifo;
static EVT_SERCX2_PIO_TRANSMIT_CANCEL_DRAIN_FIFO Sc16is750EvtPioTransmitCancelDrainFifo;
static EVT_SERCX2_PIO_TRANSMIT_PURGE_FIFO Sc16is750EvtPioTransmitPurgeFifo;

// -----------------------------------------------------------------------------
// SPB Transport Helpers (must be called at PASSIVE_LEVEL with hwLock held)
// -----------------------------------------------------------------------------

static NTSTATUS
Sc16is750WriteRegsLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx,
    _In_ UCHAR reg,
    _In_reads_(length) const UCHAR *data,
    _In_ ULONG length
)
{
    UCHAR txBuf[1 + SC16IS750_FIFO_SIZE];
    WDF_MEMORY_DESCRIPTOR memDesc;
    WDF_REQUEST_SEND_OPTIONS sendOpts;
    ULONG_PTR bytesWritten = 0;
    NTSTATUS status;

    if (ctx->spbTarget == NULL || data == NULL || length == 0 || length > SC16IS750_FIFO_SIZE) {
        return STATUS_INVALID_PARAMETER;
    }

    txBuf[0] = Sc16is750EncodeSubaddr(ctx->busType, reg, ctx->channel, false);
    RtlCopyMemory(&txBuf[1], data, length);

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&memDesc, txBuf, 1 + length);
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&sendOpts, WDF_REL_TIMEOUT_IN_MS(SC16IS750_SPB_TIMEOUT_MS));

    status = WdfIoTargetSendWriteSynchronously(
        ctx->spbTarget,
        NULL,
        &memDesc,
        NULL,
        &sendOpts,
        &bytesWritten);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (bytesWritten < (ULONG_PTR)(1u + length)) {
        return STATUS_IO_DEVICE_ERROR;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS
Sc16is750ReadRegsLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx,
    _In_ UCHAR reg,
    _Out_writes_(length) UCHAR *data,
    _In_ ULONG length
)
{
    UCHAR subaddr;
    SC16IS750_SPB_SEQ2 seq;
    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_REQUEST_SEND_OPTIONS sendOpts;
    ULONG_PTR bytesReturned = 0;
    NTSTATUS status;

    if (ctx->spbTarget == NULL || data == NULL || length == 0 || length > SC16IS750_FIFO_SIZE) {
        return STATUS_INVALID_PARAMETER;
    }

    RtlZeroMemory(data, length);
    subaddr = Sc16is750EncodeSubaddr(ctx->busType, reg, ctx->channel, true);

    SPB_TRANSFER_LIST_INIT(&seq.List, 2);
    seq.List.Transfers[0] = SPB_TRANSFER_LIST_ENTRY_INIT_SIMPLE(
        SpbTransferDirectionToDevice,
        0,
        &subaddr,
        sizeof(subaddr));
    seq.ExtraTransfers[0] = SPB_TRANSFER_LIST_ENTRY_INIT_SIMPLE(
        SpbTransferDirectionFromDevice,
        0,
        data,
        length);

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &seq, sizeof(seq));
    WDF_REQUEST_SEND_OPTIONS_INIT(&sendOpts, WDF_REQUEST_SEND_OPTION_TIMEOUT);
    WDF_REQUEST_SEND_OPTIONS_SET_TIMEOUT(&sendOpts, WDF_REL_TIMEOUT_IN_MS(SC16IS750_SPB_TIMEOUT_MS));

    status = WdfIoTargetSendIoctlSynchronously(
        ctx->spbTarget,
        NULL,
        IOCTL_SPB_EXECUTE_SEQUENCE,
        &inDesc,
        NULL,
        &sendOpts,
        &bytesReturned);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    if (bytesReturned < (ULONG_PTR)(1u + length)) {
        return STATUS_IO_DEVICE_ERROR;
    }
    return STATUS_SUCCESS;
}

static NTSTATUS
Sc16is750WriteRegLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx,
    _In_ UCHAR reg,
    _In_ UCHAR value
)
{
    return Sc16is750WriteRegsLocked(ctx, reg, &value, 1);
}

static NTSTATUS
Sc16is750ReadRegLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx,
    _In_ UCHAR reg,
    _Out_ UCHAR *value
)
{
    return Sc16is750ReadRegsLocked(ctx, reg, value, 1);
}

// -----------------------------------------------------------------------------
// Hardware FIFO <-> Shadow Ring Pump Helpers (PASSIVE_LEVEL, hwLock held)
// -----------------------------------------------------------------------------

static ULONG
Sc16is750PumpRxHwToRingLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    ULONG totalPulled = 0;
    ULONG iter;

    if (!ctx->hwReady) {
        return 0;
    }

    for (iter = 0; iter < SC16IS750_MAX_PUMP_ITERS; iter++) {
        UCHAR rxLvl = 0;
        UCHAR chunk[SC16IS750_FIFO_SIZE];
        ULONG ringFree;
        ULONG burst;
        ULONG pushed;

        WdfSpinLockAcquire(ctx->ringLock);
        ringFree = Sc16is750RingFree(&ctx->rxRing);
        WdfSpinLockRelease(ctx->ringLock);

        if (ringFree == 0) {
            break;
        }

        if (!NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_RXLVL, &rxLvl))) {
            break;
        }

        burst = Sc16is750PlanFifoBurst(ringFree, rxLvl);
        if (burst == 0) {
            break;
        }

        if (!NT_SUCCESS(Sc16is750ReadRegsLocked(ctx, SC16IS750_REG_RHR, chunk, burst))) {
            break;
        }

        WdfSpinLockAcquire(ctx->ringLock);
        pushed = Sc16is750RingPush(&ctx->rxRing, chunk, burst);
        WdfSpinLockRelease(ctx->ringLock);

        totalPulled += pushed;
        if (burst < SC16IS750_FIFO_SIZE) {
            break;
        }
    }

    return totalPulled;
}

static ULONG
Sc16is750PumpTxRingToHwLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    ULONG totalPushed = 0;
    ULONG iter;

    if (!ctx->hwReady) {
        return 0;
    }

    for (iter = 0; iter < SC16IS750_MAX_PUMP_ITERS; iter++) {
        UCHAR txLvl = 0;
        UCHAR availHw;
        UCHAR chunk[SC16IS750_FIFO_SIZE];
        ULONG ringCount;
        ULONG burst;
        ULONG popped;

        WdfSpinLockAcquire(ctx->ringLock);
        ringCount = Sc16is750RingCount(&ctx->txRing);
        WdfSpinLockRelease(ctx->ringLock);

        if (ringCount == 0) {
            break;
        }

        if (!NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_TXLVL, &txLvl))) {
            break;
        }

        availHw = Sc16is750ClampFifoLevel(txLvl);
        burst = Sc16is750PlanFifoBurst(ringCount, availHw);
        if (burst == 0) {
            break;
        }

        WdfSpinLockAcquire(ctx->ringLock);
        popped = Sc16is750RingPop(&ctx->txRing, chunk, burst);
        WdfSpinLockRelease(ctx->ringLock);

        if (popped == 0) {
            break;
        }

        if (!NT_SUCCESS(Sc16is750WriteRegsLocked(ctx, SC16IS750_REG_THR, chunk, popped))) {
            break;
        }

        InterlockedExchange(&ctx->txEmptyEventArmed, 1);
        totalPushed += popped;
        if (popped < (ULONG)availHw) {
            break;
        }
    }

    return totalPushed;
}

// -----------------------------------------------------------------------------
// Hardware Register Programming Helpers (PASSIVE_LEVEL, hwLock held)
// -----------------------------------------------------------------------------

static NTSTATUS
Sc16is750SyncIerLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    UCHAR ier;
    BOOLEAN wantRx;
    BOOLEAN wantTx;
    BOOLEAN wantRls;
    BOOLEAN wantMsr;
    ULONG mask;
    ULONG rxRingFree;
    ULONG txRingCount;
    NTSTATUS status;

    if (!ctx->hwReady) {
        return STATUS_SUCCESS;
    }

    if (InterlockedCompareExchange(&ctx->isOpen, 0, 0) == 0) {
        ier = 0;
    } else {
        mask = (ULONG)InterlockedOr(&ctx->waitMask, 0);

        WdfSpinLockAcquire(ctx->ringLock);
        rxRingFree = Sc16is750RingFree(&ctx->rxRing);
        txRingCount = Sc16is750RingCount(&ctx->txRing);
        WdfSpinLockRelease(ctx->ringLock);

        // Keep IER.RHR enabled whenever rxRing has space so waitMask & SERIAL_EV_RXCHAR never starves.
        // Enable IER.THR only while txRing has pending bytes to avoid THRE interrupt storms during TEMT drain.
        wantRx = (rxRingFree > 0);
        wantTx = (txRingCount > 0);
        wantRls = TRUE;
        wantMsr = ((mask & (SERIAL_EV_CTS | SERIAL_EV_DSR | SERIAL_EV_RLSD | SERIAL_EV_RING)) != 0);
        ier = Sc16is750BuildIer(wantRx != FALSE, wantTx != FALSE, wantRls != FALSE, wantMsr != FALSE, false);
    }

    if (ier == ctx->cachedIer) {
        return STATUS_SUCCESS;
    }

    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_IER, ier);
    if (NT_SUCCESS(status)) {
        ctx->cachedIer = ier;
    }
    return status;
}

static NTSTATUS
Sc16is750ProgramLineLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    SC16IS750_BAUD_CONFIG baudCfg;
    UCHAR lcr = 0;
    UCHAR efr;
    UCHAR mcr;
    NTSTATUS status;

    if (!Sc16is750ComputeBaud(ctx->clockHz, ctx->baudRate, &baudCfg)) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!Sc16is750BuildLcr(
            ctx->lineControl.WordLength,
            ctx->lineControl.StopBits,
            ctx->lineControl.Parity,
            ctx->breakOn != FALSE,
            &lcr)) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!ctx->hwReady) {
        return STATUS_SUCCESS;
    }

    // 1. Unlock enhanced register bank (LCR = 0xBF) and program EFR (keeping ENHANCED_EN=1)
    efr = Sc16is750BuildEfr(true, ctx->autoRts != FALSE, ctx->autoCts != FALSE);
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_LCR, SC16IS750_LCR_ENHANCED_UNLOCK);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_EFR, efr);
    if (!NT_SUCCESS(status)) {
        goto rollbackLcr;
    }

    // 2. Enter Divisor Latch mode with LCR = DLAB only (never collides with 0xBF)
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_LCR, SC16IS750_LCR_DLAB);
    if (!NT_SUCCESS(status)) {
        goto rollbackLcr;
    }
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_DLL, baudCfg.dll);
    if (!NT_SUCCESS(status)) {
        goto rollbackLcr;
    }
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_DLH, baudCfg.dlh);
    if (!NT_SUCCESS(status)) {
        goto rollbackLcr;
    }

    // 3. Restore operational LCR (exits DLAB and Enhanced bank)
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_LCR, lcr);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // 4. Program MCR (DTR/RTS + clock prescaler MCR[7], unlocked via EFR[4]=1)
    mcr = Sc16is750BuildMcr(
        ctx->dtrActive != FALSE,
        ctx->rtsActive != FALSE,
        false,
        baudCfg.useDiv4,
        false);
    return Sc16is750WriteRegLocked(ctx, SC16IS750_REG_MCR, mcr);

rollbackLcr:
    // Best-effort restore operational LCR so chip is never left stuck in 0xBF or DLAB bank
    (VOID)Sc16is750WriteRegLocked(ctx, SC16IS750_REG_LCR, lcr);
    return status;
}

static NTSTATUS
Sc16is750UpdateMcrLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    SC16IS750_BAUD_CONFIG baudCfg;
    UCHAR mcr;

    if (!ctx->hwReady) {
        return STATUS_SUCCESS;
    }

    if (!Sc16is750ComputeBaud(ctx->clockHz, ctx->baudRate, &baudCfg)) {
        baudCfg.useDiv4 = false;
    }

    mcr = Sc16is750BuildMcr(
        ctx->dtrActive != FALSE,
        ctx->rtsActive != FALSE,
        false,
        baudCfg.useDiv4,
        false);
    return Sc16is750WriteRegLocked(ctx, SC16IS750_REG_MCR, mcr);
}

static NTSTATUS
Sc16is750ProgramTcrLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    SC16IS750_BAUD_CONFIG baudCfg;
    UCHAR mcrNormal;
    UCHAR mcrTcr;
    UCHAR tcr = SC16IS750_TCR_DEFAULT;
    NTSTATUS status;
    NTSTATUS restoreStatus;

    if (!ctx->hwReady) {
        return STATUS_SUCCESS;
    }

    if (!Sc16is750BuildTcr(
            SC16IS750_TCR_DEFAULT_RESUME_LEVELS,
            SC16IS750_TCR_DEFAULT_HALT_LEVELS,
            &tcr)) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!Sc16is750ComputeBaud(ctx->clockHz, ctx->baudRate, &baudCfg)) {
        baudCfg.useDiv4 = false;
    }

    mcrNormal = Sc16is750BuildMcr(
        ctx->dtrActive != FALSE,
        ctx->rtsActive != FALSE,
        false,
        baudCfg.useDiv4,
        false);
    mcrTcr = (UCHAR)(mcrNormal | SC16IS750_MCR_TCR_TLR_EN);

    // Enable TCR/TLR register access (requires EFR[4]=1 and LCR!=0xBF)
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_MCR, mcrTcr);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_TCR, tcr);

    // Always clear MCR[2] so 0x06/0x07 return to MSR/SPR
    restoreStatus = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_MCR, mcrNormal);
    return NT_SUCCESS(status) ? restoreStatus : status;
}

static NTSTATUS
Sc16is750UpdateLcrLocked(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    UCHAR lcr = 0;

    if (!Sc16is750BuildLcr(
            ctx->lineControl.WordLength,
            ctx->lineControl.StopBits,
            ctx->lineControl.Parity,
            ctx->breakOn != FALSE,
            &lcr)) {
        return STATUS_INVALID_PARAMETER;
    }

    if (!ctx->hwReady) {
        return STATUS_SUCCESS;
    }

    return Sc16is750WriteRegLocked(ctx, SC16IS750_REG_LCR, lcr);
}

// -----------------------------------------------------------------------------
// ACPI _DSD "clock-frequency" Reader
// -----------------------------------------------------------------------------

static ULONG
Sc16is750QueryAcpiClockFrequency(
    _In_ WDFDEVICE device,
    _In_ SC16IS750_BUS_TYPE busType
)
{
    ACPI_EVAL_INPUT_BUFFER inBuf;
    PACPI_EVAL_OUTPUT_BUFFER outBuf = NULL;
    WDF_MEMORY_DESCRIPTOR inDesc;
    WDF_MEMORY_DESCRIPTOR outDesc;
    ULONG_PTR bytesReturned = 0;
    NTSTATUS status;
    ULONG clockHz = Sc16is750DefaultClockHz(busType);

    RtlZeroMemory(&inBuf, sizeof(inBuf));
    inBuf.Signature = ACPI_EVAL_INPUT_BUFFER_SIGNATURE;
    inBuf.MethodName[0] = '_';
    inBuf.MethodName[1] = 'D';
    inBuf.MethodName[2] = 'S';
    inBuf.MethodName[3] = 'D';

    outBuf = (PACPI_EVAL_OUTPUT_BUFFER)ExAllocatePool2(
        POOL_FLAG_NON_PAGED,
        SC16IS750_DSD_BUFFER_SIZE,
        SC16IS750_POOL_TAG);
    if (outBuf == NULL) {
        return clockHz;
    }

    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&inDesc, &inBuf, sizeof(inBuf));
    WDF_MEMORY_DESCRIPTOR_INIT_BUFFER(&outDesc, outBuf, SC16IS750_DSD_BUFFER_SIZE);

    status = WdfIoTargetSendIoctlSynchronously(
        WdfDeviceGetIoTarget(device),
        NULL,
        IOCTL_ACPI_EVAL_METHOD,
        &inDesc,
        &outDesc,
        NULL,
        &bytesReturned);
    if (!NT_SUCCESS(status) ||
        bytesReturned < (ULONG_PTR)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) ||
        outBuf->Signature != ACPI_EVAL_OUTPUT_BUFFER_SIGNATURE ||
        outBuf->Length < (ULONG)FIELD_OFFSET(ACPI_EVAL_OUTPUT_BUFFER, Argument) ||
        (ULONG_PTR)outBuf->Length > bytesReturned ||
        outBuf->Length > SC16IS750_DSD_BUFFER_SIZE ||
        outBuf->Count < 2) {
        ExFreePoolWithTag(outBuf, SC16IS750_POOL_TAG);
        return clockHz;
    }

    PUCHAR bufEnd = (PUCHAR)outBuf + outBuf->Length;
    PACPI_METHOD_ARGUMENT arg = ACPI_EVAL_OUTPUT_BUFFER_ARGUMENTS_BEGIN(outBuf);
    ULONG pairIdx;

    for (pairIdx = 0; pairIdx + 1 < outBuf->Count; pairIdx += 2) {
        size_t uuidArgLen;
        PACPI_METHOD_ARGUMENT pkgArg;
        size_t pkgArgLen;

        if ((PUCHAR)arg + FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) > bufEnd) {
            break;
        }
        uuidArgLen = ACPI_METHOD_ARGUMENT_LENGTH_FROM_ARGUMENT(arg);
        if ((PUCHAR)arg + uuidArgLen > bufEnd) {
            break;
        }

        pkgArg = ACPI_METHOD_NEXT_ARGUMENT(arg);
        if ((PUCHAR)pkgArg + FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) > bufEnd) {
            break;
        }
        pkgArgLen = ACPI_METHOD_ARGUMENT_LENGTH_FROM_ARGUMENT(pkgArg);
        if ((PUCHAR)pkgArg + pkgArgLen > bufEnd) {
            break;
        }

        if (arg->Type == ACPI_METHOD_ARGUMENT_BUFFER &&
            arg->DataLength == sizeof(kAcpiDsdDevicePropsUuid) &&
            RtlEqualMemory(arg->Data, kAcpiDsdDevicePropsUuid, sizeof(kAcpiDsdDevicePropsUuid)) &&
            pkgArg->Type == ACPI_METHOD_ARGUMENT_PACKAGE) {

            PUCHAR pkgEnd = pkgArg->Data + pkgArg->DataLength;
            PACPI_METHOD_ARGUMENT entry = (PACPI_METHOD_ARGUMENT)pkgArg->Data;

            while ((PUCHAR)entry + FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) <= pkgEnd) {
                size_t entryLen = ACPI_METHOD_ARGUMENT_LENGTH_FROM_ARGUMENT(entry);
                if (entryLen == 0 || (PUCHAR)entry + entryLen > pkgEnd) {
                    break;
                }

                if (entry->Type == ACPI_METHOD_ARGUMENT_PACKAGE) {
                    PUCHAR kvEnd = entry->Data + entry->DataLength;
                    PACPI_METHOD_ARGUMENT keyArg = (PACPI_METHOD_ARGUMENT)entry->Data;

                    if ((PUCHAR)keyArg + FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) <= kvEnd) {
                        size_t keyLen = ACPI_METHOD_ARGUMENT_LENGTH_FROM_ARGUMENT(keyArg);
                        if (keyLen > 0 && (PUCHAR)keyArg + keyLen <= kvEnd) {
                            PACPI_METHOD_ARGUMENT valArg = ACPI_METHOD_NEXT_ARGUMENT(keyArg);
                            if ((PUCHAR)valArg + FIELD_OFFSET(ACPI_METHOD_ARGUMENT, Data) <= kvEnd) {
                                size_t valLen = ACPI_METHOD_ARGUMENT_LENGTH_FROM_ARGUMENT(valArg);
                                if (valLen > 0 && (PUCHAR)valArg + valLen <= kvEnd &&
                                    keyArg->Type == ACPI_METHOD_ARGUMENT_STRING &&
                                    ((keyArg->DataLength == 16u && keyArg->Data[15] == '\0') ||
                                     keyArg->DataLength == 15u) &&
                                    RtlEqualMemory(keyArg->Data, "clock-frequency", 15u) &&
                                    valArg->Type == ACPI_METHOD_ARGUMENT_INTEGER &&
                                    valArg->DataLength >= sizeof(ULONG)) {

                                    ULONG parsedFreq = 0u;
                                    BOOLEAN validInt = TRUE;
                                    if (valArg->DataLength >= sizeof(ULONGLONG)) {
                                        ULONGLONG parsed64 = 0u;
                                        RtlCopyMemory(&parsed64, valArg->Data, sizeof(parsed64));
                                        if ((parsed64 >> 32) != 0u) {
                                            validInt = FALSE;
                                        } else {
                                            parsedFreq = (ULONG)parsed64;
                                        }
                                    } else {
                                        RtlCopyMemory(&parsedFreq, valArg->Data, sizeof(parsedFreq));
                                    }

                                    if (validInt &&
                                        parsedFreq >= SC16IS750_MIN_CLOCK_HZ &&
                                        parsedFreq <= SC16IS750_MAX_CLOCK_HZ) {
                                        SC16IS750_BAUD_CONFIG checkBaud;
                                        if (Sc16is750ComputeBaud(parsedFreq, SC16IS750_DEFAULT_BAUD_RATE, &checkBaud)) {
                                            clockHz = parsedFreq;
                                        }
                                    }
                                    break;
                                }
                            }
                        }
                    }
                }

                entry = ACPI_METHOD_NEXT_ARGUMENT(entry);
            }
            break;
        }

        arg = ACPI_METHOD_NEXT_ARGUMENT(pkgArg);
    }

    ExFreePoolWithTag(outBuf, SC16IS750_POOL_TAG);
    return clockHz;
}

// -----------------------------------------------------------------------------
// Notification Dispatch Helper (PASSIVE_LEVEL, hwLock MUST NOT be held!)
// -----------------------------------------------------------------------------

static VOID
Sc16is750DispatchPendingNotifications(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx,
    _In_ BOOLEAN rxAvailable,
    _In_ BOOLEAN txSpaceAvailable,
    _In_ BOOLEAN txDrained,
    _In_ ULONG waitEvents
)
{
    ULONG activeMask;

    if (waitEvents != 0) {
        activeMask = (ULONG)InterlockedOr(&ctx->waitMask, 0);
        if ((waitEvents & activeMask) != 0) {
            SerCx2CompleteWait(ctx->device, waitEvents & activeMask);
        }
    }

    if (rxAvailable) {
        if (InterlockedCompareExchange(&ctx->rxReadyNotifyPending, 0, 1) == 1) {
            SerCx2PioReceiveReady(ctx->pioReceive);
        }
    }

    if (txSpaceAvailable) {
        if (InterlockedCompareExchange(&ctx->txReadyNotifyPending, 0, 1) == 1) {
            SerCx2PioTransmitReady(ctx->pioTransmit);
        }
    }

    if (txDrained) {
        if (InterlockedCompareExchange(&ctx->txDrainPending, 0, 1) == 1) {
            SerCx2PioTransmitDrainFifoComplete(ctx->pioTransmit);
        }
    }
}

// -----------------------------------------------------------------------------
// Passive WorkItem & Drain Timer
// -----------------------------------------------------------------------------

static VOID
Sc16is750EvtDrainTimer(
    _In_ WDFTIMER timer
)
{
    WDFDEVICE device = (WDFDEVICE)WdfTimerGetParentObject(timer);
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    if (InterlockedCompareExchange(&ctx->stopping, 0, 0) != 0) {
        return;
    }

    WdfWorkItemEnqueue(ctx->workItem);
}

static VOID
Sc16is750EvtWorkItem(
    _In_ WDFWORKITEM workItem
)
{
    WDFDEVICE device = (WDFDEVICE)WdfWorkItemGetParentObject(workItem);
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    BOOLEAN doPurge = FALSE;
    ULONG bytesPurged = 0;
    BOOLEAN rxReady = FALSE;
    BOOLEAN txReady = FALSE;
    BOOLEAN txDrained = FALSE;
    BOOLEAN needDrainRetry = FALSE;
    BOOLEAN hwWasReady = FALSE;
    ULONG waitEvents = 0;
    ULONG rxRingCount = 0;
    ULONG txRingCount = 0;
    ULONG txRingFree = 0;

    WdfWaitLockAcquire(ctx->hwLock, NULL);

    // Handle deferred BREAK clear requested by DISPATCH_LEVEL EvtFileClose
    if (InterlockedCompareExchange(&ctx->breakClearPending, 0, 1) == 1) {
        ctx->breakOn = FALSE;
        if (ctx->hwReady) {
            (VOID)Sc16is750UpdateLcrLocked(ctx);
        }
    }

    if (!ctx->hwReady) {
        // Still complete any pending purge cleanly so SerCx2 never hangs
        if (InterlockedCompareExchange(&ctx->txPurgePending, 0, 1) == 1) {
            ULONG submitted = (ULONG)InterlockedOr(&ctx->purgeBytesSubmitted, 0);
            ULONG ringUnsent;

            WdfSpinLockAcquire(ctx->ringLock);
            ringUnsent = Sc16is750RingCount(&ctx->txRing);
            Sc16is750RingClear(&ctx->txRing);
            WdfSpinLockRelease(ctx->ringLock);

            bytesPurged = (ringUnsent < submitted) ? ringUnsent : submitted;
            doPurge = TRUE;
        }
        WdfWaitLockRelease(ctx->hwLock);
        if (doPurge) {
            SerCx2PioTransmitPurgeFifoComplete(ctx->pioTransmit, bytesPurged);
        }
        return;
    }

    hwWasReady = TRUE;

    // 1. Handle pending PIO Transmit Purge FIFO
    if (InterlockedCompareExchange(&ctx->txPurgePending, 0, 1) == 1) {
        UCHAR txLvl = SC16IS750_FIFO_SIZE;
        ULONG submitted = (ULONG)InterlockedOr(&ctx->purgeBytesSubmitted, 0);
        ULONG ringUnsent;
        ULONG hwUnsent = 0;
        ULONG totalUnsent;

        WdfSpinLockAcquire(ctx->ringLock);
        ringUnsent = Sc16is750RingCount(&ctx->txRing);
        Sc16is750RingClear(&ctx->txRing);
        WdfSpinLockRelease(ctx->ringLock);

        if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_TXLVL, &txLvl))) {
            UCHAR freeSlots = Sc16is750ClampFifoLevel(txLvl);
            hwUnsent = SC16IS750_FIFO_SIZE - freeSlots;
        }
        totalUnsent = ringUnsent + hwUnsent;
        bytesPurged = (totalUnsent < submitted) ? totalUnsent : submitted;

        (VOID)Sc16is750WriteRegLocked(
            ctx,
            SC16IS750_REG_FCR,
            (UCHAR)(ctx->cachedFcr | SC16IS750_FCR_TX_RESET));
        InterlockedExchange(&ctx->txEmptyEventArmed, 0);
        doPurge = TRUE;
    }

    // 2. Pump HW RX FIFO -> shadow rxRing (bounded by RXLVL & rxRing free space)
    if (Sc16is750PumpRxHwToRingLocked(ctx) > 0) {
        waitEvents |= SERIAL_EV_RXCHAR;
    }

    // 3. Pump shadow txRing -> HW TX FIFO (bounded by TXLVL)
    (VOID)Sc16is750PumpTxRingToHwLocked(ctx);

    // 4. Snapshot ring levels for SerCx2 ready notifications
    WdfSpinLockAcquire(ctx->ringLock);
    rxRingCount = Sc16is750RingCount(&ctx->rxRing);
    txRingCount = Sc16is750RingCount(&ctx->txRing);
    txRingFree = Sc16is750RingFree(&ctx->txRing);
    WdfSpinLockRelease(ctx->ringLock);

    if (rxRingCount > 0) {
        rxReady = TRUE;
    }
    if (txRingFree > 0) {
        txReady = TRUE;
    }

    // 5. Check LSR / MSR for TX drain, SERIAL_EV_TXEMPTY (strict TEMT), line errors & polling fallback
    {
        ULONG mask = (ULONG)InterlockedOr(&ctx->waitMask, 0);
        BOOLEAN drainPending = (InterlockedOr(&ctx->txDrainPending, 0) != 0);
        BOOLEAN wantTxEmpty = ((mask & SERIAL_EV_TXEMPTY) != 0);
        BOOLEAN txArmed = (InterlockedOr(&ctx->txEmptyEventArmed, 0) != 0);
        BOOLEAN pollMode = (ctx->interrupt == NULL &&
                            InterlockedCompareExchange(&ctx->isOpen, 0, 0) != 0);

        if (drainPending || wantTxEmpty || txArmed ||
            (pollMode && (mask & (SERIAL_EV_ERR | SERIAL_EV_BREAK)) != 0)) {
            UCHAR lsr = 0;
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_LSR, &lsr))) {
                ULONG lsrErrors = Sc16is750LsrToSerialErrors(lsr);
                if (lsrErrors != 0) {
                    InterlockedOr(&ctx->serialErrors, (LONG)lsrErrors);
                }
                waitEvents |= Sc16is750LsrToWaitEvents(lsr);

                if (txRingCount == 0 && (lsr & SC16IS750_LSR_TEMT) != 0) {
                    if (drainPending) {
                        txDrained = TRUE;
                    }
                    if (InterlockedCompareExchange(&ctx->txEmptyEventArmed, 0, 1) == 1) {
                        waitEvents |= SERIAL_EV_TXEMPTY;
                    }
                } else if (drainPending || wantTxEmpty) {
                    if (txRingCount > 0 || (lsr & SC16IS750_LSR_TEMT) == 0) {
                        InterlockedExchange(&ctx->txEmptyEventArmed, 1);
                        needDrainRetry = TRUE;
                    }
                }
            } else if (drainPending) {
                // Hardware I/O failure: complete drain so SerCx2 does not stall
                txDrained = TRUE;
            }
        }

        if (pollMode &&
            (mask & (SERIAL_EV_CTS | SERIAL_EV_DSR | SERIAL_EV_RLSD | SERIAL_EV_RING)) != 0) {
            UCHAR msr = 0;
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_MSR, &msr))) {
                waitEvents |= Sc16is750MsrToWaitEvents(msr);
            }
        }
    }

    // 6. Harvest any wait events latched by EvtInterruptIsr
    waitEvents |= (ULONG)InterlockedExchange(&ctx->pendingWaitEvents, 0);

    // 7. Synchronize IER with current open/ring/wait-mask state
    (VOID)Sc16is750SyncIerLocked(ctx);

    WdfWaitLockRelease(ctx->hwLock);

    // 8. Dispatch SerCx2 notifications AFTER releasing both hwLock and ringLock
    if (doPurge) {
        SerCx2PioTransmitPurgeFifoComplete(ctx->pioTransmit, bytesPurged);
    }

    Sc16is750DispatchPendingNotifications(ctx, rxReady, txReady, txDrained, waitEvents);

    // 9. Schedule drain / polling fallback timer when required
    {
        BOOLEAN needTimer = FALSE;
        ULONG mask = (ULONG)InterlockedOr(&ctx->waitMask, 0);

        if (needDrainRetry &&
            (InterlockedOr(&ctx->txDrainPending, 0) != 0 ||
             ((mask & SERIAL_EV_TXEMPTY) != 0 &&
              InterlockedOr(&ctx->txEmptyEventArmed, 0) != 0))) {
            needTimer = TRUE;
        }

        if (!needTimer &&
            ctx->interrupt == NULL &&
            hwWasReady &&
            InterlockedCompareExchange(&ctx->isOpen, 0, 0) != 0) {
            ULONG curTxCount;

            WdfSpinLockAcquire(ctx->ringLock);
            curTxCount = Sc16is750RingCount(&ctx->txRing);
            WdfSpinLockRelease(ctx->ringLock);

            if (InterlockedOr(&ctx->rxReadyNotifyPending, 0) != 0 ||
                InterlockedOr(&ctx->txReadyNotifyPending, 0) != 0 ||
                InterlockedOr(&ctx->txDrainPending, 0) != 0 ||
                curTxCount > 0 ||
                mask != 0) {
                needTimer = TRUE;
            }
        }

        if (needTimer && InterlockedCompareExchange(&ctx->stopping, 0, 0) == 0) {
            WdfTimerStart(ctx->drainTimer, WDF_REL_TIMEOUT_IN_MS(SC16IS750_DRAIN_POLL_MS));
        }
    }
}

// -----------------------------------------------------------------------------
// Passive-Level Interrupt Service Routine (GpioInt -> PassiveHandling = TRUE)
// Services hardware / pumps ring buffers & latches flags; NEVER calls SerCx2*!
// -----------------------------------------------------------------------------

static BOOLEAN
Sc16is750EvtInterruptIsr(
    _In_ WDFINTERRUPT interrupt,
    _In_ ULONG messageId
)
{
    WDFDEVICE device = WdfInterruptGetDevice(interrupt);
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    BOOLEAN claimed = FALSE;
    ULONG iter;

    UNREFERENCED_PARAMETER(messageId);

    WdfWaitLockAcquire(ctx->hwLock, NULL);

    if (!ctx->hwReady) {
        WdfWaitLockRelease(ctx->hwLock);
        return FALSE;
    }

    // Service and clear all pending IIR interrupt sources before returning TRUE
    for (iter = 0; iter < SC16IS750_MAX_ISR_LOOPS; iter++) {
        UCHAR iir = SC16IS750_IIR_NO_INT_BIT;
        SC16IS750_INT_SOURCE src;

        if (!NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_IIR, &iir))) {
            break;
        }

        src = Sc16is750DecodeIir(iir);
        if (src == Sc16is750IntNone) {
            break;
        }

        claimed = TRUE;

        switch (src) {
        case Sc16is750IntRls: {
            UCHAR lsr = 0;
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_LSR, &lsr))) {
                ULONG lsrErrors = Sc16is750LsrToSerialErrors(lsr);
                ULONG lsrEvents = Sc16is750LsrToWaitEvents(lsr);
                if (lsrErrors != 0) {
                    InterlockedOr(&ctx->serialErrors, (LONG)lsrErrors);
                }
                if (lsrEvents != 0) {
                    InterlockedOr(&ctx->pendingWaitEvents, (LONG)lsrEvents);
                }
                if ((lsr & SC16IS750_LSR_DR) != 0) {
                    if (Sc16is750PumpRxHwToRingLocked(ctx) > 0) {
                        InterlockedOr(&ctx->pendingWaitEvents, (LONG)SERIAL_EV_RXCHAR);
                    }
                }
            }
            break;
        }

        case Sc16is750IntRhr:
        case Sc16is750IntRto: {
            ULONG pulled = Sc16is750PumpRxHwToRingLocked(ctx);
            ULONG rxRingFree;

            if (pulled > 0) {
                InterlockedOr(&ctx->pendingWaitEvents, (LONG)SERIAL_EV_RXCHAR);
            }

            WdfSpinLockAcquire(ctx->ringLock);
            rxRingFree = Sc16is750RingFree(&ctx->rxRing);
            WdfSpinLockRelease(ctx->ringLock);

            // Keep IER.RHR enabled whenever rxRing has space; only mask if rxRing is full
            // (or SPB read could not drain FIFO) so a level-triggered IRQ cannot storm.
            if ((rxRingFree == 0 || pulled == 0) && (ctx->cachedIer & SC16IS750_IER_RHR) != 0) {
                UCHAR newIer = (UCHAR)(ctx->cachedIer & ~SC16IS750_IER_RHR);
                if (NT_SUCCESS(Sc16is750WriteRegLocked(ctx, SC16IS750_REG_IER, newIer))) {
                    ctx->cachedIer = newIer;
                }
            }
            break;
        }

        case Sc16is750IntThr: {
            ULONG pushed = Sc16is750PumpTxRingToHwLocked(ctx);
            ULONG txRingCount;

            WdfSpinLockAcquire(ctx->ringLock);
            txRingCount = Sc16is750RingCount(&ctx->txRing);
            WdfSpinLockRelease(ctx->ringLock);

            // Reading IIR cleared the THR interrupt; if txRing is now empty (or could not write),
            // mask IER.THR so THRE does not re-fire while workItem checks LSR.TEMT.
            if ((txRingCount == 0 || pushed == 0) && (ctx->cachedIer & SC16IS750_IER_THR) != 0) {
                UCHAR newIer = (UCHAR)(ctx->cachedIer & ~SC16IS750_IER_THR);
                if (NT_SUCCESS(Sc16is750WriteRegLocked(ctx, SC16IS750_REG_IER, newIer))) {
                    ctx->cachedIer = newIer;
                }
            }
            if (txRingCount == 0) {
                InterlockedExchange(&ctx->txEmptyEventArmed, 1);
            }
            break;
        }

        case Sc16is750IntMsr: {
            UCHAR msr = 0;
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_MSR, &msr))) {
                ULONG msrEvents = Sc16is750MsrToWaitEvents(msr);
                if (msrEvents != 0) {
                    InterlockedOr(&ctx->pendingWaitEvents, (LONG)msrEvents);
                }
            }
            break;
        }

        case Sc16is750IntIoPin: {
            UCHAR ioState = 0;
            (VOID)Sc16is750ReadRegLocked(ctx, SC16IS750_REG_IOSTATE, &ioState);
            break;
        }

        case Sc16is750IntXoff:
        case Sc16is750IntCtsRts:
        case Sc16is750IntUnknown:
        default:
            break;
        }
    }

    WdfWaitLockRelease(ctx->hwLock);

    // Enqueue passive workitem to deliver SerCx2* notifications outside the WDF interrupt lock
    if (claimed && InterlockedCompareExchange(&ctx->stopping, 0, 0) == 0) {
        WdfWorkItemEnqueue(ctx->workItem);
    }

    return claimed;
}

// -----------------------------------------------------------------------------
// SerCx2 Core Callbacks
// -----------------------------------------------------------------------------

static NTSTATUS
Sc16is750EvtFileOpen(
    _In_ WDFDEVICE device
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    InterlockedExchange(&ctx->serialErrors, 0);
    InterlockedExchange(&ctx->rxReadyNotifyPending, 0);
    InterlockedExchange(&ctx->txReadyNotifyPending, 0);
    InterlockedExchange(&ctx->txDrainPending, 0);
    InterlockedExchange(&ctx->txPurgePending, 0);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    InterlockedExchange(&ctx->pendingWaitEvents, 0);
    InterlockedExchange(&ctx->isOpen, 1);

    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        if (InterlockedCompareExchange(&ctx->breakClearPending, 0, 1) == 1) {
            ctx->breakOn = FALSE;
            (VOID)Sc16is750UpdateLcrLocked(ctx);
        }
        (VOID)Sc16is750SyncIerLocked(ctx);
        WdfWaitLockRelease(ctx->hwLock);
    } else {
        WdfWorkItemEnqueue(ctx->workItem);
    }

    return STATUS_SUCCESS;
}

static VOID
Sc16is750EvtFileClose(
    _In_ WDFDEVICE device
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    InterlockedExchange(&ctx->waitMask, 0);
    InterlockedExchange(&ctx->rxReadyNotifyPending, 0);
    InterlockedExchange(&ctx->txReadyNotifyPending, 0);
    InterlockedExchange(&ctx->txDrainPending, 0);
    InterlockedExchange(&ctx->txPurgePending, 0);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    InterlockedExchange(&ctx->pendingWaitEvents, 0);
    InterlockedExchange(&ctx->isOpen, 0);

    WdfSpinLockAcquire(ctx->ringLock);
    Sc16is750RingClear(&ctx->rxRing);
    Sc16is750RingClear(&ctx->txRing);
    WdfSpinLockRelease(ctx->ringLock);

    if (KeGetCurrentIrql() == PASSIVE_LEVEL) {
        WdfTimerStop(ctx->drainTimer, TRUE);
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        ctx->breakOn = FALSE;
        InterlockedExchange(&ctx->breakClearPending, 0);
        (VOID)Sc16is750UpdateLcrLocked(ctx);
        (VOID)Sc16is750SyncIerLocked(ctx);
        WdfWaitLockRelease(ctx->hwLock);
    } else {
        WdfTimerStop(ctx->drainTimer, FALSE);
        InterlockedExchange(&ctx->breakClearPending, 1);
        WdfWorkItemEnqueue(ctx->workItem);
    }
}

static VOID
Sc16is750EvtSetWaitMask(
    _In_ WDFDEVICE device,
    _In_ WDFREQUEST request,
    _In_ ULONG waitMask
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    InterlockedExchange(&ctx->waitMask, (LONG)waitMask);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    WdfWorkItemEnqueue(ctx->workItem);
    WdfRequestComplete(request, STATUS_SUCCESS);
}

static VOID
Sc16is750EvtPurgeFifos(
    _In_ WDFDEVICE device,
    _In_ BOOLEAN purgeRxFifo,
    _In_ BOOLEAN purgeTxFifo
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    UCHAR fcr;

    WdfWaitLockAcquire(ctx->hwLock, NULL);

    if (purgeRxFifo || purgeTxFifo) {
        WdfSpinLockAcquire(ctx->ringLock);
        if (purgeRxFifo) {
            Sc16is750RingClear(&ctx->rxRing);
        }
        if (purgeTxFifo) {
            Sc16is750RingClear(&ctx->txRing);
        }
        WdfSpinLockRelease(ctx->ringLock);
    }

    if (purgeTxFifo) {
        InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    }

    if (ctx->hwReady && (purgeRxFifo || purgeTxFifo)) {
        fcr = ctx->cachedFcr;
        if (purgeRxFifo) {
            fcr |= SC16IS750_FCR_RX_RESET;
        }
        if (purgeTxFifo) {
            fcr |= SC16IS750_FCR_TX_RESET;
        }
        (VOID)Sc16is750WriteRegLocked(ctx, SC16IS750_REG_FCR, fcr);
    }
    WdfWaitLockRelease(ctx->hwLock);
}

static NTSTATUS
Sc16is750EvtApplyConfig(
    _In_ WDFDEVICE device,
    _In_ PVOID connectionParameters
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    NTSTATUS status;

    WdfWaitLockAcquire(ctx->hwLock, NULL);

    // If SerCx2 passed an ACPI UART SerialBus descriptor, extract its default line parameters
    if (connectionParameters != NULL) {
        PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER rhOut =
            (PRH_QUERY_CONNECTION_PROPERTIES_OUTPUT_BUFFER)connectionParameters;
        if (rhOut->PropertiesLength >= sizeof(PNP_SERIAL_BUS_DESCRIPTOR) + 10) {
            PPNP_SERIAL_BUS_DESCRIPTOR sbDesc =
                (PPNP_SERIAL_BUS_DESCRIPTOR)rhOut->ConnectionProperties;
            if (sbDesc->Tag == SERIAL_BUS_DESCRIPTOR &&
                sbDesc->SerialBusType == SERIAL_BUS_UART_DESCRIPTOR_TYPE &&
                sbDesc->TypeDataLength >= 10) {

                const UCHAR *uartData =
                    (const UCHAR *)sbDesc + sizeof(PNP_SERIAL_BUS_DESCRIPTOR);
                ULONG descBaud = 0;
                USHORT flags = sbDesc->TypeSpecificFlags;
                UCHAR acpiParity = uartData[8];
                UCHAR dataBitsCode = (UCHAR)((flags >> 4) & 0x07u);
                UCHAR stopBitsCode = (UCHAR)((flags >> 2) & 0x03u);
                UCHAR flowCode = (UCHAR)(flags & 0x03u);

                RtlCopyMemory(&descBaud, uartData, sizeof(ULONG));
                if (descBaud > 0) {
                    SC16IS750_BAUD_CONFIG checkBaud;
                    if (Sc16is750ComputeBaud(ctx->clockHz, descBaud, &checkBaud)) {
                        ctx->baudRate = descBaud;
                    }
                }

                if (dataBitsCode <= 3) {
                    ctx->lineControl.WordLength = (UCHAR)(5u + dataBitsCode);
                }

                if (stopBitsCode == 1) {
                    ctx->lineControl.StopBits = STOP_BIT_1;
                } else if (stopBitsCode == 2 && ctx->lineControl.WordLength == 5) {
                    ctx->lineControl.StopBits = STOP_BITS_1_5;
                } else if (stopBitsCode == 3 && ctx->lineControl.WordLength > 5) {
                    ctx->lineControl.StopBits = STOP_BITS_2;
                } else if ((ctx->lineControl.WordLength == 5 &&
                            ctx->lineControl.StopBits == STOP_BITS_2) ||
                           (ctx->lineControl.WordLength > 5 &&
                            ctx->lineControl.StopBits == STOP_BITS_1_5)) {
                    ctx->lineControl.StopBits = STOP_BIT_1;
                }

                // ACPI UART parity: 0=None, 1=Even, 2=Odd, 3=Mark, 4=Space
                switch (acpiParity) {
                case 0:
                    ctx->lineControl.Parity = NO_PARITY;
                    break;
                case 1:
                    ctx->lineControl.Parity = EVEN_PARITY;
                    break;
                case 2:
                    ctx->lineControl.Parity = ODD_PARITY;
                    break;
                case 3:
                    ctx->lineControl.Parity = MARK_PARITY;
                    break;
                case 4:
                    ctx->lineControl.Parity = SPACE_PARITY;
                    break;
                default:
                    break;
                }

                if (flowCode == 1) {
                    ctx->autoRts = TRUE;
                    ctx->autoCts = TRUE;
                    ctx->rtsActive = TRUE;
                    ctx->handFlow.ControlHandShake = SERIAL_CTS_HANDSHAKE;
                    ctx->handFlow.FlowReplace = SERIAL_RTS_HANDSHAKE;
                } else {
                    ctx->autoRts = FALSE;
                    ctx->autoCts = FALSE;
                    ctx->rtsActive = FALSE;
                    ctx->handFlow.ControlHandShake = 0;
                    ctx->handFlow.FlowReplace = 0;
                }
            }
        }
    }

    status = Sc16is750ProgramLineLocked(ctx);

    WdfWaitLockRelease(ctx->hwLock);
    return status;
}

static NTSTATUS
Sc16is750EvtControl(
    _In_ WDFDEVICE device,
    _In_ WDFREQUEST request,
    _In_ size_t outputBufferLength,
    _In_ size_t inputBufferLength,
    _In_ ULONG ioControlCode
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    NTSTATUS status = STATUS_SUCCESS;
    size_t info = 0;
    PVOID buf = NULL;

    UNREFERENCED_PARAMETER(outputBufferLength);
    UNREFERENCED_PARAMETER(inputBufferLength);

    if (KeGetCurrentIrql() != PASSIVE_LEVEL) {
        status = STATUS_INVALID_DEVICE_STATE;
        WdfRequestComplete(request, status);
        return status;
    }

    switch (ioControlCode) {
    case IOCTL_SERIAL_SET_BAUD_RATE: {
        PSERIAL_BAUD_RATE inBaud = NULL;
        SC16IS750_BAUD_CONFIG baudCfg;

        status = WdfRequestRetrieveInputBuffer(request, sizeof(SERIAL_BAUD_RATE), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        inBaud = (PSERIAL_BAUD_RATE)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        if (!Sc16is750ComputeBaud(ctx->clockHz, inBaud->BaudRate, &baudCfg)) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            ULONG prevBaud = ctx->baudRate;
            ctx->baudRate = inBaud->BaudRate;
            status = Sc16is750ProgramLineLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->baudRate = prevBaud;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;
    }

    case IOCTL_SERIAL_GET_BAUD_RATE: {
        PSERIAL_BAUD_RATE outBaud = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_BAUD_RATE), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outBaud = (PSERIAL_BAUD_RATE)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        outBaud->BaudRate = ctx->baudRate;
        WdfWaitLockRelease(ctx->hwLock);
        info = sizeof(SERIAL_BAUD_RATE);
        break;
    }

    case IOCTL_SERIAL_SET_LINE_CONTROL: {
        PSERIAL_LINE_CONTROL inLc = NULL;
        UCHAR testLcr = 0;

        status = WdfRequestRetrieveInputBuffer(request, sizeof(SERIAL_LINE_CONTROL), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        inLc = (PSERIAL_LINE_CONTROL)buf;

        if (!Sc16is750BuildLcr(inLc->WordLength, inLc->StopBits, inLc->Parity, false, &testLcr)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            SERIAL_LINE_CONTROL prevLc = ctx->lineControl;
            ctx->lineControl = *inLc;
            status = Sc16is750UpdateLcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->lineControl = prevLc;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;
    }

    case IOCTL_SERIAL_GET_LINE_CONTROL: {
        PSERIAL_LINE_CONTROL outLc = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_LINE_CONTROL), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outLc = (PSERIAL_LINE_CONTROL)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        *outLc = ctx->lineControl;
        WdfWaitLockRelease(ctx->hwLock);
        info = sizeof(SERIAL_LINE_CONTROL);
        break;
    }

    case IOCTL_SERIAL_SET_DTR:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            BOOLEAN prevDtr = ctx->dtrActive;
            ctx->dtrActive = TRUE;
            status = Sc16is750UpdateMcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->dtrActive = prevDtr;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_CLR_DTR:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            BOOLEAN prevDtr = ctx->dtrActive;
            ctx->dtrActive = FALSE;
            status = Sc16is750UpdateMcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->dtrActive = prevDtr;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_SET_RTS:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        if (ctx->autoRts) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            BOOLEAN prevRts = ctx->rtsActive;
            ctx->rtsActive = TRUE;
            status = Sc16is750UpdateMcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->rtsActive = prevRts;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_CLR_RTS:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        if (ctx->autoRts) {
            status = STATUS_INVALID_PARAMETER;
        } else {
            BOOLEAN prevRts = ctx->rtsActive;
            ctx->rtsActive = FALSE;
            status = Sc16is750UpdateMcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->rtsActive = prevRts;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_GET_DTRRTS: {
        PULONG outDtrRts = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(ULONG), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outDtrRts = (PULONG)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        *outDtrRts = (ctx->dtrActive ? SERIAL_DTR_STATE : 0u) |
                     (ctx->rtsActive ? SERIAL_RTS_STATE : 0u);
        WdfWaitLockRelease(ctx->hwLock);
        info = sizeof(ULONG);
        break;
    }

    case IOCTL_SERIAL_GET_MODEMSTATUS: {
        PULONG outMsr = NULL;
        UCHAR msr = 0;
        ULONG waitEvents = 0;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(ULONG), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outMsr = (PULONG)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        if (ctx->hwReady) {
            status = Sc16is750ReadRegLocked(ctx, SC16IS750_REG_MSR, &msr);
            if (NT_SUCCESS(status)) {
                *outMsr = Sc16is750MsrToModemStatus(msr);
                waitEvents = Sc16is750MsrToWaitEvents(msr);
                info = sizeof(ULONG);
            }
        } else {
            *outMsr = 0;
            info = sizeof(ULONG);
        }
        WdfWaitLockRelease(ctx->hwLock);

        if (waitEvents != 0) {
            Sc16is750DispatchPendingNotifications(ctx, FALSE, FALSE, FALSE, waitEvents);
        }
        break;
    }

    case IOCTL_SERIAL_GET_COMMSTATUS: {
        PSERIAL_STATUS outStat = NULL;
        UCHAR rxLvl = 0;
        UCHAR txLvl = SC16IS750_FIFO_SIZE;
        ULONG rxRingBytes = 0;
        ULONG txRingBytes = 0;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_STATUS), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outStat = (PSERIAL_STATUS)buf;
        RtlZeroMemory(outStat, sizeof(SERIAL_STATUS));

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        WdfSpinLockAcquire(ctx->ringLock);
        rxRingBytes = Sc16is750RingCount(&ctx->rxRing);
        txRingBytes = Sc16is750RingCount(&ctx->txRing);
        WdfSpinLockRelease(ctx->ringLock);

        outStat->AmountInInQueue = rxRingBytes;
        outStat->AmountInOutQueue = txRingBytes;
        if (ctx->hwReady) {
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_RXLVL, &rxLvl))) {
                outStat->AmountInInQueue += Sc16is750ClampFifoLevel(rxLvl);
            }
            if (NT_SUCCESS(Sc16is750ReadRegLocked(ctx, SC16IS750_REG_TXLVL, &txLvl))) {
                outStat->AmountInOutQueue += SC16IS750_FIFO_SIZE - Sc16is750ClampFifoLevel(txLvl);
            }
        }
        WdfWaitLockRelease(ctx->hwLock);

        outStat->Errors = (ULONG)InterlockedExchange(&ctx->serialErrors, 0);
        info = sizeof(SERIAL_STATUS);
        break;
    }

    case IOCTL_SERIAL_GET_PROPERTIES: {
        PSERIAL_COMMPROP outProp = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_COMMPROP), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outProp = (PSERIAL_COMMPROP)buf;
        RtlZeroMemory(outProp, sizeof(SERIAL_COMMPROP));

        outProp->PacketLength = sizeof(SERIAL_COMMPROP);
        outProp->PacketVersion = 2;
        outProp->ServiceMask = SERIAL_SP_SERIALCOMM;
        outProp->MaxTxQueue = 0;
        outProp->MaxRxQueue = 0;
        outProp->MaxBaud = SERIAL_BAUD_USER;
        outProp->ProvSubType = SERIAL_SP_RS232;
        outProp->ProvCapabilities =
            SERIAL_PCF_DTRDSR |
            SERIAL_PCF_RTSCTS |
            SERIAL_PCF_CD |
            SERIAL_PCF_PARITY_CHECK |
            SERIAL_PCF_TOTALTIMEOUTS |
            SERIAL_PCF_INTTIMEOUTS;
        outProp->SettableParams =
            SERIAL_SP_PARITY |
            SERIAL_SP_BAUD |
            SERIAL_SP_DATABITS |
            SERIAL_SP_STOPBITS |
            SERIAL_SP_HANDSHAKING |
            SERIAL_SP_PARITY_CHECK |
            SERIAL_SP_CARRIER_DETECT;
        outProp->SettableBaud =
            SERIAL_BAUD_300 | SERIAL_BAUD_600 | SERIAL_BAUD_1200 |
            SERIAL_BAUD_1800 | SERIAL_BAUD_2400 | SERIAL_BAUD_4800 |
            SERIAL_BAUD_7200 | SERIAL_BAUD_9600 | SERIAL_BAUD_14400 |
            SERIAL_BAUD_19200 | SERIAL_BAUD_38400 | SERIAL_BAUD_56K |
            SERIAL_BAUD_57600 | SERIAL_BAUD_115200 | SERIAL_BAUD_128K |
            SERIAL_BAUD_USER;
        outProp->SettableData =
            SERIAL_DATABITS_5 | SERIAL_DATABITS_6 |
            SERIAL_DATABITS_7 | SERIAL_DATABITS_8;
        outProp->SettableStopParity =
            SERIAL_STOPBITS_10 | SERIAL_STOPBITS_15 | SERIAL_STOPBITS_20 |
            SERIAL_PARITY_NONE | SERIAL_PARITY_ODD | SERIAL_PARITY_EVEN |
            SERIAL_PARITY_MARK | SERIAL_PARITY_SPACE;
        outProp->CurrentTxQueue = SC16IS750_RING_CAPACITY;
        outProp->CurrentRxQueue = SC16IS750_RING_CAPACITY;

        info = sizeof(SERIAL_COMMPROP);
        break;
    }

    case IOCTL_SERIAL_GET_HANDFLOW: {
        PSERIAL_HANDFLOW outHf = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_HANDFLOW), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outHf = (PSERIAL_HANDFLOW)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        *outHf = ctx->handFlow;
        WdfWaitLockRelease(ctx->hwLock);
        info = sizeof(SERIAL_HANDFLOW);
        break;
    }

    case IOCTL_SERIAL_SET_HANDFLOW: {
        PSERIAL_HANDFLOW inHf = NULL;
        SC16IS750_HANDFLOW_PLAN plan;

        status = WdfRequestRetrieveInputBuffer(request, sizeof(SERIAL_HANDFLOW), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        inHf = (PSERIAL_HANDFLOW)buf;

        if (!Sc16is750PlanHandflow(inHf->ControlHandShake, inHf->FlowReplace, &plan)) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            SERIAL_HANDFLOW prevHf = ctx->handFlow;
            BOOLEAN prevAutoCts = ctx->autoCts;
            BOOLEAN prevAutoRts = ctx->autoRts;
            BOOLEAN prevDtr = ctx->dtrActive;
            BOOLEAN prevRts = ctx->rtsActive;

            ctx->handFlow = *inHf;
            ctx->autoCts = plan.autoCts ? TRUE : FALSE;
            ctx->autoRts = plan.autoRts ? TRUE : FALSE;
            ctx->dtrActive = plan.dtrActive ? TRUE : FALSE;
            ctx->rtsActive = plan.rtsActive ? TRUE : FALSE;
            status = Sc16is750ProgramLineLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->handFlow = prevHf;
                ctx->autoCts = prevAutoCts;
                ctx->autoRts = prevAutoRts;
                ctx->dtrActive = prevDtr;
                ctx->rtsActive = prevRts;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;
    }

    case IOCTL_SERIAL_SET_BREAK_ON:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            BOOLEAN prevBreak = ctx->breakOn;
            ctx->breakOn = TRUE;
            status = Sc16is750UpdateLcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->breakOn = prevBreak;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_SET_BREAK_OFF:
        WdfWaitLockAcquire(ctx->hwLock, NULL);
        {
            BOOLEAN prevBreak = ctx->breakOn;
            ctx->breakOn = FALSE;
            status = Sc16is750UpdateLcrLocked(ctx);
            if (!NT_SUCCESS(status)) {
                ctx->breakOn = prevBreak;
            }
        }
        WdfWaitLockRelease(ctx->hwLock);
        break;

    case IOCTL_SERIAL_GET_CHARS: {
        PSERIAL_CHARS outChars = NULL;

        status = WdfRequestRetrieveOutputBuffer(request, sizeof(SERIAL_CHARS), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        outChars = (PSERIAL_CHARS)buf;

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        *outChars = ctx->specialChars;
        WdfWaitLockRelease(ctx->hwLock);
        info = sizeof(SERIAL_CHARS);
        break;
    }

    case IOCTL_SERIAL_SET_CHARS: {
        PSERIAL_CHARS inChars = NULL;

        status = WdfRequestRetrieveInputBuffer(request, sizeof(SERIAL_CHARS), &buf, NULL);
        if (!NT_SUCCESS(status)) {
            break;
        }
        inChars = (PSERIAL_CHARS)buf;

        if (inChars->XonChar != 0u && inChars->XonChar == inChars->XoffChar) {
            status = STATUS_INVALID_PARAMETER;
            break;
        }

        WdfWaitLockAcquire(ctx->hwLock, NULL);
        ctx->specialChars = *inChars;
        WdfWaitLockRelease(ctx->hwLock);
        break;
    }

    default:
        status = STATUS_NOT_SUPPORTED;
        break;
    }

    WdfRequestCompleteWithInformation(request, status, info);
    return status;
}

// -----------------------------------------------------------------------------
// SerCx2 PIO Receive Callbacks
// -----------------------------------------------------------------------------

static ULONG
Sc16is750EvtPioReceiveReadBuffer(
    _In_ SERCX2PIORECEIVE pioReceive,
    _Out_writes_(length) PUCHAR buffer,
    _In_ ULONG length
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioReceive)->devCtx;
    ULONG popped;

    if (buffer == NULL || length == 0) {
        return 0;
    }

    // Non-blocking shadow ring-buffer pop (safe at BOTH PASSIVE_LEVEL and DISPATCH_LEVEL)
    WdfSpinLockAcquire(ctx->ringLock);
    popped = Sc16is750RingPop(&ctx->rxRing, buffer, length);
    WdfSpinLockRelease(ctx->ringLock);

    if (popped > 0) {
        WdfWorkItemEnqueue(ctx->workItem);
    }
    return popped;
}

static VOID
Sc16is750EvtPioReceiveEnableReadyNotification(
    _In_ SERCX2PIORECEIVE pioReceive
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioReceive)->devCtx;

    InterlockedExchange(&ctx->rxReadyNotifyPending, 1);
    WdfWorkItemEnqueue(ctx->workItem);
}

static BOOLEAN
Sc16is750EvtPioReceiveCancelReadyNotification(
    _In_ SERCX2PIORECEIVE pioReceive
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioReceive)->devCtx;
    BOOLEAN canceled = (InterlockedCompareExchange(&ctx->rxReadyNotifyPending, 0, 1) == 1);

    if (canceled) {
        WdfWorkItemEnqueue(ctx->workItem);
    }
    return canceled;
}

// -----------------------------------------------------------------------------
// SerCx2 PIO Transmit Callbacks
// -----------------------------------------------------------------------------

static ULONG
Sc16is750EvtPioTransmitWriteBuffer(
    _In_ SERCX2PIOTRANSMIT pioTransmit,
    _In_reads_(length) PUCHAR buffer,
    _In_ ULONG length
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;
    ULONG pushed;

    if (buffer == NULL || length == 0) {
        return 0;
    }

    // Non-blocking shadow ring-buffer push (safe at BOTH PASSIVE_LEVEL and DISPATCH_LEVEL)
    WdfSpinLockAcquire(ctx->ringLock);
    pushed = Sc16is750RingPush(&ctx->txRing, buffer, length);
    WdfSpinLockRelease(ctx->ringLock);

    if (pushed > 0) {
        InterlockedExchange(&ctx->txEmptyEventArmed, 1);
        WdfWorkItemEnqueue(ctx->workItem);
    }
    return pushed;
}

static VOID
Sc16is750EvtPioTransmitEnableReadyNotification(
    _In_ SERCX2PIOTRANSMIT pioTransmit
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;

    InterlockedExchange(&ctx->txReadyNotifyPending, 1);
    WdfWorkItemEnqueue(ctx->workItem);
}

static BOOLEAN
Sc16is750EvtPioTransmitCancelReadyNotification(
    _In_ SERCX2PIOTRANSMIT pioTransmit
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;
    BOOLEAN canceled = (InterlockedCompareExchange(&ctx->txReadyNotifyPending, 0, 1) == 1);

    if (canceled) {
        WdfWorkItemEnqueue(ctx->workItem);
    }
    return canceled;
}

static VOID
Sc16is750EvtPioTransmitDrainFifo(
    _In_ SERCX2PIOTRANSMIT pioTransmit
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;

    InterlockedExchange(&ctx->txDrainPending, 1);
    WdfWorkItemEnqueue(ctx->workItem);
}

static BOOLEAN
Sc16is750EvtPioTransmitCancelDrainFifo(
    _In_ SERCX2PIOTRANSMIT pioTransmit
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;
    BOOLEAN canceled = (InterlockedCompareExchange(&ctx->txDrainPending, 0, 1) == 1);

    if (canceled) {
        WdfTimerStop(ctx->drainTimer, FALSE);
        WdfWorkItemEnqueue(ctx->workItem);
    }
    return canceled;
}

static VOID
Sc16is750EvtPioTransmitPurgeFifo(
    _In_ SERCX2PIOTRANSMIT pioTransmit,
    _In_ ULONG bytesAlreadyTransmittedToHardware
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetPioContext(pioTransmit)->devCtx;

    InterlockedExchange(&ctx->purgeBytesSubmitted, (LONG)bytesAlreadyTransmittedToHardware);
    InterlockedExchange(&ctx->txPurgePending, 1);
    WdfWorkItemEnqueue(ctx->workItem);
}

// -----------------------------------------------------------------------------
// PnP / Power Callbacks
// -----------------------------------------------------------------------------

static NTSTATUS
Sc16is750EvtDevicePrepareHardware(
    _In_ WDFDEVICE device,
    _In_ WDFCMRESLIST resourcesRaw,
    _In_ WDFCMRESLIST resourcesTranslated
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    ULONG count = WdfCmResourceListGetCount(resourcesTranslated);
    ULONG idx;
    BOOLEAN foundSpb = FALSE;
    PCM_PARTIAL_RESOURCE_DESCRIPTOR intRaw = NULL;
    PCM_PARTIAL_RESOURCE_DESCRIPTOR intTrans = NULL;
    WCHAR pathBuf[RESOURCE_HUB_PATH_CHARS];
    UNICODE_STRING spbPath;
    WDF_IO_TARGET_OPEN_PARAMS openParams;
    WDF_OBJECT_ATTRIBUTES targetAttrs;
    NTSTATUS status;

    ctx->busType = Sc16is750BusUnknown;
    ctx->spbConnId.QuadPart = 0;

    for (idx = 0; idx < count; idx++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR desc = WdfCmResourceListGetDescriptor(resourcesTranslated, idx);
        if (desc == NULL) {
            continue;
        }

        if (!foundSpb &&
            desc->Type == CmResourceTypeConnection &&
            desc->u.Connection.Class == CM_RESOURCE_CONNECTION_CLASS_SERIAL) {

            if (desc->u.Connection.Type == CM_RESOURCE_CONNECTION_TYPE_SERIAL_I2C) {
                ctx->busType = Sc16is750BusI2c;
                ctx->spbConnId.LowPart = desc->u.Connection.IdLowPart;
                ctx->spbConnId.HighPart = desc->u.Connection.IdHighPart;
                foundSpb = TRUE;
            } else if (desc->u.Connection.Type == CM_RESOURCE_CONNECTION_TYPE_SERIAL_SPI) {
                ctx->busType = Sc16is750BusSpi;
                ctx->spbConnId.LowPart = desc->u.Connection.IdLowPart;
                ctx->spbConnId.HighPart = desc->u.Connection.IdHighPart;
                foundSpb = TRUE;
            }
        } else if (desc->Type == CmResourceTypeInterrupt && intTrans == NULL) {
            intTrans = desc;
            intRaw = WdfCmResourceListGetDescriptor(resourcesRaw, idx);
        }
    }

    if (!foundSpb) {
        KdPrint(("sc16is750: No I2C or SPI SPB connection resource found\n"));
        return STATUS_DEVICE_CONFIGURATION_ERROR;
    }

    // Read crystal frequency from ACPI _DSD ("clock-frequency"), falling back to 24/64 MHz
    ctx->clockHz = Sc16is750QueryAcpiClockFrequency(device, ctx->busType);

    // Open SPB I/O target via Resource Hub
    RtlInitEmptyUnicodeString(&spbPath, pathBuf, sizeof(pathBuf));
    status = RESOURCE_HUB_CREATE_PATH_FROM_ID(
        &spbPath,
        ctx->spbConnId.LowPart,
        ctx->spbConnId.HighPart);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: RESOURCE_HUB_CREATE_PATH_FROM_ID failed (0x%08X)\n", status));
        return status;
    }

    WDF_OBJECT_ATTRIBUTES_INIT(&targetAttrs);
    targetAttrs.ParentObject = device;
    status = WdfIoTargetCreate(device, &targetAttrs, &ctx->spbTarget);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    WDF_IO_TARGET_OPEN_PARAMS_INIT_OPEN_BY_NAME(
        &openParams,
        &spbPath,
        GENERIC_READ | GENERIC_WRITE);
    openParams.ShareAccess = 0;
    openParams.CreateDisposition = FILE_OPEN;
    openParams.FileAttributes = FILE_ATTRIBUTE_NORMAL;

    status = WdfIoTargetOpen(ctx->spbTarget, &openParams);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: WdfIoTargetOpen failed (0x%08X)\n", status));
        WdfObjectDelete(ctx->spbTarget);
        ctx->spbTarget = NULL;
        return status;
    }

    // Connect GpioInt with PassiveHandling = TRUE so ISR can perform synchronous SPB I/O
    if (intRaw != NULL && intTrans != NULL) {
        WDF_INTERRUPT_CONFIG intConfig;

        WDF_INTERRUPT_CONFIG_INIT(&intConfig, Sc16is750EvtInterruptIsr, NULL);
        intConfig.PassiveHandling = TRUE;
        intConfig.InterruptRaw = intRaw;
        intConfig.InterruptTranslated = intTrans;

        status = WdfInterruptCreate(device, &intConfig, WDF_NO_OBJECT_ATTRIBUTES, &ctx->interrupt);
        if (!NT_SUCCESS(status)) {
            KdPrint(("sc16is750: WdfInterruptCreate failed (0x%08X)\n", status));
            WdfIoTargetClose(ctx->spbTarget);
            WdfObjectDelete(ctx->spbTarget);
            ctx->spbTarget = NULL;
            return status;
        }
    }

    KdPrint(("sc16is750: PrepareHardware ok (bus=%s, xtal=%u Hz, irq=%s)\n",
             (ctx->busType == Sc16is750BusSpi) ? "SPI" : "I2C",
             ctx->clockHz,
             (ctx->interrupt != NULL) ? "yes" : "no"));
    return STATUS_SUCCESS;
}

static NTSTATUS
Sc16is750EvtDeviceReleaseHardware(
    _In_ WDFDEVICE device,
    _In_ WDFCMRESLIST resourcesTranslated
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);

    UNREFERENCED_PARAMETER(resourcesTranslated);

    // 1. Mark stopping / hardware not ready and clear drain state under hwLock
    WdfWaitLockAcquire(ctx->hwLock, NULL);
    InterlockedExchange(&ctx->stopping, 1);
    ctx->hwReady = FALSE;
    InterlockedExchange(&ctx->txDrainPending, 0);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    WdfWaitLockRelease(ctx->hwLock);

    // 2. Stop timer -> flush workitem -> stop timer -> trailing flush workitem
    WdfTimerStop(ctx->drainTimer, TRUE);
    WdfWorkItemFlush(ctx->workItem);
    WdfTimerStop(ctx->drainTimer, TRUE);
    WdfWorkItemFlush(ctx->workItem);

    // 3. Delete interrupt before closing SPB target
    if (ctx->interrupt != NULL) {
        WdfObjectDelete(ctx->interrupt);
        ctx->interrupt = NULL;
    }

    // 4. Close & delete SPB target
    if (ctx->spbTarget != NULL) {
        WdfIoTargetClose(ctx->spbTarget);
        WdfObjectDelete(ctx->spbTarget);
        ctx->spbTarget = NULL;
    }

    // 5. Remove HKLM\HARDWARE\DEVICEMAP\SERIALCOMM entry and \DosDevices\<PortName> symlink
    if (ctx->serialCommRegistered) {
        (VOID)RtlDeleteRegistryValue(
            RTL_REGISTRY_DEVICEMAP,
            L"SERIALCOMM",
            ctx->serialCommKeyName);
        ctx->serialCommRegistered = FALSE;
    }

    if (ctx->symLinkCreated) {
        UNICODE_STRING dosLink;

        ctx->dosSymLinkName[RTL_NUMBER_OF(ctx->dosSymLinkName) - 1u] = L'\0';
        RtlInitUnicodeString(&dosLink, ctx->dosSymLinkName);
        (VOID)IoDeleteSymbolicLink(&dosLink);
        ctx->symLinkCreated = FALSE;
    }

    return STATUS_SUCCESS;
}

static VOID
Sc16is750EnsureSerCxFriendlyName(
    _In_ WDFDEVICE device
)
{
    DECLARE_CONST_UNICODE_STRING(friendlyNameValue, L"SerCxFriendlyName");
    DECLARE_CONST_UNICODE_STRING(portNameValue, L"PortName");
    DECLARE_CONST_UNICODE_STRING(fallbackFriendlyName, L"SC16IS750");
    WDFKEY hKey = NULL;
    WCHAR existingBuf[64];
    UNICODE_STRING existingStr;
    WCHAR portNameBuf[32];
    UNICODE_STRING portNameStr;
    NTSTATUS status;

    status = WdfDeviceOpenRegistryKey(
        device,
        PLUGPLAY_REGKEY_DEVICE,
        KEY_READ | KEY_WRITE,
        WDF_NO_OBJECT_ATTRIBUTES,
        &hKey);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: WdfDeviceOpenRegistryKey(SerCxFriendlyName) failed (0x%08X)\n", status));
        return;
    }

    // Preserve any existing non-empty SerCxFriendlyName
    RtlZeroMemory(existingBuf, sizeof(existingBuf));
    RtlInitEmptyUnicodeString(&existingStr, existingBuf, (USHORT)sizeof(existingBuf));
    status = WdfRegistryQueryUnicodeString(hKey, &friendlyNameValue, NULL, &existingStr);
    if (status == STATUS_BUFFER_OVERFLOW || status == STATUS_BUFFER_TOO_SMALL) {
        WdfRegistryClose(hKey);
        return;
    }
    if (NT_SUCCESS(status) &&
        existingStr.Length <= sizeof(existingBuf) &&
        (existingStr.Length % sizeof(WCHAR)) == 0u) {
        size_t existingChars = (size_t)(existingStr.Length / sizeof(WCHAR));
        while (existingChars > 0u && existingBuf[existingChars - 1u] == L'\0') {
            existingChars--;
        }
        if (existingChars > 0u) {
            WdfRegistryClose(hKey);
            return;
        }
    }

    // Populate SerCxFriendlyName from validated PortName if present; otherwise use fallback
    // so SerCx2InitializeDevice registers GUID_DEVINTERFACE_COMPORT with ReferenceString L"SERCX".
    RtlZeroMemory(portNameBuf, sizeof(portNameBuf));
    RtlInitEmptyUnicodeString(&portNameStr, portNameBuf, (USHORT)sizeof(portNameBuf));
    status = WdfRegistryQueryUnicodeString(hKey, &portNameValue, NULL, &portNameStr);
    if (NT_SUCCESS(status) &&
        portNameStr.Length <= sizeof(portNameBuf) &&
        (portNameStr.Length % sizeof(WCHAR)) == 0u) {
        size_t portNameChars = (size_t)(portNameStr.Length / sizeof(WCHAR));
        while (portNameChars > 0u && portNameBuf[portNameChars - 1u] == L'\0') {
            portNameChars--;
        }
        if (Sc16is750ValidatePortNameW((const uint16_t *)portNameBuf, portNameChars)) {
            portNameBuf[portNameChars] = L'\0';
            portNameStr.Length = (USHORT)(portNameChars * sizeof(WCHAR));
            status = WdfRegistryAssignUnicodeString(hKey, &friendlyNameValue, &portNameStr);
            if (!NT_SUCCESS(status)) {
                KdPrint(("sc16is750: WdfRegistryAssignUnicodeString(SerCxFriendlyName=%wZ) failed (0x%08X)\n",
                         &portNameStr, status));
            }
            WdfRegistryClose(hKey);
            return;
        }
    }

    status = WdfRegistryAssignUnicodeString(hKey, &friendlyNameValue, &fallbackFriendlyName);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: WdfRegistryAssignUnicodeString(SerCxFriendlyName=SC16IS750) failed (0x%08X)\n",
                 status));
    }
    WdfRegistryClose(hKey);
}

static VOID
Sc16is750PublishComPortIfNeeded(
    _In_ PSC16IS750_DEVICE_CONTEXT ctx
)
{
    DECLARE_CONST_UNICODE_STRING(portNameValue, L"PortName");
    WDFKEY hKey = NULL;
    WCHAR portNameBuf[32];
    UNICODE_STRING portNameStr;
    size_t portNameChars;
    WCHAR pdoNameBuf[SC16IS750_PDO_NAME_CHARS];
    UNICODE_STRING pdoNameStr;
    ULONG propLen = 0;
    size_t pdoChars;
    NTSTATUS status;

    if (ctx->comPortUnavailable || (ctx->symLinkCreated && ctx->serialCommRegistered)) {
        return;
    }

    status = WdfDeviceOpenRegistryKey(
        ctx->device,
        PLUGPLAY_REGKEY_DEVICE,
        KEY_READ,
        WDF_NO_OBJECT_ATTRIBUTES,
        &hKey);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: WdfDeviceOpenRegistryKey failed (0x%08X)\n", status));
        if (status == STATUS_OBJECT_NAME_NOT_FOUND) {
            ctx->comPortUnavailable = TRUE;
        }
        return;
    }

    RtlZeroMemory(portNameBuf, sizeof(portNameBuf));
    RtlInitEmptyUnicodeString(&portNameStr, portNameBuf, (USHORT)sizeof(portNameBuf));
    status = WdfRegistryQueryUnicodeString(hKey, &portNameValue, NULL, &portNameStr);
    WdfRegistryClose(hKey);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: PortName registry query failed (0x%08X)\n", status));
        if (status == STATUS_OBJECT_NAME_NOT_FOUND ||
            status == STATUS_BUFFER_OVERFLOW ||
            status == STATUS_BUFFER_TOO_SMALL ||
            status == STATUS_OBJECT_TYPE_MISMATCH) {
            ctx->comPortUnavailable = TRUE;
        }
        return;
    }

    if (portNameStr.Length > sizeof(portNameBuf) ||
        (portNameStr.Length % sizeof(WCHAR)) != 0u) {
        KdPrint(("sc16is750: PortName has invalid byte length (%hu)\n", portNameStr.Length));
        ctx->comPortUnavailable = TRUE;
        return;
    }

    portNameChars = (size_t)(portNameStr.Length / sizeof(WCHAR));
    while (portNameChars > 0u && portNameBuf[portNameChars - 1u] == L'\0') {
        portNameChars--;
    }

    if (!Sc16is750ValidatePortNameW((const uint16_t *)portNameBuf, portNameChars)) {
        KdPrint(("sc16is750: PortName validation rejected (chars=%u)\n", (ULONG)portNameChars));
        ctx->comPortUnavailable = TRUE;
        return;
    }

    portNameBuf[portNameChars] = L'\0';
    portNameStr.Length = (USHORT)(portNameChars * sizeof(WCHAR));

    // Query PDO NT device name; required so \DosDevices\<PortName> targets <PdoName>\SERCX
    RtlZeroMemory(pdoNameBuf, sizeof(pdoNameBuf));
    status = WdfDeviceQueryProperty(
        ctx->device,
        DevicePropertyPhysicalDeviceObjectName,
        (ULONG)(sizeof(pdoNameBuf) - sizeof(WCHAR)),
        pdoNameBuf,
        &propLen);
    if (!NT_SUCCESS(status) ||
        propLen < sizeof(WCHAR) ||
        propLen > sizeof(pdoNameBuf) ||
        (propLen % sizeof(WCHAR)) != 0u) {
        KdPrint(("sc16is750: DevicePropertyPhysicalDeviceObjectName failed (status=0x%08X, len=%u)\n",
                 status, propLen));
        if (status == STATUS_BUFFER_TOO_SMALL || status == STATUS_BUFFER_OVERFLOW) {
            ctx->comPortUnavailable = TRUE;
        }
        return;
    }

    pdoChars = (size_t)(propLen / sizeof(WCHAR));
    while (pdoChars > 0u && pdoNameBuf[pdoChars - 1u] == L'\0') {
        pdoChars--;
    }
    if (pdoChars == 0u || pdoChars >= RTL_NUMBER_OF(pdoNameBuf)) {
        KdPrint(("sc16is750: PDO name is empty or out of bounds (chars=%u)\n", (ULONG)pdoChars));
        ctx->comPortUnavailable = TRUE;
        return;
    }
    pdoNameBuf[pdoChars] = L'\0';
    RtlInitEmptyUnicodeString(&pdoNameStr, pdoNameBuf, (USHORT)sizeof(pdoNameBuf));
    pdoNameStr.Length = (USHORT)(pdoChars * sizeof(WCHAR));

    if (!ctx->symLinkCreated) {
        WCHAR dosLinkBuf[SC16IS750_DOS_SYMLINK_CHARS];
        WCHAR targetBuf[SC16IS750_SERIALCOMM_KEY_CHARS];
        UNICODE_STRING dosLink;
        UNICODE_STRING targetWithSercx;

        RtlZeroMemory(dosLinkBuf, sizeof(dosLinkBuf));
        RtlInitEmptyUnicodeString(
            &dosLink,
            dosLinkBuf,
            (USHORT)(sizeof(dosLinkBuf) - sizeof(WCHAR)));
        status = RtlAppendUnicodeToString(&dosLink, L"\\DosDevices\\");
        if (NT_SUCCESS(status)) {
            status = RtlAppendUnicodeStringToString(&dosLink, &portNameStr);
        }
        if (!NT_SUCCESS(status)) {
            KdPrint(("sc16is750: Failed to format DosDevices path (0x%08X)\n", status));
            ctx->comPortUnavailable = TRUE;
            return;
        }
        dosLinkBuf[dosLink.Length / sizeof(WCHAR)] = L'\0';

        RtlZeroMemory(targetBuf, sizeof(targetBuf));
        RtlInitEmptyUnicodeString(
            &targetWithSercx,
            targetBuf,
            (USHORT)(sizeof(targetBuf) - sizeof(WCHAR)));
        status = RtlAppendUnicodeStringToString(&targetWithSercx, &pdoNameStr);
        if (NT_SUCCESS(status)) {
            status = RtlAppendUnicodeToString(&targetWithSercx, L"\\SERCX");
        }
        if (!NT_SUCCESS(status)) {
            KdPrint(("sc16is750: Failed to format SERCX target path (0x%08X)\n", status));
            ctx->comPortUnavailable = TRUE;
            return;
        }
        targetBuf[targetWithSercx.Length / sizeof(WCHAR)] = L'\0';

        status = IoCreateSymbolicLink(&dosLink, &targetWithSercx);
        if (!NT_SUCCESS(status)) {
            KdPrint(("sc16is750: IoCreateSymbolicLink(%wZ -> %wZ) failed (0x%08X)\n",
                     &dosLink, &targetWithSercx, status));
            ctx->comPortUnavailable = TRUE;
            return;
        }

        RtlZeroMemory(ctx->dosSymLinkName, sizeof(ctx->dosSymLinkName));
        RtlCopyMemory(ctx->dosSymLinkName, dosLinkBuf, (size_t)dosLink.Length + sizeof(WCHAR));
        ctx->symLinkCreated = TRUE;
    }

    if (ctx->symLinkCreated && !ctx->serialCommRegistered) {
        RtlZeroMemory(ctx->serialCommKeyName, sizeof(ctx->serialCommKeyName));
        RtlCopyMemory(ctx->serialCommKeyName, pdoNameBuf, (pdoChars + 1u) * sizeof(WCHAR));

        status = RtlWriteRegistryValue(
            RTL_REGISTRY_DEVICEMAP,
            L"SERIALCOMM",
            ctx->serialCommKeyName,
            REG_SZ,
            portNameBuf,
            (ULONG)((portNameChars + 1u) * sizeof(WCHAR)));
        if (NT_SUCCESS(status)) {
            ctx->serialCommRegistered = TRUE;
        } else {
            KdPrint(("sc16is750: RtlWriteRegistryValue(SERIALCOMM, %ws=%ws) failed (0x%08X)\n",
                     ctx->serialCommKeyName, portNameBuf, status));
        }
    }
}

static NTSTATUS
Sc16is750EvtDeviceD0Entry(
    _In_ WDFDEVICE device,
    _In_ WDF_POWER_DEVICE_STATE previousState
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    LARGE_INTEGER resetDelay;
    UCHAR probeVal = 0;
    NTSTATUS status;

    UNREFERENCED_PARAMETER(previousState);

    WdfWaitLockAcquire(ctx->hwLock, NULL);

    // 1. Issue software reset via IOCONTROL.SRESET (0x0E bit 3).
    //    On I2C, the chip resets immediately and may NACK the reset write — tolerate error.
    (VOID)Sc16is750WriteRegLocked(ctx, SC16IS750_REG_IOCONTROL, SC16IS750_IOCONTROL_SRESET);

    // Brief 5 ms stabilization delay after software reset
    resetDelay.QuadPart = -50000LL;
    KeDelayExecutionThread(KernelMode, FALSE, &resetDelay);

    // 2. Verify chip presence via scratchpad (SPR) write/readback probe
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_SPR, 0x5Au);
    if (NT_SUCCESS(status)) {
        status = Sc16is750ReadRegLocked(ctx, SC16IS750_REG_SPR, &probeVal);
    }
    if (!NT_SUCCESS(status) || probeVal != 0x5Au) {
        KdPrint(("sc16is750: SPR probe #1 failed (status=0x%08X, got=0x%02X)\n", status, probeVal));
        ctx->hwReady = FALSE;
        WdfWaitLockRelease(ctx->hwLock);
        return NT_SUCCESS(status) ? STATUS_DEVICE_DOES_NOT_EXIST : status;
    }

    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_SPR, 0xA5u);
    if (NT_SUCCESS(status)) {
        status = Sc16is750ReadRegLocked(ctx, SC16IS750_REG_SPR, &probeVal);
    }
    if (!NT_SUCCESS(status) || probeVal != 0xA5u) {
        KdPrint(("sc16is750: SPR probe #2 failed (status=0x%08X, got=0x%02X)\n", status, probeVal));
        ctx->hwReady = FALSE;
        WdfWaitLockRelease(ctx->hwLock);
        return NT_SUCCESS(status) ? STATUS_DEVICE_DOES_NOT_EXIST : status;
    }

    // 3. Ensure UART TX/RX are enabled in EFCR (0x0F)
    status = Sc16is750WriteRegLocked(ctx, SC16IS750_REG_EFCR, 0x00u);
    if (!NT_SUCCESS(status)) {
        ctx->hwReady = FALSE;
        WdfWaitLockRelease(ctx->hwLock);
        return status;
    }

    // 4. Clear stopping, mark ready, apply line config (EFR.ENHANCED_EN, DLL/DLH/LCR/MCR),
    //    and program TCR (resume=16B, halt=48B) for Auto-RTS hardware flow control
    InterlockedExchange(&ctx->stopping, 0);
    ctx->hwReady = TRUE;
    ctx->cachedIer = 0xFFu; // Force IER write on sync

    status = Sc16is750ProgramLineLocked(ctx);
    if (!NT_SUCCESS(status)) {
        ctx->hwReady = FALSE;
        InterlockedExchange(&ctx->stopping, 1);
        WdfWaitLockRelease(ctx->hwLock);
        return status;
    }

    status = Sc16is750ProgramTcrLocked(ctx);
    if (!NT_SUCCESS(status)) {
        ctx->hwReady = FALSE;
        InterlockedExchange(&ctx->stopping, 1);
        WdfWaitLockRelease(ctx->hwLock);
        return status;
    }

    // 5. Enable and flush 64-byte RX & TX FIFOs (RX trig=16, TX trig=32) and clear shadow rings
    WdfSpinLockAcquire(ctx->ringLock);
    Sc16is750RingClear(&ctx->rxRing);
    Sc16is750RingClear(&ctx->txRing);
    WdfSpinLockRelease(ctx->ringLock);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    InterlockedExchange(&ctx->pendingWaitEvents, 0);

    ctx->cachedFcr = Sc16is750BuildFcr(
        true,
        false,
        false,
        SC16IS750_FCR_RX_TRIG_16,
        SC16IS750_FCR_TX_TRIG_32);
    status = Sc16is750WriteRegLocked(
        ctx,
        SC16IS750_REG_FCR,
        (UCHAR)(ctx->cachedFcr | SC16IS750_FCR_RX_RESET | SC16IS750_FCR_TX_RESET));
    if (!NT_SUCCESS(status)) {
        ctx->hwReady = FALSE;
        InterlockedExchange(&ctx->stopping, 1);
        WdfWaitLockRelease(ctx->hwLock);
        return status;
    }

    // 6. Synchronize IER
    status = Sc16is750SyncIerLocked(ctx);
    if (!NT_SUCCESS(status)) {
        ctx->hwReady = FALSE;
        InterlockedExchange(&ctx->stopping, 1);
    }

    WdfWaitLockRelease(ctx->hwLock);

    if (NT_SUCCESS(status)) {
        Sc16is750PublishComPortIfNeeded(ctx);
    }

    return status;
}

static NTSTATUS
Sc16is750EvtDeviceD0Exit(
    _In_ WDFDEVICE device,
    _In_ WDF_POWER_DEVICE_STATE targetState
)
{
    PSC16IS750_DEVICE_CONTEXT ctx = Sc16is750GetDeviceContext(device);
    BOOLEAN wasReady = FALSE;

    UNREFERENCED_PARAMETER(targetState);

    // 1. Drain any unread HW RX FIFO bytes into rxRing and let SerCx2 save them while hwReady == TRUE
    WdfWaitLockAcquire(ctx->hwLock, NULL);
    if (ctx->hwReady) {
        wasReady = TRUE;
        (VOID)Sc16is750PumpRxHwToRingLocked(ctx);
    }
    WdfWaitLockRelease(ctx->hwLock);

    if (wasReady && ctx->pioReceive != NULL) {
        SerCx2SaveReceiveFifoOnD0Exit(ctx->pioReceive, SC16IS750_RING_CAPACITY);
    }

    // 2. Mark stopping, mask IER = 0, mark hwReady = FALSE, and clear txDrainPending under hwLock
    WdfWaitLockAcquire(ctx->hwLock, NULL);
    InterlockedExchange(&ctx->stopping, 1);
    if (ctx->hwReady) {
        (VOID)Sc16is750WriteRegLocked(ctx, SC16IS750_REG_IER, 0x00u);
        ctx->cachedIer = 0x00u;
        ctx->hwReady = FALSE;
    }
    InterlockedExchange(&ctx->txDrainPending, 0);
    InterlockedExchange(&ctx->txEmptyEventArmed, 0);
    WdfWaitLockRelease(ctx->hwLock);

    // 3. Stop timer -> flush workitem -> stop timer -> trailing flush workitem
    WdfTimerStop(ctx->drainTimer, TRUE);
    WdfWorkItemFlush(ctx->workItem);
    WdfTimerStop(ctx->drainTimer, TRUE);
    WdfWorkItemFlush(ctx->workItem);

    return STATUS_SUCCESS;
}

// -----------------------------------------------------------------------------
// DriverEntry & EvtDriverDeviceAdd
// -----------------------------------------------------------------------------

static NTSTATUS
Sc16is750EvtDriverDeviceAdd(
    _In_ WDFDRIVER driver,
    _Inout_ PWDFDEVICE_INIT deviceInit
)
{
    NTSTATUS status;
    WDF_PNPPOWER_EVENT_CALLBACKS pnpPowerCallbacks;
    WDF_OBJECT_ATTRIBUTES devAttrs;
    WDF_OBJECT_ATTRIBUTES objAttrs;
    WDF_WORKITEM_CONFIG workItemConfig;
    WDF_TIMER_CONFIG timerConfig;
    SERCX2_CONFIG sercxConfig;
    SERCX2_PIO_RECEIVE_CONFIG pioRxConfig;
    SERCX2_PIO_TRANSMIT_CONFIG pioTxConfig;
    WDFDEVICE device = NULL;
    PSC16IS750_DEVICE_CONTEXT ctx = NULL;

    UNREFERENCED_PARAMETER(driver);

    // Let SerCx2 configure DeviceInit (file object & SDDL are owned by SerCx2)
    status = SerCx2InitializeDeviceInit(deviceInit);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: SerCx2InitializeDeviceInit failed (0x%08X)\n", status));
        return status;
    }

    WDF_PNPPOWER_EVENT_CALLBACKS_INIT(&pnpPowerCallbacks);
    pnpPowerCallbacks.EvtDevicePrepareHardware = Sc16is750EvtDevicePrepareHardware;
    pnpPowerCallbacks.EvtDeviceReleaseHardware = Sc16is750EvtDeviceReleaseHardware;
    pnpPowerCallbacks.EvtDeviceD0Entry = Sc16is750EvtDeviceD0Entry;
    pnpPowerCallbacks.EvtDeviceD0Exit = Sc16is750EvtDeviceD0Exit;
    WdfDeviceInitSetPnpPowerEventCallbacks(deviceInit, &pnpPowerCallbacks);

    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&devAttrs, SC16IS750_DEVICE_CONTEXT);
    devAttrs.ExecutionLevel = WdfExecutionLevelPassive;

    status = WdfDeviceCreate(&deviceInit, &devAttrs, &device);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: WdfDeviceCreate failed (0x%08X)\n", status));
        return status;
    }

    ctx = Sc16is750GetDeviceContext(device);
    RtlZeroMemory(ctx, sizeof(*ctx));
    ctx->device = device;
    ctx->stopping = 1;
    ctx->channel = 0;
    ctx->clockHz = SC16IS750_DEFAULT_I2C_CLOCK_HZ;
    ctx->baudRate = SC16IS750_DEFAULT_BAUD_RATE;
    ctx->lineControl.WordLength = 8;
    ctx->lineControl.StopBits = STOP_BIT_1;
    ctx->lineControl.Parity = NO_PARITY;
    ctx->specialChars.XonChar = 0x11u;
    ctx->specialChars.XoffChar = 0x13u;

    // Create passive wait lock to serialize SPB register transactions
    WDF_OBJECT_ATTRIBUTES_INIT(&objAttrs);
    objAttrs.ParentObject = device;
    status = WdfWaitLockCreate(&objAttrs, &ctx->hwLock);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Create spin lock to guard shadow RX/TX ring buffers at <= DISPATCH_LEVEL
    WDF_OBJECT_ATTRIBUTES_INIT(&objAttrs);
    objAttrs.ParentObject = device;
    status = WdfSpinLockCreate(&objAttrs, &ctx->ringLock);
    if (!NT_SUCCESS(status)) {
        return status;
    }
    Sc16is750RingInit(&ctx->rxRing);
    Sc16is750RingInit(&ctx->txRing);

    // Create passive workitem for deferred PIO ready/drain/purge & IER updates
    WDF_WORKITEM_CONFIG_INIT(&workItemConfig, Sc16is750EvtWorkItem);
    workItemConfig.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&objAttrs);
    objAttrs.ParentObject = device;
    status = WdfWorkItemCreate(&workItemConfig, &objAttrs, &ctx->workItem);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Create lightweight timer to re-check LSR.TEMT during TX FIFO drain
    WDF_TIMER_CONFIG_INIT(&timerConfig, Sc16is750EvtDrainTimer);
    timerConfig.AutomaticSerialization = FALSE;
    WDF_OBJECT_ATTRIBUTES_INIT(&objAttrs);
    objAttrs.ParentObject = device;
    objAttrs.ExecutionLevel = WdfExecutionLevelDispatch;
    status = WdfTimerCreate(&timerConfig, &objAttrs, &ctx->drainTimer);
    if (!NT_SUCCESS(status)) {
        return status;
    }

    // Ensure SerCxFriendlyName is present so SerCx2InitializeDevice registers
    // GUID_DEVINTERFACE_COMPORT with ReferenceString L"SERCX"
    Sc16is750EnsureSerCxFriendlyName(device);

    // Initialize SerCx2 on the FDO
    SERCX2_CONFIG_INIT(
        &sercxConfig,
        Sc16is750EvtApplyConfig,
        Sc16is750EvtControl,
        Sc16is750EvtPurgeFifos);
    sercxConfig.EvtSerCx2FileOpen = Sc16is750EvtFileOpen;
    sercxConfig.EvtSerCx2FileClose = Sc16is750EvtFileClose;
    sercxConfig.EvtSerCx2SetWaitMask = Sc16is750EvtSetWaitMask;

    status = SerCx2InitializeDevice(device, &sercxConfig);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: SerCx2InitializeDevice failed (0x%08X)\n", status));
        return status;
    }

    // Create SerCx2 PIO Receive object
    SERCX2_PIO_RECEIVE_CONFIG_INIT(
        &pioRxConfig,
        Sc16is750EvtPioReceiveReadBuffer,
        Sc16is750EvtPioReceiveEnableReadyNotification,
        Sc16is750EvtPioReceiveCancelReadyNotification);
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&objAttrs, SC16IS750_PIO_CONTEXT);
    status = SerCx2PioReceiveCreate(device, &pioRxConfig, &objAttrs, &ctx->pioReceive);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: SerCx2PioReceiveCreate failed (0x%08X)\n", status));
        return status;
    }
    Sc16is750GetPioContext(ctx->pioReceive)->devCtx = ctx;

    // Create SerCx2 PIO Transmit object
    SERCX2_PIO_TRANSMIT_CONFIG_INIT(
        &pioTxConfig,
        Sc16is750EvtPioTransmitWriteBuffer,
        Sc16is750EvtPioTransmitEnableReadyNotification,
        Sc16is750EvtPioTransmitCancelReadyNotification);
    pioTxConfig.EvtSerCx2PioTransmitDrainFifo = Sc16is750EvtPioTransmitDrainFifo;
    pioTxConfig.EvtSerCx2PioTransmitCancelDrainFifo = Sc16is750EvtPioTransmitCancelDrainFifo;
    pioTxConfig.EvtSerCx2PioTransmitPurgeFifo = Sc16is750EvtPioTransmitPurgeFifo;
    WDF_OBJECT_ATTRIBUTES_INIT_CONTEXT_TYPE(&objAttrs, SC16IS750_PIO_CONTEXT);
    status = SerCx2PioTransmitCreate(device, &pioTxConfig, &objAttrs, &ctx->pioTransmit);
    if (!NT_SUCCESS(status)) {
        KdPrint(("sc16is750: SerCx2PioTransmitCreate failed (0x%08X)\n", status));
        return status;
    }
    Sc16is750GetPioContext(ctx->pioTransmit)->devCtx = ctx;

    return STATUS_SUCCESS;
}

__declspec(code_seg("INIT"))
NTSTATUS
DriverEntry(
    _In_ PDRIVER_OBJECT driverObject,
    _In_ PUNICODE_STRING registryPath
)
{
    WDF_DRIVER_CONFIG config;

    WDF_DRIVER_CONFIG_INIT(&config, Sc16is750EvtDriverDeviceAdd);
    config.DriverPoolTag = SC16IS750_POOL_TAG;
    return WdfDriverCreate(
        driverObject,
        registryPath,
        WDF_NO_OBJECT_ATTRIBUTES,
        &config,
        WDF_NO_HANDLE);
}
