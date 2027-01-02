//
// STM32H7 SDMMC with a working internal DMA (IDMA).
//
// Renode's STM32HSDMMC declares the IDMA registers but leaves them as
// tags, so a data transfer set up through IDMA never moves a byte and
// never raises DATAEND. ChibiOS's H7 SD driver uses IDMA exclusively -
// it does not touch the FIFO - so the mount blocks forever and, on
// ArduPilot, the vehicle never gets past sdcard_init(). (With no card
// attached at all the driver hangs even earlier: sdc_lld_send_cmd_none
// spins on CMDSENT, which the model only raises when a card answers.)
//
// The base model's FIFO paths already do everything needed per word,
// including raising DATAEND when the last word moves, so IDMA here is
// a pump between those paths and memory.
//
// The base model defers command data handling to the next synchronized
// state. Queue the IDMA pump at the same boundary, after both halves of
// the transfer have been armed. ChibiOS normally writes DCTRL after the
// command for block I/O, but writes it before the command for short
// card-register reads, so either write can complete the setup.
//
// Five faults emulate a failing card. Set them from the monitor, before
// the firmware starts (run.py --sdcard-fault) or while it runs; a card that
// has failed stays failed.
//
// ReadFault: the card identifies but cannot serve data reads. It accepts
// CMD17/CMD18, never sends a block and stays in the DATA state.
// WriteFault: the card accepts CMD24/CMD25, never takes the data and stays
// in the RCV state.
// In both cases the DPSM raises DTIMEOUT after DATATIME card clocks, CMD13
// reports the stuck state from then on, and a later initialisation never
// completes ACMD41.
// Unresponsive: the card stops answering, as if it died or was pulled out.
// Every command that expects a response ends in CTIMEOUT and a data transfer
// in DTIMEOUT.
// FastClockFault: the card is unresponsive while its clock is faster than
// FastClockLimitHz, and works below it, like a card that needs
// BRD_SD_SLOWDOWN.
// SlowStart: the card is unresponsive for SlowStartMs from the first command
// it is sent, like a card that is still powering up, and works after that.
// The window starts at the first command, so set it before the firmware starts.
//
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure.Registers;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SD;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.SD
{
    public class AP_STM32H7_SDMMC : STM32HSDMMC
    {
        public AP_STM32H7_SDMMC(IMachine machine) : base(machine)
        {
            this.machine = machine;

            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(IDMACtrl,
                (offset, value) => idmaEnabled = (value & 1) != 0);
            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(IDMABase0,
                (offset, value) => idmaBase = value);
            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(DataCtrl,
                (offset, value) =>
                {
                    dataTransferEnabled = (value & DataTransferEnable) != 0;
                    QueueIdmaPump();
                });
            this.AddBeforeWriteHook<uint, DoubleWordRegisterCollection>(Cmd,
                (offset, value) =>
                {
                    previousCommand = currentCommand;
                    return value;
                });
            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(Cmd,
                (offset, value) =>
                {
                    currentCommand = value & CommandIndexMask;
                    responseExpected = (value & WaitResponseMask) != 0;
                    if(!firstCommandSeen)
                    {
                        firstCommandSeen = true;
                        slowStartEnd = machine.ElapsedVirtualTime.TimeElapsed +
                            TimeInterval.FromMilliseconds(SlowStartMs);
                    }
                    CheckCommandFaults();
                    QueueIdmaPump();
                });

            this.AddAfterReadHook<uint, DoubleWordRegisterCollection>(Status,
                (offset, value) => FaultyStatus(value));
            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(InterruptClear,
                (offset, value) =>
                {
                    if((value & DataTimeoutFlag) != 0)
                    {
                        dataTimeout = false;
                    }
                    UpdateDataTimeoutInterrupt();
                });
            this.AddAfterWriteHook<uint, DoubleWordRegisterCollection>(InterruptMask,
                (offset, value) => UpdateDataTimeoutInterrupt());
            this.AddAfterReadHook<uint, DoubleWordRegisterCollection>(Response1,
                (offset, value) => FaultyResponse(value));
        }

        // Fail data reads the way the faulty card on the bench did.
        public bool ReadFault { get; set; }

        // Fail data writes, leaving the card in the RCV state.
        public bool WriteFault { get; set; }

        // Stop answering commands, like a card that died or was removed.
        public bool Unresponsive
        {
            get => unresponsive;
            set
            {
                unresponsive = value;
                if(value)
                {
                    // abandon a transfer in progress
                    ScheduleDataTimeout();
                }
            }
        }

        // Answer only while the card clock is at most FastClockLimitHz.
        public bool FastClockFault { get; set; }

        public long FastClockLimitHz { get; set; } = 10000000;

        // Answer only from SlowStartMs after the first command.
        public bool SlowStart { get; set; }

        public ulong SlowStartMs { get; set; } = 1400;

        // True once the firmware has run into one of the faults.
        public bool FaultTriggered => stuckCardState != 0 || unresponsiveSeen;

        // SDMMC kernel clock, used to turn DATATIME card clocks into time.
        // ArduPilot's H7 configuration runs it from PLL1_Q at 80 MHz.
        public long KernelClockHz { get; set; } = 80000000;

        public override void Reset()
        {
            base.Reset();
            dataTimeout = false;
            transfer++;
        }

        protected override void ReadCard(SDCard sdCard, uint size)
        {
            if(ReadFault && (currentCommand == ReadSingleBlockCommand ||
                             currentCommand == ReadMultipleBlockCommand))
            {
                stuckCardState = CardStateData;
            }
            if(stuckCardState != 0 || Silent)
            {
                ScheduleDataTimeout();
                return;
            }
            base.ReadCard(sdCard, size);

            // Renode's image-backed SDCard keeps CMD17 in the DATA state
            // after ReadData(), unlike its finite register-read path. A
            // real card implicitly returns to TRAN after the single block.
            // CMD18 is deliberately excluded: its CMD12 is sent by the
            // ChibiOS driver after the complete multi-block transaction.
            if(currentCommand == ReadSingleBlockCommand)
            {
                sdCard.HandleCommand(StopTransmissionCommand, 0);
            }
        }

        private void CheckCommandFaults()
        {
            if(Silent)
            {
                unresponsiveSeen = true;
            }
            var isWrite = currentCommand == WriteSingleBlockCommand ||
                          currentCommand == WriteMultipleBlockCommand;
            if(WriteFault && isWrite)
            {
                stuckCardState = CardStateReceive;
            }
            if(isWrite && (stuckCardState != 0 || Silent))
            {
                // the data is never taken, PumpIdma leaves it in memory
                ScheduleDataTimeout();
            }
        }

        private uint FaultyStatus(uint value)
        {
            if(dataTimeout)
            {
                value |= DataTimeoutFlag;
            }
            if(Silent && !responseExpected)
            {
                // CMDSENT doesn't depend on the card
                value &= ~(DataEndFlag | DataBlockEndFlag);
            }
            else if(Silent)
            {
                value &= ~(CommandCrcFailFlag | CommandResponseFlag | CommandSentFlag |
                           DataEndFlag | DataBlockEndFlag);
                value |= CommandTimeoutFlag;
            }
            return value;
        }

        private uint FaultyResponse(uint value)
        {
            var isCardStatus = currentCommand == SendStatusCommand && previousCommand != AppCommand;
            if(stuckCardState == 0)
            {
                if(isCardStatus && (value & CardStateMask) == CardStateProgramming)
                {
                    // Renode's SDCard enters the PRG state when a write is
                    // stopped and never leaves it. The data is already
                    // stored, so report that programming has finished.
                    return (value & ~CardStateMask) | CardStateTransfer;
                }
                return value;
            }
            if(isCardStatus)
            {
                // CURRENT_STATE = DATA or RCV, READY_FOR_DATA set
                return (value & ~CardStateMask) | stuckCardState | ReadyForData;
            }
            if(currentCommand == SendOpCondCommand && previousCommand == AppCommand)
            {
                // OCR power-up status stays busy
                return value & ~OcrPowerUpDone;
            }
            return value;
        }

        private void ScheduleDataTimeout()
        {
            var id = ++transfer;
            var cardClockHz = CardClockHz;
            var dataTime = RegistersCollection.Read(DataTimer);
            var delayUs = Math.Max(1UL, (ulong)dataTime * 1000000UL / (ulong)cardClockHz);
            machine.ScheduleAction(TimeInterval.FromMicroseconds(delayUs), _ =>
            {
                if(id != transfer)
                {
                    return;
                }
                dataTimeout = true;
                UpdateDataTimeoutInterrupt();
            });
        }

        private void UpdateDataTimeoutInterrupt()
        {
            if(dataTimeout && (RegistersCollection.Read(InterruptMask) & DataTimeoutFlag) != 0)
            {
                IRQ.Set(true);
            }
        }

        private void QueueIdmaPump()
        {
            if(!idmaEnabled || !dataTransferEnabled || idmaBase == 0)
            {
                return;
            }
            machine.LocalTimeSource.ExecuteInNearestSyncedState(_ => PumpIdma());
        }

        private void PumpIdma()
        {
            if(!idmaEnabled || !dataTransferEnabled || idmaBase == 0)
            {
                return;
            }
            var address = (ulong)idmaBase;
            while(ReadDataBuffer.Count >= 4)
            {
                machine.GetSystemBus(this).WriteDoubleWord(address, ReadBuffer());
                address += 4;
            }
            while(stuckCardState == 0 && !Silent && WriteDataLeft >= 4)
            {
                WriteBuffer(machine.GetSystemBus(this).ReadDoubleWord(address));
                address += 4;
            }
        }

        private long CardClockHz
        {
            get
            {
                var divider = RegistersCollection.Read(ClockControl) & ClockDividerMask;
                return divider == 0 ? KernelClockHz : KernelClockHz / (2 * divider);
            }
        }

        private bool Silent => unresponsive ||
                               (FastClockFault && CardClockHz > FastClockLimitHz) ||
                               (SlowStart && firstCommandSeen &&
                                machine.ElapsedVirtualTime.TimeElapsed < slowStartEnd);

        private readonly IMachine machine;
        private bool idmaEnabled;
        private bool dataTransferEnabled;
        private uint idmaBase;
        private uint currentCommand;
        private uint previousCommand;
        private bool responseExpected;
        // CMD13 CURRENT_STATE the card is stuck in, 0 when it works
        private uint stuckCardState;
        private bool unresponsive;
        private bool unresponsiveSeen;
        private bool firstCommandSeen;
        private TimeInterval slowStartEnd;
        private bool dataTimeout;
        private ulong transfer;

        private const long ClockControl = 0x04;
        private const long Cmd = 0x0C;
        private const long Response1 = 0x14;
        private const long DataTimer = 0x24;
        private const long DataCtrl = 0x2C;
        private const long Status = 0x34;
        private const long InterruptClear = 0x38;
        private const long InterruptMask = 0x3C;
        private const uint ClockDividerMask = 0x3FFu;
        private const uint CommandCrcFailFlag = 1u << 0;
        private const uint CommandTimeoutFlag = 1u << 2;
        private const uint DataTimeoutFlag = 1u << 3;
        private const uint CommandResponseFlag = 1u << 6;
        private const uint CommandSentFlag = 1u << 7;
        private const uint DataEndFlag = 1u << 8;
        private const uint DataBlockEndFlag = 1u << 10;
        private const uint CardStateMask = 0xFu << 9;
        private const uint CardStateTransfer = 4u << 9;
        private const uint CardStateData = 5u << 9;
        private const uint CardStateReceive = 6u << 9;
        private const uint CardStateProgramming = 7u << 9;
        private const uint ReadyForData = 1u << 8;
        private const uint OcrPowerUpDone = 1u << 31;
        private const uint SendStatusCommand = 13;
        private const uint ReadMultipleBlockCommand = 18;
        private const uint AppCommand = 55;
        private const uint SendOpCondCommand = 41;
        private const long IDMACtrl = 0x50;
        private const long IDMABase0 = 0x58;
        private const uint CommandIndexMask = 0x3Fu;
        private const uint WaitResponseMask = 3u << 8;
        private const uint DataTransferEnable = 1u << 0;
        private const uint ReadSingleBlockCommand = 17;
        private const uint WriteSingleBlockCommand = 24;
        private const uint WriteMultipleBlockCommand = 25;
        private const uint StopTransmissionCommand = 12;
    }
}
