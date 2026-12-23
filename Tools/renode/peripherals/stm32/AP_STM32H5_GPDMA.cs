//
// STM32H5 general purpose DMA, as used by ChibiOS's DMA3v1 driver.
//
// Requests are numbered by CTR2.REQSEL and every request reaches both
// controllers, so there is no DMAMUX. Linked-list loads, which ChibiOS uses
// to make a transfer circular, follow the CLLR update bits.
//
// Renode's SPI and USART models have no transmit request, so a transfer to
// one of those peripherals completes as soon as it is enabled. All others
// wait for their request.
//
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.DMA
{
    public class AP_STM32H5_GPDMA : IDoubleWordPeripheral, IKnownSize,
        IGPIOReceiver, INumberedGPIOOutput
    {
        public AP_STM32H5_GPDMA(IMachine machine)
        {
            this.machine = machine;
            var connections = new Dictionary<int, IGPIO>();
            for(var i = 0; i < NumberOfChannels; i++)
            {
                channels[i] = new Channel(this, i);
                connections[i] = channels[i].IRQ;
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(connections);
        }

        public void Reset()
        {
            foreach(var channel in channels)
            {
                channel.Reset();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            if(offset == MaskedInterruptStatus)
            {
                var status = 0u;
                for(var i = 0; i < NumberOfChannels; i++)
                {
                    status |= channels[i].IRQ.IsSet ? 1u << i : 0;
                }
                return status;
            }
            return TryGetChannel(offset, out var channel, out var register) ?
                channel.Read(register) : 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(TryGetChannel(offset, out var channel, out var register))
            {
                channel.Write(register, value);
            }
        }

        // number is the request, not the channel
        public void OnGPIO(int number, bool value)
        {
            if(number < 0 || number >= NumberOfRequests)
            {
                this.Log(LogLevel.Error, "request {0} is out of range", number);
                return;
            }
            requests[number] = value;
            if(!value)
            {
                return;
            }
            foreach(var channel in channels)
            {
                channel.Request(number);
            }
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public long Size => 0x1000;

        private bool TryGetChannel(long offset, out Channel channel, out long register)
        {
            var index = (offset - ChannelBase) / ChannelStride;
            register = (offset - ChannelBase) % ChannelStride;
            channel = offset >= ChannelBase && index < NumberOfChannels ? channels[index] : null;
            return channel != null;
        }

        // a USART holds its request until its data register is empty; the
        // other models pulse once per item
        private static bool IsLevelRequest(uint request) =>
            request >= Usart1Rx && request <= Lpuart1Tx && (request - Usart1Rx) % 2 == 0;

        private static bool HasNoRequestModel(uint request) =>
            (request >= Usart1Rx && request <= Lpuart1Tx && (request - Usart1Rx) % 2 == 1) ||
            (request >= Spi1Rx && request <= Spi3Tx && (request - Spi1Rx) % 2 == 1) ||
            (request >= Spi4Rx && request <= Spi6Tx && (request - Spi4Rx) % 2 == 1);

        private readonly IMachine machine;
        private readonly Channel[] channels = new Channel[NumberOfChannels];
        private readonly bool[] requests = new bool[NumberOfRequests];

        private const int NumberOfChannels = 8;
        private const int NumberOfRequests = 256;
        private const long MaskedInterruptStatus = 0x0C;
        private const long ChannelBase = 0x50;
        private const long ChannelStride = 0x80;

        private const uint Spi1Rx = 6;
        private const uint Spi3Tx = 11;
        private const uint Usart1Rx = 21;
        private const uint Lpuart1Tx = 46;
        private const uint Spi4Rx = 47;
        private const uint Spi6Tx = 52;

        private class Channel
        {
            public Channel(AP_STM32H5_GPDMA parent, int index)
            {
                this.parent = parent;
                this.index = index;
                IRQ = new GPIO();
            }

            public GPIO IRQ { get; }

            public void Reset()
            {
                linkBase = 0;
                registers.Clear();
                ResetChannel();
            }

            public uint Read(long register)
            {
                switch(register)
                {
                case CLBAR: return linkBase;
                case CSR: return flags | (enabled && !suspended ? 0 : Idle);
                case CCR: return control | (enabled ? Enable : 0) | (suspended ? Suspend : 0);
                default: return Register(register);
                }
            }

            public void Write(long register, uint value)
            {
                switch(register)
                {
                case CLBAR:
                    linkBase = value & 0xFFFF0000;
                    return;
                case CFCR:
                    flags &= ~(value & AllFlags);
                    UpdateInterrupt();
                    return;
                case CSR:
                    return;
                case CCR:
                    WriteControl(value);
                    return;
                default:
                    if(enabled && register != CLLR)
                    {
                        parent.Log(LogLevel.Warning,
                            "channel {0}: write to 0x{1:X} while enabled", index, register);
                    }
                    registers[register] = value;
                    if(register == CBR1)
                    {
                        blockLength = value & 0xFFFF;
                    }
                    return;
                }
            }

            public void Request(int number)
            {
                if(enabled && !suspended && !IsSoftwareRequest && RequestSelection == number)
                {
                    Transfer();
                    while(IsLevelRequest((uint)number) && parent.requests[number] && Active)
                    {
                        Transfer();
                    }
                }
            }

            private void WriteControl(uint value)
            {
                if((value & ResetBit) != 0)
                {
                    ResetChannel();
                    return;
                }
                control = value & ~(Enable | ResetBit | Suspend);
                if((value & Suspend) != 0 && enabled && !suspended)
                {
                    suspended = true;
                    flags |= SuspendFlag;
                }
                else if((value & Suspend) == 0)
                {
                    suspended = false;
                }
                if((value & Enable) != 0 && !enabled)
                {
                    Start();
                }
                UpdateInterrupt();
            }

            private void Start()
            {
                if(Remaining == 0 && Register(CLLR) == 0)
                {
                    SettingError("no data and no linked list");
                    return;
                }
                enabled = true;
                if(Remaining == 0)
                {
                    LoadLink();
                }
                if(IsSoftwareRequest || HasNoRequestModel(RequestSelection))
                {
                    if((Register(CLLR) & AnyUpdate) != 0)
                    {
                        parent.Log(LogLevel.Error, "channel {0}: an unpaced circular transfer would never end", index);
                        SettingError("unpaced circular transfer");
                        return;
                    }
                    while(Active)
                    {
                        Transfer();
                    }
                }
                else
                {
                    var request = RequestSelection;
                    while(IsLevelRequest(request) && parent.requests[request] && Active)
                    {
                        Transfer();
                    }
                }
            }

            // move one item
            private void Transfer()
            {
                var configuration = Register(CTR1);
                var width = 1u << (int)(configuration & 3);
                var destinationWidth = 1u << (int)((configuration >> 16) & 3);
                var source = Register(CSAR);
                var destination = Register(CDAR);
                if(width > 4 || width != destinationWidth)
                {
                    SettingError("data widths are not supported by this model");
                    return;
                }
                if(source % width != 0 || destination % width != 0 || Remaining % width != 0)
                {
                    SettingError("address or length is not a multiple of the data width");
                    return;
                }

                // update the registers first, as the access can raise a
                // request which re-enters this channel
                registers[CSAR] = (configuration & SourceIncrement) != 0 ? source + width : source;
                registers[CDAR] = (configuration & DestinationIncrement) != 0 ? destination + width : destination;
                registers[CBR1] = (Register(CBR1) & 0xFFFF0000) | (Remaining - width);
                var remaining = Remaining;

                var bus = parent.machine.GetSystemBus(parent);
                switch(width)
                {
                case 1: bus.WriteByte(destination, bus.ReadByte(source)); break;
                case 2: bus.WriteWord(destination, bus.ReadWord(source)); break;
                default: bus.WriteDoubleWord(destination, bus.ReadDoubleWord(source)); break;
                }

                if(remaining + width > blockLength / 2 && remaining <= blockLength / 2)
                {
                    flags |= HalfTransfer;
                }
                if(remaining == 0)
                {
                    EndBlock();
                }
                UpdateInterrupt();
            }

            private void EndBlock()
            {
                var last = (Register(CLLR) & (AnyUpdate | LinkAddress)) == 0;
                var completeMode = Register(CTR2) >> 30;
                if(last || completeMode < 2)
                {
                    flags |= TransferComplete;
                }
                if(last)
                {
                    enabled = false;
                    return;
                }
                LoadLink();
            }

            private void LoadLink()
            {
                var link = Register(CLLR);
                var address = linkBase | (link & LinkAddress);
                // the block length is restored unless the item replaces it
                registers[CBR1] = (Register(CBR1) & 0xFFFF0000) | blockLength;
                foreach(var update in linkUpdates)
                {
                    if((link & update.Key) == 0)
                    {
                        continue;
                    }
                    var value = parent.machine.GetSystemBus(parent).ReadDoubleWord(address);
                    registers[update.Value] = value;
                    if(update.Value == CBR1)
                    {
                        blockLength = value & 0xFFFF;
                    }
                    address += 4;
                }
            }

            private void SettingError(string reason)
            {
                parent.Log(LogLevel.Error, "channel {0} configuration error: {1}", index, reason);
                flags |= UserSettingError;
                enabled = false;
                UpdateInterrupt();
            }

            private void ResetChannel()
            {
                enabled = false;
                suspended = false;
                control = 0;
                flags = 0;
                UpdateInterrupt();
            }

            private void UpdateInterrupt()
            {
                IRQ.Set((flags & control & InterruptMask) != 0);
            }

            private uint Register(long register) =>
                registers.TryGetValue(register, out var value) ? value : 0;

            private bool Active => enabled && !suspended;
            private uint Remaining => Register(CBR1) & 0xFFFF;
            private uint RequestSelection => Register(CTR2) & 0xFF;
            private bool IsSoftwareRequest => (Register(CTR2) & SoftwareRequest) != 0;

            private uint linkBase;
            private uint control;
            private uint flags;
            private uint blockLength;
            private bool enabled;
            private bool suspended;

            private readonly AP_STM32H5_GPDMA parent;
            private readonly int index;
            private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>();

            // linked-list items hold only the updated registers, in this order
            private static readonly KeyValuePair<uint, long>[] linkUpdates =
            {
                new KeyValuePair<uint, long>(1u << 31, CTR1),
                new KeyValuePair<uint, long>(1u << 30, CTR2),
                new KeyValuePair<uint, long>(1u << 29, CBR1),
                new KeyValuePair<uint, long>(1u << 28, CSAR),
                new KeyValuePair<uint, long>(1u << 27, CDAR),
                new KeyValuePair<uint, long>(1u << 26, CTR3),
                new KeyValuePair<uint, long>(1u << 25, CBR2),
                new KeyValuePair<uint, long>(1u << 16, CLLR),
            };

            private const long CLBAR = 0x00;
            private const long CFCR = 0x0C;
            private const long CSR = 0x10;
            private const long CCR = 0x14;
            private const long CTR1 = 0x40;
            private const long CTR2 = 0x44;
            private const long CBR1 = 0x48;
            private const long CSAR = 0x4C;
            private const long CDAR = 0x50;
            private const long CTR3 = 0x54;
            private const long CBR2 = 0x58;
            private const long CLLR = 0x7C;

            private const uint Enable = 1u << 0;
            private const uint ResetBit = 1u << 1;
            private const uint Suspend = 1u << 2;
            // CSR flags have the same positions as their enables in CCR
            private const uint Idle = 1u << 0;
            private const uint TransferComplete = 1u << 8;
            private const uint HalfTransfer = 1u << 9;
            private const uint UserSettingError = 1u << 12;
            private const uint SuspendFlag = 1u << 13;
            private const uint AllFlags = 0x7F00;
            private const uint InterruptMask = 0x7F00;
            private const uint SourceIncrement = 1u << 3;
            private const uint DestinationIncrement = 1u << 19;
            private const uint SoftwareRequest = 1u << 9;
            private const uint AnyUpdate = 0xFE010000;
            private const uint LinkAddress = 0xFFFC;
        }
    }
}
