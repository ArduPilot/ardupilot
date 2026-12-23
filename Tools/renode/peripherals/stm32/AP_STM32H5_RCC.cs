//
// STM32H5 reset and clock controller. Oscillators and PLLs start at once.
// The clocks the firmware programs are passed to the models whose timing
// depends on them, so a wrong clock tree shows up as wrong timing.
//
using System;
using System.Collections;
using System.Collections.Generic;
using System.Reflection;

using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    [AllowedTranslations(AllowedTranslation.ByteToDoubleWord | AllowedTranslation.WordToDoubleWord)]
    public class AP_STM32H5_RCC : IDoubleWordPeripheral, IKnownSize
    {
        public AP_STM32H5_RCC(IPeripheral nvic, IPeripheral dwt,
            IPeripheral usart1, IPeripheral usart2, IPeripheral usart3,
            IPeripheral uart4, IPeripheral uart5, IPeripheral usart6,
            IPeripheral uart7, IPeripheral uart8,
            IPeripheral timer1, IPeripheral timer2, IPeripheral timer3,
            IPeripheral timer4, IPeripheral timer5, IPeripheral timer6,
            IPeripheral timer7, IPeripheral timer8, IPeripheral timer12,
            IPeripheral timer15, uint hseFrequency = 8000000)
        {
            core = new[] { nvic, dwt };
            // in CCIPR1 order
            uarts = new[] { usart1, usart2, usart3, uart4, uart5, usart6, uart7, uart8 };
            apb1Timers = new[] { timer2, timer3, timer4, timer5, timer6, timer7, timer12 };
            apb2Timers = new[] { timer1, timer8, timer15 };
            this.hseFrequency = hseFrequency;
            Reset();
        }

        public uint HseFrequency
        {
            get { return hseFrequency; }
            set
            {
                hseFrequency = value;
                UpdateClocks();
            }
        }

        public void Reset()
        {
            registers.Clear();
            registers[CR] = HsiOn | (1u << HsiDividerShift);
            registers[RSR] = PinReset | BrownoutReset;
            applied.Clear();
            UpdateClocks();
        }

        public uint ReadDoubleWord(long offset)
        {
            var value = Register(offset);
            switch(offset)
            {
            case CR:
                // each ready bit follows its enable
                return (value & ~ReadyBits) | ((value << 1) & ReadyBits) | HsiDividerReady;
            case CFGR1:
                return (value & ~(7u << 3)) | ((value & 3) << 3);
            case BDCR:
                return (value & ~BackupReadyBits) | ((value << 1) & BackupReadyBits);
            default:
                return value;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset == RSR)
            {
                if((value & RemoveResetFlags) != 0)
                {
                    registers[RSR] = 0;
                }
                return;
            }
            registers[offset] = value;
            UpdateClocks();
        }

        public long Size => 0x400;

        public ulong SystemClock
        {
            get
            {
                switch(Register(CFGR1) & 3)
                {
                case 0: return HsiClock;
                case 1: return CsiFrequency;
                case 2: return hseFrequency;
                default: return PllOutput(1, PllP);
                }
            }
        }

        public ulong CanClock
        {
            get
            {
                switch((Register(CCIPR5) >> 8) & 3)
                {
                case 0: return hseFrequency;
                case 1: return PllOutput(1, PllQ);
                case 2: return PllOutput(2, PllQ);
                default: return 0;
                }
            }
        }

        private ulong HsiClock => HsiFrequency >> (int)((Register(CR) >> HsiDividerShift) & 3);

        private ulong HClock
        {
            get
            {
                var prescaler = Register(CFGR2) & 0xF;
                if(prescaler < 8)
                {
                    return SystemClock;
                }
                // there is no divide by 32
                var shift = prescaler < 12 ? prescaler - 7 : prescaler - 6;
                return SystemClock >> (int)shift;
            }
        }

        private int ApbShift(int position)
        {
            var prescaler = (Register(CFGR2) >> position) & 7;
            return prescaler < 4 ? 0 : (int)prescaler - 3;
        }

        private ulong TimerClock(int shift)
        {
            var faster = (Register(CFGR1) & TimerPrescaler) != 0 ? 2 : 1;
            return HClock >> Math.Max(shift - faster, 0);
        }

        private ulong PllOutput(int pll, int output)
        {
            if((Register(CR) & (1u << (24 + 2 * (pll - 1)))) == 0)
            {
                return 0;
            }
            var configuration = Register(PLL1CFGR + 4 * (pll - 1));
            var dividers = Register(PLL1DIVR + 8 * (pll - 1));
            var m = (configuration >> 8) & 0x3F;
            if(m == 0 || (configuration & (1u << (16 + output))) == 0)
            {
                return 0;
            }
            ulong source;
            switch(configuration & 3)
            {
            case 1: source = HsiClock; break;
            case 2: source = CsiFrequency; break;
            case 3: source = hseFrequency; break;
            default: return 0;
            }
            // multiplier in units of 1/8192
            var multiplier = ((ulong)(dividers & 0x1FF) + 1) << 13;
            if((configuration & (1u << 4)) != 0)
            {
                multiplier += (Register(PLL1FRACR + 8 * (pll - 1)) >> 3) & 0x1FFF;
            }
            var divider = output == PllP ? ((dividers >> 9) & 0x7F) :
                (dividers >> (output == PllQ ? 16 : 24)) & 0x7F;
            return source * multiplier / m / (divider + 1) >> 13;
        }

        private ulong UartClock(int index)
        {
            switch((Register(CCIPR1) >> (3 * index)) & 7)
            {
            case 0: return HClock >> ApbShift(index == 0 ? 8 : 4);
            case 1: return PllOutput(2, PllQ);
            case 2: return PllOutput(3, PllQ);
            case 3: return HsiClock;
            case 4: return CsiFrequency;
            case 5: return LseFrequency;
            default: return 0;
            }
        }

        private void UpdateClocks()
        {
            foreach(var peripheral in core)
            {
                SetFrequency(peripheral, HClock);
            }
            for(var i = 0; i < uarts.Length; i++)
            {
                SetFrequency(uarts[i], UartClock(i));
            }
            foreach(var timer in apb1Timers)
            {
                SetTimerFrequency(timer, TimerClock(ApbShift(4)));
            }
            foreach(var timer in apb2Timers)
            {
                SetTimerFrequency(timer, TimerClock(ApbShift(8)));
            }
        }

        private void SetTimerFrequency(IPeripheral timer, ulong frequency)
        {
            if(!SetFrequency(timer, frequency))
            {
                return;
            }
            // the compare channels are timers of their own
            var field = timer.GetType().GetField("ccTimers",
                BindingFlags.NonPublic | BindingFlags.Instance);
            if(field?.GetValue(timer) is IEnumerable channels)
            {
                foreach(var channel in channels)
                {
                    if(channel is IHasFrequency target)
                    {
                        target.Frequency = frequency;
                    }
                }
            }
        }

        private bool SetFrequency(IPeripheral peripheral, ulong frequency)
        {
            if(frequency == 0 ||
                (applied.TryGetValue(peripheral, out var previous) && previous == frequency))
            {
                return false;
            }
            applied[peripheral] = frequency;
            if(peripheral is IHasFrequency target)
            {
                target.Frequency = frequency;
                return true;
            }
            // STM32F7_USART keeps its clock in a private field
            var field = peripheral.GetType().GetField("frequency",
                BindingFlags.NonPublic | BindingFlags.Instance);
            if(field == null)
            {
                this.Log(LogLevel.Error, "cannot set the clock of {0}", peripheral.GetType().Name);
                return false;
            }
            field.SetValue(peripheral, Convert.ChangeType(frequency, field.FieldType));
            return true;
        }

        private uint Register(long offset) =>
            registers.TryGetValue(offset, out var value) ? value : 0;

        private uint hseFrequency;
        private readonly IPeripheral[] core;
        private readonly IPeripheral[] uarts;
        private readonly IPeripheral[] apb1Timers;
        private readonly IPeripheral[] apb2Timers;
        private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>();
        private readonly Dictionary<IPeripheral, ulong> applied = new Dictionary<IPeripheral, ulong>();

        private const ulong HsiFrequency = 64000000;
        private const ulong CsiFrequency = 4000000;
        private const ulong LseFrequency = 32768;
        private const int PllP = 0;
        private const int PllQ = 1;

        private const uint HsiOn = 1u << 0;
        private const int HsiDividerShift = 3;
        private const uint HsiDividerReady = 1u << 5;
        // HSI, CSI, HSI48, HSE and PLL1-3
        private const uint ReadyBits = (1u << 1) | (1u << 9) | (1u << 13) | (1u << 17) |
            (1u << 25) | (1u << 27) | (1u << 29);
        // LSE and LSI
        private const uint BackupReadyBits = (1u << 1) | (1u << 27);
        private const uint TimerPrescaler = 1u << 15;
        private const uint RemoveResetFlags = 1u << 23;
        private const uint PinReset = 1u << 26;
        private const uint BrownoutReset = 1u << 27;

        private const long CR = 0x00;
        private const long CFGR1 = 0x1C;
        private const long CFGR2 = 0x20;
        private const long PLL1CFGR = 0x28;
        private const long PLL1DIVR = 0x34;
        private const long PLL1FRACR = 0x38;
        private const long CCIPR1 = 0xD8;
        private const long CCIPR5 = 0xE8;
        private const long BDCR = 0xF0;
        private const long RSR = 0xF4;
    }
}
