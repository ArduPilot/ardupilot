//
// STM32H5 embedded flash controller: two banks of 8k sectors, programmed 16
// bytes at a time. Only the non-secure registers are used.
//
// The flash itself is mapped memory, so writes reach it directly. Erases
// happen here, and a write to an unlocked but not erased area is not caught.
//
using System.Collections.Generic;

using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Memory;

namespace Antmicro.Renode.Peripherals.MTD
{
    public class AP_STM32H5_FlashController : IDoubleWordPeripheral, IKnownSize
    {
        public AP_STM32H5_FlashController(MappedMemory flash)
        {
            this.flash = flash;
            Reset();
        }

        public void Reset()
        {
            registers.Clear();
            control = Lock;
            status = 0;
            keysWritten = 0;
        }

        // number of sectors erased, for tests
        public uint Erases { get; private set; }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case NSSR: return status;
            case NSCR: return control;
            case NSKEYR: return 0;
            // the secure side is always locked
            case SECCR: return Lock;
            default: return registers.TryGetValue(offset, out var value) ? value : 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case NSKEYR:
                WriteKey(value);
                return;
            case NSCCR:
                status &= ~value;
                return;
            case NSSR:
            case SECCR:
            case SECKEYR:
                return;
            case NSCR:
                WriteControl(value);
                return;
            default:
                registers[offset] = value;
                return;
            }
        }

        public long Size => 0x400;

        private void WriteKey(uint value)
        {
            if(keysWritten == 0 && value == Key1)
            {
                keysWritten = 1;
            }
            else if(keysWritten == 1 && value == Key2)
            {
                keysWritten = 0;
                control &= ~Lock;
            }
            else
            {
                this.Log(LogLevel.Error, "wrong flash key 0x{0:X}", value);
                keysWritten = 0;
            }
        }

        private void WriteControl(uint value)
        {
            if((control & Lock) != 0)
            {
                if((value & ~Lock) != (control & ~Lock))
                {
                    this.Log(LogLevel.Error, "flash control write while locked");
                }
                return;
            }
            control = value & ~Start;
            if((value & Start) == 0)
            {
                return;
            }
            var bank = (value & BankSelect) != 0 ? flash.Size / 2 : 0;
            if((value & SectorErase) != 0)
            {
                Erase(bank + ((value >> 6) & 0x7F) * SectorSize, SectorSize);
            }
            else if((value & BankErase) != 0)
            {
                Erase(bank, flash.Size / 2);
            }
            else if((value & MassErase) != 0)
            {
                Erase(0, flash.Size);
            }
            status |= EndOfOperation;
        }

        private void Erase(long offset, long length)
        {
            var blank = new byte[SectorSize];
            for(var i = 0; i < blank.Length; i++)
            {
                blank[i] = 0xFF;
            }
            for(var i = offset; i < offset + length; i += SectorSize)
            {
                flash.WriteBytes(i, blank, 0, blank.Length);
                Erases++;
            }
        }

        private uint control;
        private uint status;
        private int keysWritten;
        private readonly MappedMemory flash;
        private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>();

        private const int SectorSize = 8192;
        private const uint Key1 = 0x45670123;
        private const uint Key2 = 0xCDEF89AB;
        private const uint Lock = 1u << 0;
        private const uint SectorErase = 1u << 2;
        private const uint BankErase = 1u << 3;
        private const uint Start = 1u << 5;
        private const uint MassErase = 1u << 15;
        private const uint BankSelect = 1u << 31;
        private const uint EndOfOperation = 1u << 16;
        private const long NSKEYR = 0x04;
        private const long SECKEYR = 0x08;
        private const long NSSR = 0x20;
        private const long NSCR = 0x28;
        private const long SECCR = 0x2C;
        private const long NSCCR = 0x30;
    }
}
