//
// STM32H5 power controller. Supplies settle at once, so the ready flags
// follow what the firmware asks for.
//
using System.Collections.Generic;

using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class AP_STM32H5_PWR : IDoubleWordPeripheral, IKnownSize
    {
        public void Reset()
        {
            registers.Clear();
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case VOSSR:
                // VOSRDY, ACTVOSRDY and the scale selected in VOSCR
                return (1u << 3) | (1u << 13) | (((Register(VOSCR) >> 4) & 3) << 14);
            case BDSR:
                return 1u << 16;
            case VMSR:
                // VDDIO2RDY and USB33RDY
                return (1u << 20) | (1u << 24);
            default:
                return Register(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            registers[offset] = value;
        }

        public long Size => 0x400;

        private uint Register(long offset) =>
            registers.TryGetValue(offset, out var value) ? value : 0;

        private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>();

        private const long VOSCR = 0x10;
        private const long VOSSR = 0x14;
        private const long BDSR = 0x28;
        private const long VMSR = 0x3C;
    }
}
