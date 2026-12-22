//
// STM32H5 external interrupts for the 16 GPIO lines. The port for each line
// is selected in EXTICR here, not in a SYSCFG, and each line has its own
// interrupt. Input N of receiver P is pin N of port P.
//
using System.Collections.Generic;
using System.Collections.ObjectModel;

using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.IRQControllers
{
    public class AP_STM32H5_EXTI : IDoubleWordPeripheral, IKnownSize,
        ILocalGPIOReceiver, INumberedGPIOOutput
    {
        public AP_STM32H5_EXTI()
        {
            var connections = new Dictionary<int, IGPIO>();
            for(var i = 0; i < Lines; i++)
            {
                connections[i] = new GPIO();
            }
            Connections = new ReadOnlyDictionary<int, IGPIO>(connections);
            for(var port = 0; port < Ports; port++)
            {
                receivers[port] = new PortReceiver(this, port);
            }
        }

        public void Reset()
        {
            registers.Clear();
            risingPending = 0;
            fallingPending = 0;
            Update();
        }

        public IGPIOReceiver GetLocalReceiver(int index) => receivers[index];

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case RPR1: return risingPending;
            case FPR1: return fallingPending;
            case SWIER1: return 0;
            default: return Register(offset);
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case RPR1: risingPending &= ~value; break;
            case FPR1: fallingPending &= ~value; break;
            case SWIER1: risingPending |= value & 0xFFFF; break;
            default: registers[offset] = value; break;
            }
            Update();
        }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }
        public long Size => 0x400;

        private void Edge(int port, int line, bool rising)
        {
            var selection = (Register(EXTICR1 + 4 * (line / 4)) >> (8 * (line % 4))) & 0xFF;
            if(selection != port)
            {
                return;
            }
            var mask = 1u << line;
            if(rising && (Register(RTSR1) & mask) != 0)
            {
                risingPending |= mask;
            }
            else if(!rising && (Register(FTSR1) & mask) != 0)
            {
                fallingPending |= mask;
            }
            Update();
        }

        private void Update()
        {
            var active = (risingPending | fallingPending) & Register(IMR1);
            for(var i = 0; i < Lines; i++)
            {
                Connections[i].Set((active & (1u << i)) != 0);
            }
        }

        private uint Register(long offset) =>
            registers.TryGetValue(offset, out var value) ? value : 0;

        private uint risingPending;
        private uint fallingPending;
        private readonly Dictionary<long, uint> registers = new Dictionary<long, uint>();
        private readonly PortReceiver[] receivers = new PortReceiver[Ports];

        private const int Lines = 16;
        private const int Ports = 9;
        private const long RTSR1 = 0x00;
        private const long FTSR1 = 0x04;
        private const long SWIER1 = 0x08;
        private const long RPR1 = 0x0C;
        private const long FPR1 = 0x10;
        private const long EXTICR1 = 0x60;
        private const long IMR1 = 0x80;

        private class PortReceiver : IGPIOReceiver
        {
            public PortReceiver(AP_STM32H5_EXTI parent, int port)
            {
                this.parent = parent;
                this.port = port;
            }

            public void OnGPIO(int number, bool value)
            {
                if(number < 0 || number >= Lines || state[number] == value)
                {
                    return;
                }
                state[number] = value;
                parent.Edge(port, number, value);
            }

            // pin levels belong to whatever drives them
            public void Reset()
            {
            }

            private readonly AP_STM32H5_EXTI parent;
            private readonly int port;
            private readonly bool[] state = new bool[Lines];
        }
    }
}
