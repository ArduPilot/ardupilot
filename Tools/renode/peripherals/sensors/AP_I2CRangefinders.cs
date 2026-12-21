// Physics-driven I2C rangefinders used by the ArduPilot production backends.
using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.I2C;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.Sensors
{
    internal static class AP_I2CRangefinderPhysics
    {
        public static double DistanceMetres(AP_PhysicsState physics, uint index)
        {
            var truth = physics.Current;
            return truth.TimestampUs == 0
                ? DefaultDistanceMetres
                : truth.RangefinderM[index];
        }

        public static ushort DistanceCentimetres(AP_PhysicsState physics, uint index)
        {
            return ClampUInt16(DistanceMetres(physics, index) * 100.0);
        }

        public static ushort DistanceMillimetres(AP_PhysicsState physics, uint index)
        {
            return ClampUInt16(DistanceMetres(physics, index) * 1000.0);
        }

        public static ushort ClampUInt16(double value)
        {
            return (ushort)Math.Max(1, Math.Min(ushort.MaxValue, Math.Round(value)));
        }

        private const double DefaultDistanceMetres = 5.0;
    }

    // MaxBotix I2CXL at 0x70: command 0x51 followed by a big-endian cm word.
    public class AP_MaxSonarI2C : II2CPeripheral
    {
        public AP_MaxSonarI2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            readIndex = 0;
            readSinceFinish = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                WriteCount++;
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public byte[] Read(int count = 1)
        {
            var distance = AP_I2CRangefinderPhysics.DistanceCentimetres(
                physics, RangefinderIndex);
            var sample = new byte[] { (byte)(distance >> 8), (byte)distance };
            return CopySample(sample, count);
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private byte[] CopySample(byte[] sample, int count)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[(readIndex + i) % sample.Length];
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) % sample.Length;
            readSinceFinish = true;
            return result;
        }

        private readonly AP_PhysicsState physics;
        private int readIndex;
        private bool readSinceFinish;
    }

    // Benewake TFS20-L at 0x10 using its little-endian register map.
    public class AP_TFS20L : AP_I2CRegisterDevice
    {
        public AP_TFS20L(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            Registers[VersionMajor] = 1;
            Registers[VersionMajor + 1] = 0;
            Registers[VersionMajor + 2] = 0;
        }

        public override byte[] Read(int count = 1)
        {
            var distance = AP_I2CRangefinderPhysics.DistanceCentimetres(
                physics, RangefinderIndex);
            Registers[Distance] = (byte)distance;
            Registers[Distance + 1] = (byte)(distance >> 8);
            var strength = SuppressData ? 0 : SignalStrength;
            Registers[Strength] = (byte)strength;
            Registers[Strength + 1] = (byte)(strength >> 8);
            return base.Read(count);
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }

        private readonly AP_PhysicsState physics;
        private const byte Distance = 0x00;
        private const byte Strength = 0x02;
        private const byte VersionMajor = 0x0C;
        private const ushort SignalStrength = 200;
    }

    // Benewake TFMini Plus command protocol at 0x10.
    public class AP_TFMiniPlusI2C : II2CPeripheral
    {
        public AP_TFMiniPlusI2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            command = 0;
            readIndex = 0;
            readSinceFinish = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            WriteCount++;
            command = data.Length > 2 ? data[2] : (byte)0;
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            byte[] sample;
            if(command == FirmwareVersionCommand)
            {
                sample = new byte[] { 0x5A, 0x07, 0x01, 0x03, 0x00, 0x02, 0x00 };
            }
            else
            {
                var distance = AP_I2CRangefinderPhysics.DistanceCentimetres(
                    physics, RangefinderIndex);
                var strength = SuppressData ? 0 : SignalStrength;
                sample = new byte[] {
                    0x59, 0x59,
                    (byte)distance, (byte)(distance >> 8),
                    (byte)strength, (byte)(strength >> 8),
                    0, 0, 0, 0, 0,
                };
            }
            byte checksum = 0;
            for(var i = 0; i < sample.Length - 1; i++)
            {
                checksum += sample[i];
            }
            sample[sample.Length - 1] = checksum;
            return CopySample(sample, count);
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private byte[] CopySample(byte[] sample, int count)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[(readIndex + i) % sample.Length];
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) % sample.Length;
            readSinceFinish = true;
            return result;
        }

        private readonly AP_PhysicsState physics;
        private byte command;
        private int readIndex;
        private bool readSinceFinish;
        private const byte FirmwareVersionCommand = 0x01;
        private const ushort SignalStrength = 200;
    }

    // TeraRanger Evo at 0x31: WHOAMI register and CRC-protected millimetres.
    public class AP_TeraRangerI2C : II2CPeripheral
    {
        public AP_TeraRangerI2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            command = 0;
            readIndex = 0;
            readSinceFinish = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            WriteCount++;
            command = data[0];
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            byte[] sample;
            if(command == WhoAmIRegister)
            {
                sample = new byte[] { WhoAmIValue };
            }
            else
            {
                var distance = AP_I2CRangefinderPhysics.DistanceMillimetres(
                    physics, RangefinderIndex);
                sample = new byte[] { (byte)(distance >> 8), (byte)distance, 0 };
                sample[2] = CalculateCrc8(sample[0], sample[1]);
                if(SuppressData)
                {
                    sample[2] ^= 0xFF;
                }
            }
            return CopySample(sample, count);
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private byte[] CopySample(byte[] sample, int count)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[(readIndex + i) % sample.Length];
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) % sample.Length;
            readSinceFinish = true;
            return result;
        }

        private static byte CalculateCrc8(byte first, byte second)
        {
            byte crc = 0;
            foreach(var value in new byte[] { first, second })
            {
                crc ^= value;
                for(var bit = 0; bit < 8; bit++)
                {
                    crc = (byte)((crc & 0x80) != 0
                        ? (crc << 1) ^ 0x07
                        : crc << 1);
                }
            }
            return crc;
        }

        private readonly AP_PhysicsState physics;
        private byte command;
        private int readIndex;
        private bool readSinceFinish;
        private const byte WhoAmIRegister = 0x01;
        private const byte WhoAmIValue = 0xA1;
    }

    // Nooploop TOFSense F2 at 0x08 using its little-endian eight-byte packet.
    public class AP_TOFSenseF_I2C : II2CPeripheral
    {
        public AP_TOFSenseF_I2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
        }

        public void Reset()
        {
        }

        public void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                WriteCount++;
            }
        }

        public byte[] Read(int count = 1)
        {
            var distance = (uint)Math.Round(
                AP_I2CRangefinderPhysics.DistanceMetres(
                    physics, RangefinderIndex) * 1000.0);
            var statusAndStrength = SuppressData ? 0U : 100U << 16 | 1U;
            var sample = new byte[] {
                (byte)distance, (byte)(distance >> 8),
                (byte)(distance >> 16), (byte)(distance >> 24),
                (byte)statusAndStrength, (byte)(statusAndStrength >> 8),
                (byte)(statusAndStrength >> 16), (byte)(statusAndStrength >> 24),
            };
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[i % sample.Length];
            }
            ReadCount += (ulong)count;
            return result;
        }

        public void FinishTransmission()
        {
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private readonly AP_PhysicsState physics;
    }

    // LightWare GRF-250/500 at 0x66 using its register-like message IDs.
    public class AP_LightWareGRF_I2C : II2CPeripheral
    {
        public AP_LightWareGRF_I2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            messageId = ProductName;
            updateRate = 50;
            distanceOutput = 5;
            readIndex = 0;
            readSinceFinish = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            WriteCount++;
            messageId = data[0];
            if(data.Length >= 5)
            {
                var value = (uint)(data[1] | data[2] << 8 |
                    data[3] << 16 | data[4] << 24);
                if(messageId == UpdateRate)
                {
                    updateRate = value;
                }
                else if(messageId == DistanceOutput)
                {
                    distanceOutput = value;
                }
            }
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            byte[] sample;
            switch(messageId)
            {
            case ProductName:
                sample = new byte[16];
                Array.Copy(new byte[] { (byte)'G', (byte)'R', (byte)'F',
                    (byte)'-', (byte)'2', (byte)'5', (byte)'0' }, sample, 7);
                break;
            case UpdateRate:
                sample = UInt32LittleEndian(updateRate);
                break;
            case DistanceOutput:
                sample = UInt32LittleEndian(distanceOutput);
                break;
            case DistanceDataCm:
                var distanceDecimetres = SuppressData ? 0U : (uint)Math.Round(
                    AP_I2CRangefinderPhysics.DistanceMetres(
                        physics, RangefinderIndex) * 10.0);
                sample = new byte[8];
                Array.Copy(UInt32LittleEndian(distanceDecimetres), sample, 4);
                Array.Copy(UInt32LittleEndian(100), 0, sample, 4, 4);
                break;
            default:
                sample = new byte[count];
                break;
            }
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[(readIndex + i) % sample.Length];
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) % sample.Length;
            readSinceFinish = true;
            return result;
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private static byte[] UInt32LittleEndian(uint value)
        {
            return new byte[] {
                (byte)value, (byte)(value >> 8),
                (byte)(value >> 16), (byte)(value >> 24),
            };
        }

        private readonly AP_PhysicsState physics;
        private byte messageId;
        private uint updateRate;
        private uint distanceOutput;
        private int readIndex;
        private bool readSinceFinish;
        private const byte ProductName = 0;
        private const byte DistanceOutput = 27;
        private const byte DistanceDataCm = 44;
        private const byte UpdateRate = 74;
    }

    // Legacy LightWare I2C protocol at a configurable address. Returning no
    // response bytes to the newer ASCII handshake deliberately selects the
    // production driver's two-byte legacy register path.
    public class AP_LightWareLegacyI2C : II2CPeripheral
    {
        public AP_LightWareLegacyI2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            register = 0;
            readIndex = 0;
            readSinceFinish = false;
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            WriteCount++;
            register = data.Length == 1 ? data[0] : AsciiCommand;
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            ushort value;
            if(register == LostSignalTimeout)
            {
                value = 20;
            }
            else if(register == DistanceRegister)
            {
                value = AP_I2CRangefinderPhysics.DistanceCentimetres(
                    physics, RangefinderIndex);
            }
            else
            {
                value = 0;
            }
            var sample = new byte[] { (byte)(value >> 8), (byte)value };
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = sample[(readIndex + i) % sample.Length];
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) % sample.Length;
            readSinceFinish = true;
            return result;
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private readonly AP_PhysicsState physics;
        private byte register;
        private int readIndex;
        private bool readSinceFinish;
        private const byte DistanceRegister = 0;
        private const byte LostSignalTimeout = 22;
        private const byte AsciiCommand = 0xFF;
    }

    // Garmin/PulsedLight LidarLite V3 at 0x62. Register 0x0F is addressed
    // with the auto-increment bit set for the big-endian distance word.
    public class AP_LidarLiteI2C : AP_I2CRegisterDevice
    {
        public AP_LidarLiteI2C(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public override void Reset()
        {
            base.Reset();
            Registers[HardwareVersion] = 0x15;
            Registers[SoftwareVersion] = 1;
        }

        public override void Write(byte[] data)
        {
            if(data.Length > 0)
            {
                var normalized = (byte[])data.Clone();
                normalized[0] &= 0x7F;
                base.Write(normalized);
                return;
            }
            base.Write(data);
        }

        public override byte[] Read(int count = 1)
        {
            var distance = AP_I2CRangefinderPhysics.DistanceCentimetres(
                physics, RangefinderIndex);
            Registers[DistanceRegister] = (byte)(distance >> 8);
            Registers[DistanceRegister + 1] = (byte)distance;
            return base.Read(count);
        }

        public uint RangefinderIndex { get; set; }

        private readonly AP_PhysicsState physics;
        private const byte DistanceRegister = 0x0F;
        private const byte HardwareVersion = 0x41;
        private const byte SoftwareVersion = 0x4F;
    }

    // VL53L0X at 0x29. The model retains the sensor's paged 8-bit register
    // state while supplying hardware-owned SPAD, ready and range registers.
    public class AP_VL53L0X : II2CPeripheral
    {
        public AP_VL53L0X(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            registers.Clear();
            page = 0;
            register = 0;
            readIndex = 0;
            readSinceFinish = false;
            SetRegister(0, 0xC0, 0xEE);
            SetRegister(0, 0xC1, 0xAA);
            for(var offset = 0; offset < 6; offset++)
            {
                SetRegister(0, 0xB0 + offset, 0xFF);
            }
        }

        public void Write(byte[] data)
        {
            if(data.Length == 0)
            {
                return;
            }
            WriteCount++;
            register = data[0];
            if(data.Length > 1)
            {
                for(var offset = 1; offset < data.Length; offset++)
                {
                    var target = (byte)(register + offset - 1);
                    if(target == PageSelect)
                    {
                        page = data[offset];
                    }
                    else
                    {
                        SetRegister(page, target, data[offset]);
                    }
                }
            }
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(page, (byte)(register + readIndex + i));
            }
            ReadCount += (ulong)count;
            readIndex = (readIndex + count) & 0xFF;
            readSinceFinish = true;
            return result;
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private byte ReadRegister(byte selectedPage, byte address)
        {
            if(selectedPage == 0 && address == InterruptStatus)
            {
                return SuppressData ? (byte)0 : (byte)7;
            }
            if(selectedPage == 0 &&
                (address == RangeHigh || address == RangeHigh + 1))
            {
                var distance = AP_I2CRangefinderPhysics.DistanceMillimetres(
                    physics, RangefinderIndex);
                return address == RangeHigh
                    ? (byte)(distance >> 8)
                    : (byte)distance;
            }
            if(selectedPage == 7 && address == SpadReady)
            {
                return 1;
            }
            if(selectedPage == 7 && address == SpadInfo)
            {
                return 0x8C;
            }
            return GetRegister(selectedPage, address);
        }

        private byte GetRegister(byte selectedPage, int address)
        {
            byte value;
            return registers.TryGetValue(selectedPage << 8 | address, out value)
                ? value : (byte)0;
        }

        private void SetRegister(byte selectedPage, int address, byte value)
        {
            registers[selectedPage << 8 | address] = value;
        }

        private readonly AP_PhysicsState physics;
        private readonly Dictionary<int, byte> registers = new Dictionary<int, byte>();
        private byte page;
        private byte register;
        private int readIndex;
        private bool readSinceFinish;
        private const byte PageSelect = 0xFF;
        private const byte InterruptStatus = 0x13;
        private const byte RangeHigh = 0x1E;
        private const byte SpadReady = 0x83;
        private const byte SpadInfo = 0x92;
    }

    // VL53L1X at 0x29 with a flat 16-bit register address space. Startup
    // defaults are sufficient for the production timing calculations; all
    // configuration writes remain readable by later calibration steps.
    public class AP_VL53L1X : II2CPeripheral
    {
        public AP_VL53L1X(IMachine machine)
        {
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            registers.Clear();
            register = 0;
            readIndex = 0;
            readSinceFinish = false;
            SetRegister(IdentityModel, 0xEA);
            SetRegister(IdentityModule, 0xCC);
            SetRegister16(FastOscFrequency, 0x0A00);
            SetRegister16(OscCalibrate, 0x00A0);
            SetRegister(VcselPeriodA, 0x0F);
            SetRegister(VcselPeriodB, 0x0D);
            SetRegister16(TimeoutMacroA, 0x000B);
            SetRegister(RangeStatus, RangeComplete);
        }

        public void Write(byte[] data)
        {
            if(data.Length < 2)
            {
                return;
            }
            WriteCount++;
            register = (ushort)((data[0] << 8) | data[1]);
            for(var offset = 2; offset < data.Length; offset++)
            {
                SetRegister(register + offset - 2, data[offset]);
            }
            readIndex = 0;
            readSinceFinish = false;
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(register + readIndex + i);
            }
            ReadCount += (ulong)count;
            readIndex += count;
            readSinceFinish = true;
            return result;
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressData { get; set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private byte ReadRegister(int address)
        {
            if(address == GpioStatus)
            {
                return SuppressData ? (byte)1 : (byte)0;
            }
            if(address == RangeHigh || address == RangeHigh + 1)
            {
                var desired = AP_I2CRangefinderPhysics.DistanceMillimetres(
                    physics, RangefinderIndex);
                var raw = AP_I2CRangefinderPhysics.ClampUInt16(
                    desired * 2048.0 / 2011.0);
                return address == RangeHigh ? (byte)(raw >> 8) : (byte)raw;
            }
            byte value;
            return registers.TryGetValue(address, out value) ? value : (byte)0;
        }

        private void SetRegister(int address, byte value)
        {
            registers[address] = value;
        }

        private void SetRegister16(int address, ushort value)
        {
            SetRegister(address, (byte)(value >> 8));
            SetRegister(address + 1, (byte)value);
        }

        private readonly AP_PhysicsState physics;
        private readonly Dictionary<int, byte> registers = new Dictionary<int, byte>();
        private ushort register;
        private int readIndex;
        private bool readSinceFinish;
        private const int FastOscFrequency = 0x0006;
        private const int GpioStatus = 0x0031;
        private const int TimeoutMacroA = 0x005E;
        private const int VcselPeriodA = 0x0060;
        private const int VcselPeriodB = 0x0063;
        private const int RangeStatus = 0x0089;
        private const int RangeHigh = 0x0096;
        private const int OscCalibrate = 0x00DE;
        private const int IdentityModel = 0x010F;
        private const int IdentityModule = 0x0110;
        private const byte RangeComplete = 9;
    }

    // VL53L7CX 8x8 multizone ToF sensor at 0x29, as driven by the ST ULD in
    // AP_Proximity_VL53L7CX. The register space is paged through 0x7FFF.
    //
    // Simplification: the ST firmware upload is accepted and discarded and the
    // MCU is never really booted. The model answers the ULD boot, firmware
    // access and command handshakes, keeps DCI records written by the host so
    // later read-modify-write cycles see them, and streams 10 Hz 8x8 frames in
    // the ULD's word-swapped block format. Every zone reports the physics
    // distance as a valid target (status 5), i.e. a flat obstacle in view.
    public class AP_VL53L7CX : II2CPeripheral
    {
        public AP_VL53L7CX(IMachine machine)
        {
            this.machine = machine;
            physics = AP_PhysicsState.ForMachine(machine);
            Reset();
        }

        public void Reset()
        {
            Array.Clear(ui, 0, ui.Length);
            registers.Clear();
            dci.Clear();
            page = 0;
            register = 0;
            readIndex = 0;
            readSinceFinish = false;
            ranging = false;
            mcuStopped = false;
            streamCount = 0;
            frame = null;
            lastFrameSeconds = double.NegativeInfinity;
        }

        public void Write(byte[] data)
        {
            if(data.Length < 2)
            {
                return;
            }
            WriteCount++;
            register = (ushort)((data[0] << 8) | data[1]);
            readIndex = 0;
            readSinceFinish = false;
            var length = data.Length - 2;
            if(length == 0)
            {
                return;
            }
            if(register == PageSelect)
            {
                page = data[2];
                return;
            }
            if(page >= FirmwarePageFirst && page <= FirmwarePageLast)
            {
                return;
            }
            if(page == UiPage)
            {
                for(var i = 0; i < length && register + i < ui.Length; i++)
                {
                    ui[register + i] = data[2 + i];
                }
                if(register + length == ui.Length)
                {
                    HandleCommand(register, length);
                }
                return;
            }
            for(var i = 0; i < length; i++)
            {
                WriteRegister(register + i, data[2 + i]);
            }
        }

        public byte[] Read(int count = 1)
        {
            var result = new byte[count];
            var start = register + readIndex;
            if(page == UiPage && start == 0)
            {
                UpdateFrame();
            }
            for(var i = 0; i < count; i++)
            {
                result[i] = ReadRegister(start + i);
            }
            ReadCount += (ulong)count;
            readIndex += count;
            readSinceFinish = true;
            return result;
        }

        public void FinishTransmission()
        {
            if(readSinceFinish)
            {
                readIndex = 0;
                readSinceFinish = false;
            }
        }

        public uint RangefinderIndex { get; set; }
        public bool SuppressOutput { get; set; }
        public bool Ranging => ranging;
        public ulong FrameCount { get; private set; }
        public ulong ReadCount { get; private set; }
        public ulong WriteCount { get; private set; }

        private void WriteRegister(int address, byte value)
        {
            registers[(page << 16) | address] = value;
            if(page != 0)
            {
                return;
            }
            if(address == PowerControl && value == PowerWakeup)
            {
                // Written by the init reboot and when stop_ranging ends.
                ranging = false;
                mcuStopped = false;
            }
            else if(address == McuStop)
            {
                mcuStopped = value != 0;
                if(mcuStopped)
                {
                    ranging = false;
                }
            }
        }

        private byte ReadRegister(int address)
        {
            if(address == PageSelect)
            {
                return page;
            }
            if(page == 0)
            {
                switch(address)
                {
                case DeviceId:
                    return DeviceIdValue;
                case RevisionId:
                    return RevisionIdValue;
                case Go2Status0:
                    // Booted; bit 7 reports a stopped MCU to stop_ranging.
                    return mcuStopped ? (byte)0x81 : (byte)0x01;
                case Go2Status1:
                    return mcuStopped ? McuStoppedStatus : (byte)0;
                }
            }
            if(page == 1 && address == FirmwareAccessStatus)
            {
                return FirmwareAccessReady;
            }
            if(page == UiPage)
            {
                if(address >= UiCommandStatus && address < UiCommandStatus + 4)
                {
                    // Byte 0 answers the NVM request, byte 1 every other
                    // command. Byte 2 below 0x7F reports no MCU error.
                    return CommandStatus[address - UiCommandStatus];
                }
                if(frame != null && address < frame.Length)
                {
                    return frame[address];
                }
                if(address == AutoStopFlag && !ranging)
                {
                    return 0xFF;
                }
                if(address == AutoStopFlag + 1 && !ranging)
                {
                    return 0x04;
                }
                return address < ui.Length ? ui[address] : (byte)0;
            }
            byte value;
            return registers.TryGetValue((page << 16) | address, out value)
                ? value : (byte)0;
        }

        private void HandleCommand(int start, int length)
        {
            if(start == UiCommandEnd - 3 && length == 4)
            {
                if(ui[start + 1] == StartRangingCommand)
                {
                    ranging = true;
                    frame = null;
                    lastFrameSeconds = double.NegativeInfinity;
                }
                return;
            }
            var footer = ui.Length - 8;
            if(start == UiCommandEnd - 11 && length == 12 &&
               ui[footer + 3] == 0x0F && ui[footer + 4] == 0x00 &&
               ui[footer + 5] == 0x02)
            {
                var index = (ui[start] << 8) | ui[start + 1];
                var size = (ui[start + 2] << 4) | (ui[start + 3] >> 4);
                AnswerDciRead(index, size);
                return;
            }
            if(ui[footer + 3] == 0x0F && ui[footer + 4] == 0x05 &&
               ui[footer + 5] == 0x01)
            {
                var size = ((ui[footer + 6] << 8) | ui[footer + 7]) - 8;
                var recordStart = ui.Length - (size + 12);
                if(size <= 0 || recordStart < UiCommandStart)
                {
                    return;
                }
                var index = (ui[recordStart] << 8) | ui[recordStart + 1];
                var stored = new byte[size];
                Array.Copy(ui, recordStart + 4, stored, 0, size);
                dci[index] = stored;
            }
        }

        private void AnswerDciRead(int index, int size)
        {
            if(UiCommandStart + size + 12 > ui.Length)
            {
                return;
            }
            Array.Clear(ui, UiCommandStart, size + 12);
            ui[UiCommandStart] = (byte)(index >> 8);
            ui[UiCommandStart + 1] = (byte)index;
            byte[] stored;
            if(index == RangeDataInfo)
            {
                // start_ranging compares this with its own output size.
                var native = new byte[size];
                if(size >= 10)
                {
                    native[8] = (byte)ResultSize;
                    native[9] = (byte)(ResultSize >> 8);
                }
                stored = SwapWords(native);
            }
            else if(!dci.TryGetValue(index, out stored))
            {
                stored = new byte[0];
            }
            Array.Copy(stored, 0, ui, UiCommandStart + 4,
                       Math.Min(size, stored.Length));
        }

        // Host output size, as configured through VL53L7CX_DCI_OUTPUT_CONFIG.
        private int ResultSize
        {
            get
            {
                byte[] config;
                if(!dci.TryGetValue(OutputConfig, out config) || config.Length < 4)
                {
                    return 0;
                }
                return (config[0] << 24) | (config[1] << 16) |
                       (config[2] << 8) | config[3];
            }
        }

        private void UpdateFrame()
        {
            if(!ranging || SuppressOutput)
            {
                return;
            }
            var now = machine.ElapsedVirtualTime.TimeElapsed.TotalSeconds;
            if(frame != null && now - lastFrameSeconds < FramePeriodSeconds)
            {
                return;
            }
            var size = ResultSize;
            if(size != ExpectedResultSize)
            {
                return;
            }
            lastFrameSeconds = now;
            streamCount = (byte)(streamCount == 254 ? 0 : streamCount + 1);
            FrameCount++;
            var raw = AP_I2CRangefinderPhysics.DistanceMillimetres(
                physics, RangefinderIndex);
            var quarterMm = (short)Math.Min(short.MaxValue, raw * 4);

            // Build the frame in host order, then swap it like the sensor.
            var native = new byte[size];
            native[0] = 0x10;
            native[1] = 0x05;
            native[2] = 0x05;
            native[3] = streamCount;
            native[8] = 0x5A;
            native[9] = streamCount;
            var offset = 16;
            offset = PutHeader(native, offset, StartBlockHeader);
            offset = PutHeader(native, offset, MetadataBlockHeader);
            offset += 12;
            offset = PutHeader(native, offset, CommonDataBlockHeader);
            offset += 4;
            offset = PutHeader(native, offset, TargetCountBlockHeader);
            for(var zone = 0; zone < Zones; zone++)
            {
                native[offset++] = 1;
            }
            offset = PutHeader(native, offset, DistanceBlockHeader);
            for(var zone = 0; zone < Zones; zone++)
            {
                native[offset++] = (byte)quarterMm;
                native[offset++] = (byte)(quarterMm >> 8);
            }
            offset = PutHeader(native, offset, TargetStatusBlockHeader);
            for(var zone = 0; zone < Zones; zone++)
            {
                native[offset++] = ValidTarget;
            }
            native[size - 4] = native[8];
            native[size - 3] = native[9];
            frame = SwapWords(native);
        }

        private static int PutHeader(byte[] buffer, int offset, uint header)
        {
            buffer[offset] = (byte)header;
            buffer[offset + 1] = (byte)(header >> 8);
            buffer[offset + 2] = (byte)(header >> 16);
            buffer[offset + 3] = (byte)(header >> 24);
            return offset + 4;
        }

        private static byte[] SwapWords(byte[] data)
        {
            var result = (byte[])data.Clone();
            for(var i = 0; i + 3 < result.Length; i += 4)
            {
                Array.Reverse(result, i, 4);
            }
            return result;
        }

        private readonly IMachine machine;
        private readonly AP_PhysicsState physics;
        private readonly byte[] ui = new byte[UiCommandEnd + 1];
        private readonly Dictionary<int, byte> registers = new Dictionary<int, byte>();
        private readonly Dictionary<int, byte[]> dci = new Dictionary<int, byte[]>();
        private byte page;
        private ushort register;
        private int readIndex;
        private bool readSinceFinish;
        private bool ranging;
        private bool mcuStopped;
        private byte streamCount;
        private byte[] frame;
        private double lastFrameSeconds;

        private static readonly byte[] CommandStatus = { 0x02, 0x03, 0x00, 0x00 };
        private const int PageSelect = 0x7FFF;
        private const byte UiPage = 2;
        private const byte FirmwarePageFirst = 9;
        private const byte FirmwarePageLast = 11;
        private const int DeviceId = 0x0000;
        private const int RevisionId = 0x0001;
        private const int Go2Status0 = 0x0006;
        private const int Go2Status1 = 0x0007;
        private const int PowerControl = 0x0009;
        private const int McuStop = 0x0014;
        private const int FirmwareAccessStatus = 0x0021;
        private const byte DeviceIdValue = 0xF0;
        private const byte RevisionIdValue = 0x02;
        private const byte PowerWakeup = 0x04;
        private const byte McuStoppedStatus = 0x84;
        private const byte FirmwareAccessReady = 0x10;
        private const int UiCommandStatus = 0x2C00;
        private const int UiCommandStart = 0x2C04;
        private const int UiCommandEnd = 0x2FFF;
        private const int AutoStopFlag = 0x2FFC;
        private const byte StartRangingCommand = 0x03;
        private const int RangeDataInfo = 0x5440;
        private const int OutputConfig = 0xD968;
        private const int Zones = 64;
        private const byte ValidTarget = 5;
        private const double FramePeriodSeconds = 0.1;
        // Start, metadata, common data, target count, distance and status
        // blocks enabled by the ArduPilot platform.h, plus 24 framing bytes.
        // Any other output layout is deliberately left without frames.
        private const int ExpectedResultSize = 320;
        private const uint StartBlockHeader = 0x0000000D;
        private const uint MetadataBlockHeader = 0x54B400C0;
        private const uint CommonDataBlockHeader = 0x54C00040;
        private const uint TargetCountBlockHeader = 0xDB840401;
        private const uint DistanceBlockHeader = 0xDF440402;
        private const uint TargetStatusBlockHeader = 0xE0840401;
    }
}
