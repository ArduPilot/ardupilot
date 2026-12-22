// ST M95P08 SPI page EEPROM (DS13999 Rev 2), file backed. Models the
// instructions AP_PageEEPROM uses: WREN, RDSR, READ, PGWR and JEDID.
// Fault injection for tests; the cut states are assumptions, the datasheet
// does not define an interrupted write (sections 4.5, 4.7).
//
using System;
using System.IO;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class AP_M95P : ISPIPeripheral, IGPIOReceiver
    {
        public AP_M95P(IMachine machine, string fileName)
        {
            this.machine = machine;
            this.fileName = fileName;
            contents = new byte[Capacity];
            for(var i = 0; i < contents.Length; i++)
            {
                contents[i] = 0xFF;
            }
            if(File.Exists(fileName))
            {
                var saved = File.ReadAllBytes(fileName);
                Array.Copy(saved, contents, Math.Min(saved.Length, contents.Length));
            }
            if(!File.Exists(fileName) || new FileInfo(fileName).Length != Capacity)
            {
                SaveAll();
            }
            pageData = new byte[PageSize];
            PageWriteMicroseconds = TypicalPageWriteMicroseconds;
            CutPartialBytes = PageSize / 2;
            Reset();
        }

        // power-on reset (4.9): contents kept
        public void Reset()
        {
            EndTransactionState();
            writeEnabled = false;
            busyUntilUs = 0;
        }

        public byte Transmit(byte value)
        {
            if(transferByte++ == 0)
            {
                StartInstruction(value);
                return 0;
            }

            switch(command)
            {
            case Command.ReadStatus:
                return (byte)((writeEnabled ? WriteEnableLatch : 0) | (Busy ? WriteInProgress : 0));
            case Command.JedecId:
                return transferByte - 2 < JedecIdBytes.Length ? JedecIdBytes[transferByte - 2] : (byte)0;
            case Command.Read:
                if(transferByte <= AddressLength + 1)
                {
                    address = ((address << 8) | value) % Capacity;
                    return 0;
                }
                return ReadByte();
            case Command.PageWrite:
                if(transferByte <= AddressLength + 1)
                {
                    address = ((address << 8) | value) % Capacity;
                    if(transferByte == AddressLength + 1)
                    {
                        pageBase = address & ~(PageSize - 1);
                        pageOffset = address & (PageSize - 1);
                        Array.Copy(contents, pageBase, pageData, 0, PageSize);
                    }
                    return 0;
                }
                // wraps within the page (6.15)
                pageData[pageOffset] = value;
                pageOffset = (pageOffset + 1) % PageSize;
                pageBytes++;
                return 0;
            default:
                return 0;
            }
        }

        public void FinishTransmission()
        {
            EndTransaction();
        }

        public void OnGPIO(int number, bool value)
        {
            if(value)
            {
                EndTransaction();
            }
        }

        // 0 disables the busy period
        public ulong PageWriteMicroseconds { get; set; }

        // bytes programmed by a Partial cut
        public int CutPartialBytes { get; set; }

        public ulong PageWrites { get; private set; }

        public ulong Cuts { get; private set; }

        // cut the supply during the Nth page write from now and reset;
        // mode: Unchanged, Erased, Partial or Completed
        public void ArmCut(int writesFromNow, string mode)
        {
            if(writesFromNow < 1)
            {
                throw new ArgumentException("writesFromNow must be at least 1");
            }
            cutMode = ParseCutMode(mode);
            cutCountdown = writesFromNow;
            cutPage = -1;
            cutArmed = true;
        }

        // as ArmCut, at the next write to this page
        public void ArmCutAtPage(long pageAddress, string mode)
        {
            cutMode = ParseCutMode(mode);
            cutCountdown = 0;
            cutPage = (int)(pageAddress % Capacity) & ~(PageSize - 1);
            cutArmed = true;
        }

        public void DisarmCut()
        {
            cutArmed = false;
            badWrites = 0;
            rejectedWrites = 0;
        }

        // next count writes store their last byte inverted; the driver
        // only verifies the first 32 bytes
        public void ArmBadWrites(int count)
        {
            badWrites = count;
        }

        // next count writes are not executed
        public void ArmRejectedWrites(int count)
        {
            rejectedWrites = count;
        }

        public void CorruptByte(long byteAddress, byte xorMask)
        {
            var index = (int)(byteAddress % Capacity);
            contents[index] ^= xorMask;
            SavePage(index & ~(PageSize - 1));
        }

        // reads of this page never return the same data twice; -1 stops
        public void SetUnstablePage(long pageAddress)
        {
            unstablePage = pageAddress < 0 ? -1 : (int)(pageAddress % Capacity) & ~(PageSize - 1);
        }

        // one CS-framed transaction for tests, hex in and out
        public string Exchange(string hexBytes)
        {
            var parts = hexBytes.Split(new[] {' ', ','}, StringSplitOptions.RemoveEmptyEntries);
            var result = new string[parts.Length];
            for(var i = 0; i < parts.Length; i++)
            {
                result[i] = Transmit(Convert.ToByte(parts[i], 16)).ToString("X2");
            }
            EndTransaction();
            return string.Join(" ", result);
        }

        public string Dump(long byteAddress, int length)
        {
            var result = new string[length];
            for(var i = 0; i < length; i++)
            {
                result[i] = contents[(int)((byteAddress + i) % Capacity)].ToString("X2");
            }
            return string.Join(" ", result);
        }

        private static CutMode ParseCutMode(string mode)
        {
            if(!Enum.TryParse(mode, true, out CutMode parsed))
            {
                throw new ArgumentException("unknown cut mode " + mode);
            }
            return parsed;
        }

        private bool Busy => busyUntilUs > NowUs;

        private ulong NowUs => (ulong)machine.ElapsedVirtualTime.TimeElapsed.TotalMicroseconds;

        private void StartInstruction(byte value)
        {
            command = (Command)value;
            if(Busy && command != Command.ReadStatus)
            {
                // only RDSR is decoded while busy
                command = Command.Ignored;
                return;
            }
            switch(command)
            {
            case Command.WriteEnable:
                writeEnabled = true;
                break;
            case Command.ReadStatus:
            case Command.JedecId:
            case Command.Read:
            case Command.PageWrite:
                break;
            default:
                if(!warnedUnmodelled)
                {
                    this.Log(LogLevel.Warning, "Unmodelled instruction 0x{0:X2} ignored", value);
                    warnedUnmodelled = true;
                }
                command = Command.Ignored;
                break;
            }
        }

        private byte ReadByte()
        {
            byte result;
            if(unstablePage >= 0 && (address & ~(PageSize - 1)) == unstablePage)
            {
                result = (byte)(contents[address] ^ ++noise);
            }
            else
            {
                result = contents[address];
            }
            address = (address + 1) % Capacity;
            return result;
        }

        private void EndTransaction()
        {
            if(command == Command.PageWrite && writeEnabled && pageBytes > 0)
            {
                ExecutePageWrite();
            }
            EndTransactionState();
        }

        private void ExecutePageWrite()
        {
            writeEnabled = false;
            if(rejectedWrites > 0)
            {
                rejectedWrites--;
                this.Log(LogLevel.Info, "Rejected page write at 0x{0:X6}", pageBase);
                return;
            }
            PageWrites++;
            busyUntilUs = NowUs + PageWriteMicroseconds;

            if(cutArmed && CutMatches())
            {
                cutArmed = false;
                Cuts++;
                ApplyCut();
                SavePage(pageBase);
                this.Log(LogLevel.Info, "Supply cut during page write at 0x{0:X6} ({1})", pageBase, cutMode);
                machine.RequestReset();
                return;
            }

            if(badWrites > 0)
            {
                badWrites--;
                pageData[(pageOffset + PageSize - 1) % PageSize] ^= 0xFF;
                this.Log(LogLevel.Info, "Bad page write at 0x{0:X6}", pageBase);
            }
            Array.Copy(pageData, 0, contents, pageBase, PageSize);
            SavePage(pageBase);
        }

        private bool CutMatches()
        {
            if(cutPage >= 0)
            {
                return pageBase == cutPage;
            }
            return --cutCountdown == 0;
        }

        private void ApplyCut()
        {
            switch(cutMode)
            {
            case CutMode.Unchanged:
                break;
            case CutMode.Erased:
                for(var i = 0; i < PageSize; i++)
                {
                    contents[pageBase + i] = 0xFF;
                }
                break;
            case CutMode.Partial:
                var programmed = Math.Max(0, Math.Min(CutPartialBytes, PageSize));
                for(var i = 0; i < PageSize; i++)
                {
                    contents[pageBase + i] = i < programmed ? pageData[i] : (byte)0xFF;
                }
                break;
            case CutMode.Completed:
                Array.Copy(pageData, 0, contents, pageBase, PageSize);
                break;
            }
        }

        private void EndTransactionState()
        {
            command = Command.None;
            transferByte = 0;
            address = 0;
            pageBytes = 0;
        }

        private void SavePage(int byteAddress)
        {
            try
            {
                using(var stream = new FileStream(fileName, FileMode.OpenOrCreate, FileAccess.Write))
                {
                    stream.Seek(byteAddress, SeekOrigin.Begin);
                    stream.Write(contents, byteAddress, PageSize);
                }
            }
            catch(Exception error)
            {
                this.Log(LogLevel.Error, "Failed to persist page EEPROM to {0}: {1}", fileName, error.Message);
            }
        }

        private void SaveAll()
        {
            try
            {
                var directory = Path.GetDirectoryName(fileName);
                if(!string.IsNullOrEmpty(directory))
                {
                    Directory.CreateDirectory(directory);
                }
                File.WriteAllBytes(fileName, contents);
            }
            catch(Exception error)
            {
                this.Log(LogLevel.Error, "Failed to persist page EEPROM to {0}: {1}", fileName, error.Message);
            }
        }

        private readonly IMachine machine;
        private readonly string fileName;
        private readonly byte[] contents;
        private readonly byte[] pageData;
        private Command command;
        private int transferByte;
        private int address;
        private int pageBase;
        private int pageOffset;
        private int pageBytes;
        private bool writeEnabled;
        private ulong busyUntilUs;
        private bool warnedUnmodelled;
        private bool cutArmed;
        private CutMode cutMode;
        private int cutCountdown;
        private int cutPage;
        private int unstablePage = -1;
        private int badWrites;
        private int rejectedWrites;
        private byte noise;

        // Table 13
        private static readonly byte[] JedecIdBytes = {0x20, 0x00, 0x14};

        private const int Capacity = 1024 * 1024;
        private const int PageSize = 512;
        private const int AddressLength = 3;
        // Table 26: tPW typical
        private const ulong TypicalPageWriteMicroseconds = 2000;
        private const byte WriteInProgress = 1 << 0;
        private const byte WriteEnableLatch = 1 << 1;

        private enum Command : byte
        {
            None = 0x00,
            PageWrite = 0x02,
            Read = 0x03,
            ReadStatus = 0x05,
            WriteEnable = 0x06,
            JedecId = 0x9F,
            Ignored = 0xFF,
        }

        private enum CutMode
        {
            Unchanged,
            Erased,
            Partial,
            Completed,
        }
    }
}
