using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Mechsim
{
    // ADR 0019 decision 3, HX711 frame channel: GPIO input 0 is PD_SCK, output 0 drives DOUT. Layout (offsets from the
    // base): 0x00 the 24-bit conversion word; 0x04 the ready flag (a write of 1 makes the word ready, 0 withdraws it);
    // 0x08 log entry count (a write clears the log); 0x0C overflow flag; entries of
    // one u32 each from 0x10: bits 0 to 7 the read's PD_SCK pulse count, bit 8 set when the read began with no word
    // ready. A ready write or a log clear closes the open read, so the next edge starts a new entry. DOUT is low while a word is ready and unread, shifts the word out MSB first on the first 24 rising edges,
    // and goes high from the 25th edge on, which consumes the word. Registers are 32-bit; access them as double words.
    public class HX711FrameSource : IDoubleWordPeripheral, IKnownSize, IGPIOReceiver, INumberedGPIOOutput
    {
        public HX711FrameSource()
        {
            DOUT = new GPIO();
            Connections = new Dictionary<int, IGPIO> { { 0, DOUT } };
            log = new uint[LogCapacity];
            Reset();
        }

        public void Reset()
        {
            word = 0;
            ready = false;
            clock = false;
            readOpen = false;
            pulses = 0;
            ClearLog();
            DOUT.Set(true);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number != 0)
            {
                this.Log(LogLevel.Warning, "No GPIO input {0}", number);
                return;
            }
            var rising = value && !clock;
            clock = value;
            if(!rising)
            {
                return;
            }
            if(!readOpen)
            {
                readOpen = true;
                readBeganReady = ready;
                pulses = 0;
                if(entryCount >= LogCapacity)
                {
                    overflow = 1;
                    entryIndex = -1;
                }
                else
                {
                    entryIndex = (int)entryCount;
                    entryCount++;
                }
            }
            pulses++;
            if(entryIndex >= 0)
            {
                var entry = pulses & 0xFFu;
                if(!readBeganReady)
                {
                    entry |= NotReadyBit;
                }
                log[entryIndex] = entry;
            }
            if(readBeganReady && pulses <= 24)
            {
                DOUT.Set(((word >> (24 - (int)pulses)) & 1u) != 0);
                return;
            }
            if(ready)
            {
                ready = false;
            }
            DOUT.Set(true);
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
            case WordOffset:
                return word;
            case ReadyOffset:
                if(ready)
                {
                    return 1;
                }
                return 0;
            case LogCountOffset:
                return entryCount;
            case OverflowOffset:
                return overflow;
            }
            if(offset >= LogEntriesOffset && offset < LogEntriesOffset + 4 * LogCapacity && offset % 4 == 0)
            {
                return log[(offset - LogEntriesOffset) / 4];
            }
            return 0;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
            case WordOffset:
                word = value & 0xFFFFFFu;
                return;
            case ReadyOffset:
                readOpen = false;
                pulses = 0;
                ready = value != 0;
                DOUT.Set(!ready);
                return;
            case LogCountOffset:
                ClearLog();
                return;
            }
            this.Log(LogLevel.Warning, "Write to read-only offset 0x{0:X}", offset);
        }

        public long Size => 0x100;

        public GPIO DOUT { get; }

        public IReadOnlyDictionary<int, IGPIO> Connections { get; }

        private void ClearLog()
        {
            readOpen = false;
            entryCount = 0;
            overflow = 0;
            entryIndex = -1;
            Array.Clear(log, 0, log.Length);
        }

        private readonly uint[] log;
        private uint word;
        private bool ready;
        private bool clock;
        private bool readOpen;
        private bool readBeganReady;
        private uint pulses;
        private int entryIndex;
        private uint entryCount;
        private uint overflow;

        private const long WordOffset = 0x00;
        private const long ReadyOffset = 0x04;
        private const long LogCountOffset = 0x08;
        private const long OverflowOffset = 0x0C;
        private const long LogEntriesOffset = 0x10;
        private const int LogCapacity = 60;
        private const uint NotReadyBit = 0x100;
    }
}
