using System;
using System.Collections.Generic;
using Antmicro.Renode.Core;
using Antmicro.Renode.Core.Structure;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.I2C;

namespace Antmicro.Renode.Peripherals.Mechsim
{
    // ADR 0019 decision 3, I2C route 2: answers the firmware's bus transactions from a register image the runtime
    // writes over the system bus, and logs every register write the firmware makes for the runtime to read back.
    // Layout (offsets from the base): slot k at k * 0x200 holds the 7-bit address (+0x00), the flags (+0x01: bit 0
    // present, bit 1 NACK, bit 2 hold: a read returns no byte and is not logged) and the 256-byte register file
    // (+0x100); the log is at 0x800: entry count (u32, a write clears the log), overflow flag (u32), then entries of
    // 0x20 bytes from 0x810 (address, register, length, kind, up to 28 data bytes; kind 0 a write, 1 a read). A write
    // transaction is framed by the stop (FinishTransmission) or by a read: the controller hands over one chunk per
    // NBYTES, so chunks are joined first; the first byte is the register pointer, and data past 28 bytes continues in
    // the next entry at the following register. Each read is logged too (its first register and length, the first 28
    // bytes returned), so the runtime can replay its side effects (ready bits cleared, SIG-044) into the signal layer's
    // device.
    public class I2CTarget : IBytePeripheral, IDoubleWordPeripheral, IKnownSize
    {
        public I2CTarget(IMachine machine, IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>> controller)
        {
            this.machine = machine;
            this.controller = controller;
            slots = new Slot[SlotCount];
            for(var i = 0; i < SlotCount; i++)
            {
                slots[i] = new Slot();
            }
            log = new byte[LogEntryCapacity * LogEntrySize];
            Reset();
        }

        public void Reset()
        {
            for(var i = 0; i < SlotCount; i++)
            {
                Detach(i);
                slots[i].Address = 0;
                slots[i].Flags = 0;
                slots[i].Pointer = 0;
                slots[i].Pending.Clear();
                Array.Clear(slots[i].Registers, 0, slots[i].Registers.Length);
            }
            ClearLog();
        }

        public byte ReadByte(long offset)
        {
            if(offset < LogBase)
            {
                var slot = slots[offset / SlotStride];
                var within = offset % SlotStride;
                if(within == 0)
                {
                    return slot.Address;
                }
                if(within == 1)
                {
                    return slot.Flags;
                }
                if(within >= RegisterFileOffset)
                {
                    return slot.Registers[within - RegisterFileOffset];
                }
                return 0;
            }
            if(offset < LogEntriesBase)
            {
                var header = new byte[8];
                BitConverter.GetBytes(entryCount).CopyTo(header, 0);
                BitConverter.GetBytes(overflow).CopyTo(header, 4);
                var index = offset - LogBase;
                if(index < header.Length)
                {
                    return header[index];
                }
                return 0;
            }
            var logIndex = offset - LogEntriesBase;
            if(logIndex < log.Length)
            {
                return log[logIndex];
            }
            return 0;
        }

        public void WriteByte(long offset, byte value)
        {
            if(offset < LogBase)
            {
                var index = (int)(offset / SlotStride);
                var slot = slots[index];
                var within = offset % SlotStride;
                if(within == 0)
                {
                    slot.Address = (byte)(value & 0x7F);
                    Reconcile(index);
                    return;
                }
                if(within == 1)
                {
                    slot.Flags = value;
                    Reconcile(index);
                    return;
                }
                if(within >= RegisterFileOffset)
                {
                    slot.Registers[within - RegisterFileOffset] = value;
                }
                return;
            }
            if(offset >= LogBase && offset < LogBase + 4)
            {
                ClearLog();
                return;
            }
            this.Log(LogLevel.Warning, "Write to read-only log offset 0x{0:X}", offset);
        }

        public uint ReadDoubleWord(long offset)
        {
            uint value = 0;
            for(var i = 0; i < 4; i++)
            {
                value |= (uint)ReadByte(offset + i) << (8 * i);
            }
            return value;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset >= LogBase && offset < LogEntriesBase)
            {
                WriteByte(offset, (byte)value);
                return;
            }
            for(var i = 0; i < 4; i++)
            {
                WriteByte(offset + i, (byte)(value >> (8 * i)));
            }
        }

        public long Size => 0x1000;

        internal void DeviceWrite(int index, byte[] data)
        {
            slots[index].Pending.AddRange(data);
        }

        internal void DeviceFinish(int index)
        {
            Commit(index);
        }

        internal byte[] DeviceRead(int index, int count)
        {
            Commit(index);
            var slot = slots[index];
            if((slot.Flags & FlagHold) != 0)
            {
                // Renode's STM32F7_I2C fills RXDR only from what a read returns and sets TC or the STOP only once
                // that is drained, so returning nothing holds the read unfinished, as a stuck bus would (FW-051).
                return new byte[0];
            }
            var first = slot.Pointer;
            var result = new byte[count];
            for(var i = 0; i < count; i++)
            {
                result[i] = slot.Registers[slot.Pointer];
                slot.Pointer = (byte)(slot.Pointer + 1);
            }
            Append(slot.Address, first, (byte)Math.Min(count, 255), KindRead, result, 0, Math.Min(count, LogEntrySize - 4));
            return result;
        }

        private void Commit(int index)
        {
            var slot = slots[index];
            if(slot.Pending.Count == 0)
            {
                return;
            }
            var bytes = slot.Pending.ToArray();
            slot.Pending.Clear();
            slot.Pointer = bytes[0];
            var offset = 1;
            while(offset < bytes.Length)
            {
                var count = Math.Min(LogEntrySize - 4, bytes.Length - offset);
                Append(slot.Address, slot.Pointer, (byte)count, KindWrite, bytes, offset, count);
                slot.Pointer = (byte)(slot.Pointer + count);
                offset += count;
            }
        }

        private void Append(byte address, byte register, byte length, byte kind, byte[] data, int offset, int count)
        {
            if(entryCount >= LogEntryCapacity)
            {
                overflow = 1;
                return;
            }
            var at = (int)entryCount * LogEntrySize;
            log[at] = address;
            log[at + 1] = register;
            log[at + 2] = length;
            log[at + 3] = kind;
            Array.Copy(data, offset, log, at + 4, count);
            entryCount++;
        }

        private void Reconcile(int index)
        {
            var slot = slots[index];
            var wanted = (slot.Flags & FlagPresent) != 0 && (slot.Flags & FlagNack) == 0 && slot.Address != 0;
            if(slot.Device != null && (!wanted || slot.RegisteredAddress != slot.Address))
            {
                Detach(index);
            }
            if(wanted && slot.Device == null)
            {
                var device = new Device(this, index);
                controller.Register(device, new NumberRegistrationPoint<int>(slot.Address));
                slot.Device = device;
                slot.RegisteredAddress = slot.Address;
            }
        }

        private void Detach(int index)
        {
            var slot = slots[index];
            if(slot.Device == null)
            {
                return;
            }
            controller.Unregister(slot.Device);
            slot.Device = null;
            slot.Pending.Clear();
        }

        private void ClearLog()
        {
            entryCount = 0;
            overflow = 0;
            Array.Clear(log, 0, log.Length);
        }

        private readonly IMachine machine;
        private readonly IPeripheralContainer<II2CPeripheral, NumberRegistrationPoint<int>> controller;
        private readonly Slot[] slots;
        private readonly byte[] log;
        private uint entryCount;
        private uint overflow;

        private const int SlotCount = 4;
        private const long SlotStride = 0x200;
        private const long RegisterFileOffset = 0x100;
        private const long LogBase = 0x800;
        private const long LogEntriesBase = 0x810;
        private const int LogEntrySize = 0x20;
        private const int LogEntryCapacity = 63;
        private const byte FlagPresent = 0x1;
        private const byte FlagNack = 0x2;
        private const byte FlagHold = 0x4;
        private const byte KindWrite = 0;
        private const byte KindRead = 1;

        private class Slot
        {
            public byte Address;
            public byte Flags;
            public byte Pointer;
            public byte RegisteredAddress;
            public Device Device;
            public readonly byte[] Registers = new byte[256];
            public readonly List<byte> Pending = new List<byte>();
        }

        private class Device : II2CPeripheral
        {
            public Device(I2CTarget owner, int index)
            {
                this.owner = owner;
                this.index = index;
            }

            public void Write(byte[] data)
            {
                owner.DeviceWrite(index, data);
            }

            public byte[] Read(int count = 1)
            {
                return owner.DeviceRead(index, count);
            }

            public void FinishTransmission()
            {
                owner.DeviceFinish(index);
            }

            public void Reset()
            {
            }

            private readonly I2CTarget owner;
            private readonly int index;
        }
    }
}
