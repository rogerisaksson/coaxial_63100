// FastDWT.cs - The Cortex-M DWT's cycle counter off the machine's virtual clock (VirtualClock.cs),
// so it runs with virtual time without syncing it: Renode's DWT syncs virtual time on every CYCCNT
// read, and the firmware reads it three times a main-loop pass - the emulator's bottleneck.
// CYCCNT counts at `clock`'s frequency, the core's as the RCC sets it - the
// bootloader's 160 MHz, the app's 475 - taken up on the first read after the RCC was written or
// the part reset: at a fixed 475 the bootloader's t1.5 was 253 us, and a frame split across a
// quantum was lost.
// CYCCNTENA and CYCCNT only; the rest reads zero.

using System;
using System.Linq;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.CPU;

namespace Antmicro.Renode.Peripherals.Miscellaneous
{
    public class FastDWT : IDoubleWordPeripheral, IKnownSize
    {
        public FastDWT(IMachine machine, IHasFrequency clock, IBusPeripheral rcc)
        {
            this.machine = machine;
            this.clock = clock;
            // The clock's rate asked of it again only once the RCC was written: the RCC's writes set it
            // (the image's 96 by its PLL, the bootloader's 12), and asked every read the rate took most of
            // a read's 413-439 ns, eight reads a period under the drive.
            machine.SystemBus.SetHookBeforePeripheralWrite<uint>(rcc, (value, offset) =>
            {
                stale = true;
                return value;
            });
        }

        public long Size => 0x1000;

        public void Reset()
        {
            control = 0;
            held = 0;
            stale = true;
        }

        public uint ReadDoubleWord(long offset)
        {
            switch(offset)
            {
                case Control:
                    return control;
                case CycleCounter:
                    return Counting ? Raw() + shift : held;
                default:
                    return 0;
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            switch(offset)
            {
                case Control:
                    var now = ReadDoubleWord(CycleCounter);
                    control = value;
                    Set(now);
                    break;
                case CycleCounter:
                    Set(value);
                    break;
            }
        }

        private bool Counting => (control & CycleCountEnable) != 0;

        /// <summary>The counter reads `value` from here on, counting or held.</summary>
        private void Set(uint value)
        {
            held = value;
            shift = value - Raw();
        }

        /// <summary>Cycles since the machine's start, `clock`'s a second, on its virtual clock.</summary>
        private uint Raw()
        {
            if(time == null)
            {
                time = VirtualClock.Of(machine);
            }
            var now = time.Seconds;
            if(stale)
            {
                stale = false;
                var set = clock.Frequency;
                if(set != rate)
                {
                    cycles += (now - from) * rate;
                    from = now;
                    rate = set;
                }
            }
            return (uint)(ulong)(cycles + (now - from) * rate);
        }

        private readonly IMachine machine;
        private readonly IHasFrequency clock;
        private VirtualClock time;
        private volatile bool stale = true;
        private ulong rate;
        private double cycles;
        private double from;
        private uint control;
        private uint held;
        private uint shift;

        private const long Control = 0x0;
        private const long CycleCounter = 0x4;
        private const uint CycleCountEnable = 1U;
    }
}
