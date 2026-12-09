// Coaxial63100_TIM7.cs - Lazy TIM7 + DMA1_Stream2 keepalive pump for the STO chain.
// board_sto.c paces a finite (non-circular) DMA1_Stream2 burst of alternating PA10 BSRR words off
// TIM7 update DMA requests (UDE) so main() sleeps in WFI while AFE_ON is up and MOE is clear.
// Counting TIM7 lazily on VirtualClock avoids 200 kHz timer/GPIO events in Renode while preserving
// exact 200 kHz PA10 edges and the non-circular NDTR liveness lease: if main() stops renewing
// NDTR, Stream2 exhausts its burst and STO trips identically to silicon.

using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Analog;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.Miscellaneous;

namespace Antmicro.Renode.Peripherals.Timers
{
    public class Coaxial63100_TIM7 : IDoubleWordPeripheral, IKnownSize
    {
        public Coaxial63100_TIM7(IMachine machine, IBusPeripheral dma, Coaxial63100_STO sto,
                                 ulong frequency = 237500000)
        {
            this.machine = machine;
            this.sto = sto;
            this.frequency = frequency;
            machine.SystemBus.SetHookBeforePeripheralWrite<uint>(dma, BeforeDmaWrite);
            machine.SystemBus.SetHookAfterPeripheralRead<uint>(dma, AfterDmaRead);
            sto.BeforeAdvance += Sync;
            Reset();
        }

        public long Size => 0x400;

        public void Reset()
        {
            Array.Clear(registers, 0, registers.Length);
            registers[Arr / 4] = 0xFFFF;
            streamCr = 0;
            streamNdtr = 0;
            streamPar = 0;
            carry = 0.0;
            lastTime = 0.0;
            synced = false;
        }

        public uint ReadDoubleWord(long offset)
        {
            return (offset >= 0 && offset < Size) ? registers[offset / 4] : 0U;
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            if(offset < 0 || offset >= Size)
            {
                return;
            }
            Sync();
            registers[offset / 4] = value;
        }

        private uint BeforeDmaWrite(uint value, long offset)
        {
            switch(offset)
            {
                case Stream2Cr:
                    Sync();
                    streamCr = value;
                    if((value & DmaEn) == 0)
                    {
                        carry = 0.0;
                    }
                    // Keep Renode's STM32DMA idle on stream 2; this model retires NDTR lazily.
                    return value & ~DmaEn;
                case Stream2Ndtr:
                    Sync();
                    streamNdtr = value & 0xFFFFU;
                    carry = 0.0;
                    return value;
                case Stream2Par:
                    streamPar = value;
                    return value;
                default:
                    return value;
            }
        }

        private uint AfterDmaRead(uint value, long offset)
        {
            switch(offset)
            {
                case Stream2Cr:
                    Sync();
                    return streamCr;
                case Stream2Ndtr:
                    Sync();
                    return streamNdtr;
                default:
                    return value;
            }
        }

        private bool Active => (registers[Cr1 / 4] & CenBit) != 0
                               && (registers[Dier / 4] & UdeBit) != 0
                               && (streamCr & DmaEn) != 0
                               && streamNdtr > 0
                               && streamPar == GpioaBsrr;

        private double EdgeHz
        {
            get
            {
                var psc = (registers[Psc / 4] & 0xFFFFU) + 1.0;
                var arr = (registers[Arr / 4] & 0xFFFFU) + 1.0;
                return frequency / (psc * arr);
            }
        }

        private void Sync()
        {
            var now = VirtualClock.Of(machine).Seconds;
            if(!synced)
            {
                lastTime = now;
                synced = true;
                return;
            }
            var dt = now - lastTime;
            lastTime = now;
            if(dt <= 0.0 || !Active)
            {
                return;
            }
            var hz = EdgeHz;
            var total = dt * hz + carry;
            var want = (uint)Math.Floor(total);
            if(want == 0)
            {
                carry = total;
                return;
            }
            var retired = Math.Min(want, streamNdtr);
            carry = (retired < streamNdtr) ? (total - retired) : 0.0;
            streamNdtr -= retired;
            if(streamNdtr == 0)
            {
                streamCr &= ~DmaEn;
            }
            if(retired > 0)
            {
                sto.Pump((int)retired, 1.0 / hz);
            }
        }

        private readonly IMachine machine;
        private readonly Coaxial63100_STO sto;
        private readonly ulong frequency;
        private readonly uint[] registers = new uint[0x400 / 4];
        private uint streamCr;
        private uint streamNdtr;
        private uint streamPar;
        private double carry;
        private double lastTime;
        private bool synced;

        private const long Cr1 = 0x00;
        private const long Dier = 0x0C;
        private const long Psc = 0x28;
        private const long Arr = 0x2C;
        private const uint CenBit = 1U;
        private const uint UdeBit = 1U << 8;

        // DMA1_Stream2 offsets inside DMA1 (0x40020000) and target GPIOA->BSRR (0x58020018).
        private const long Stream2Cr = 0x40;
        private const long Stream2Ndtr = 0x44;
        private const long Stream2Par = 0x48;
        private const uint DmaEn = 1U;
        private const uint GpioaBsrr = 0x58020018U;
    }
}
