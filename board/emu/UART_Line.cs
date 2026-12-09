// UART_Line.cs - The wire between a terminal and a UART, and the host's side of an RTU line
// (HostLine), which the console's wire and the limb's adapter (RS485_Adapter.cs) both pace
// with. The wire hangs on the UART's RX pin.

using System;
using System.Collections.Generic;
using System.Net;
using System.Net.Sockets;
using System.Threading;
using Antmicro.Migrant;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Timers;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.UART
{
    /// <summary>A TCP listener for a framed host wire with TCP_NODELAY and atomic frame writes:
    /// Renode's ServerSocketTerminal sends one byte per write with Nagle enabled, which on
    /// Windows loopback stalls bytes 1..N behind a 35-200 ms delayed ACK whenever the board
    /// runs near real time.</summary>
    public sealed class HostSocket
    {
        public HostSocket(Action<byte> onByte, Action onConnect = null)
        {
            this.onByte = onByte;
            this.onConnect = onConnect;
        }

        public void Listen(int port)
        {
            Stop();
            closed = false;
            listener = new TcpListener(IPAddress.Loopback, port);
            listener.Server.SetSocketOption(SocketOptionLevel.Socket, SocketOptionName.ReuseAddress, true);
            listener.Start(4);
            var accept = new Thread(AcceptLoop) { IsBackground = true, Name = "HostSocket.Accept" };
            accept.Start();
            var writer = new Thread(WriteLoop) { IsBackground = true, Name = "HostSocket.Write" };
            writer.Start();
        }

        public void Send(byte value)
        {
            Send(new[] { value });
        }

        public void Send(byte[] data)
        {
            if(data == null || data.Length == 0)
            {
                return;
            }
            lock(txLock)
            {
                if(stream == null)
                {
                    return;
                }
                tx.Enqueue(data);
                Monitor.Pulse(txLock);
            }
        }

        public void Reset()
        {
            lock(txLock)
            {
                tx.Clear();
            }
        }

        public void Stop()
        {
            closed = true;
            try { listener?.Stop(); } catch { }
            lock(txLock)
            {
                try { client?.Close(); } catch { }
                client = null;
                stream = null;
                tx.Clear();
                Monitor.PulseAll(txLock);
            }
        }

        private void AcceptLoop()
        {
            while(!closed)
            {
                TcpClient accepted;
                try
                {
                    accepted = listener.AcceptTcpClient();
                }
                catch
                {
                    break;
                }
                accepted.NoDelay = true;
                var net = accepted.GetStream();
                TcpClient prior;
                lock(txLock)
                {
                    prior = client;
                    client = accepted;
                    stream = net;
                    tx.Clear();
                }
                if(prior != null)
                {
                    try { prior.Close(); } catch { }
                }
                onConnect?.Invoke();
                var reader = new Thread(() => ReadLoop(accepted, net))
                {
                    IsBackground = true,
                    Name = "HostSocket.Read"
                };
                reader.Start();
            }
        }

        private void ReadLoop(TcpClient accepted, NetworkStream net)
        {
            var buf = new byte[4096];
            try
            {
                int n;
                while(!closed && (n = net.Read(buf, 0, buf.Length)) > 0)
                {
                    for(var k = 0; k < n; k++)
                    {
                        onByte(buf[k]);
                    }
                }
            }
            catch
            {
            }
            lock(txLock)
            {
                if(ReferenceEquals(client, accepted))
                {
                    client = null;
                    stream = null;
                }
            }
            try { accepted.Close(); } catch { }
        }

        private void WriteLoop()
        {
            while(!closed)
            {
                NetworkStream target;
                byte[] chunk;
                lock(txLock)
                {
                    while(!closed && (tx.Count == 0 || stream == null))
                    {
                        Monitor.Wait(txLock);
                    }
                    if(closed)
                    {
                        break;
                    }
                    target = stream;
                    chunk = tx.Dequeue();
                }
                if(chunk != null && chunk.Length > 0 && target != null)
                {
                    try
                    {
                        target.Write(chunk, 0, chunk.Length);
                    }
                    catch
                    {
                    }
                }
            }
        }

        private readonly Action<byte> onByte;
        private readonly Action onConnect;
        private readonly object txLock = new object();
        private readonly Queue<byte[]> tx = new Queue<byte[]>();
        private TcpListener listener;
        private TcpClient client;
        private NetworkStream stream;
        private volatile bool closed;
    }
    /// <summary>A host's writes onto an RTU line, a frame each (tools/emu/protocol_frames.py: its
    /// length ahead of it), one character time apart at the line's baud in virtual time. A frame
    /// goes on whole once all of it has come - Renode hands a write over in pieces, one to three
    /// quanta apart on CI's runner, and a gap inside it broke the frame - and waits
    /// for the line to have been quiet t3.5 and a master's 0.25 ms to act on the last, either
    /// way. The host keeps those gaps on its own clock; at a fraction of real time, and quantized,
    /// they are shorter on the line's: a node still purging its own echo lost the next request's
    /// first bytes, broadcast chunks queued t3.5 apart were lost at 10 Mbit, and
    /// FC05 sent 0.18 s after a 257-byte ADU reached the console 18 ms virtual later, inside that
    /// ADU's 21 ms, and joined it.</summary>
    public sealed class HostLine
    {
        public HostLine(IMachine machine, IPeripheral owner, Func<uint> baud, Action<byte> deliver)
        {
            this.machine = machine;
            this.baud = baud;
            this.deliver = deliver;
            // Built with room for the longest turnaround: a LimitTimer's Value is held to the
            // limit it was made with, not the one it has.
            timer = new LimitTimer(machine.ClockSource, Rate(), owner, "character", limit: uint.MaxValue,
                                   workMode: WorkMode.Periodic, eventEnabled: true);
            timer.Limit = BitsPerCharacter;
            timer.LimitReached += Deliver;
            machine.LocalTimeSource.SyncHook += Drain;
        }

        public void Reset()
        {
            lock(inbox)
            {
                inbox.Clear();
                frame.Clear();
                header = length = 0;
            }
            queue.Clear();
            timer.Enabled = false;
        }

        /// <summary>Reset only the inbound framing parser on a fresh TCP client connection.</summary>
        public void ResetParser()
        {
            lock(inbox)
            {
                frame.Clear();
                header = length = 0;
            }
        }

        /// <summary>A byte of the host's stream: two of a write's length, then the write, which
        /// goes onto the line at its pace once all of it has come. Never touches Renode's timer
        /// or bus from the socket thread (avoids AB-BA deadlock against ClockSource).</summary>
        public void Receive(byte value)
        {
            lock(inbox)
            {
                if(header < 2)
                {
                    length = (length << 8) | value;
                    header++;
                    header = (header == 2 && length == 0) ? 0 : header;
                    return;
                }
                frame.Add(value);
                if(frame.Count < length)
                {
                    return;
                }
                for(var k = 0; k < frame.Count; k++)
                {
                    inbox.Enqueue(new Pending { Value = frame[k], Starts = k == 0 });
                }
                frame.Clear();
                header = length = 0;
            }
        }

        /// <summary>A byte on a half-duplex line the other way: the far end's reply.</summary>
        public void Heard()
        {
            lastHeard = Now();
        }

        private void PullInbox()
        {
            lock(inbox)
            {
                while(inbox.Count > 0)
                {
                    queue.Enqueue(inbox.Dequeue());
                }
            }
        }

        private void Drain(TimeInterval now)
        {
            PullInbox();
            if(queue.Count > 0 && !timer.Enabled)
            {
                timer.Frequency = Rate();
                timer.Limit = BitsPerCharacter + Owed(queue.Peek().Starts);
                timer.Value = timer.Limit;
                timer.Enabled = true;
            }
        }

        private void Deliver()
        {
            PullInbox();
            if(queue.Count == 0)
            {
                timer.Enabled = false;
                return;
            }
            var value = queue.Dequeue().Value;
            lastSent = Now();
            if(queue.Count == 0)
            {
                timer.Enabled = false;
            }
            else
            {
                // The limit, and the count the timer reloaded from the last one's before
                // this ran.
                timer.Limit = BitsPerCharacter + Owed(queue.Peek().Starts);
                timer.Value = timer.Limit;
            }
            deliver(value);
        }

        /// <summary>Bit times a frame's first character waits past its own: what is left of
        /// t3.5 and Act since the line last carried a byte, either way.</summary>
        private ulong Owed(bool starts)
        {
            if(!starts)
            {
                return 0;
            }
            var quiet = Now() - Math.Max(lastHeard, lastSent);
            return (ulong)(Math.Max(0.0, Turnaround + Act - quiet) * Rate());
        }

        private uint Rate()
        {
            var rate = baud();
            return rate != 0 ? rate : FallbackBaud;
        }

        /// <summary>RTU's t3.5, s: 3.5 characters, and 1.75 ms above 19 200 baud.</summary>
        public double Turnaround => Rate() > 19200 ? 0.00175 : 3.5 * BitsPerCharacter / Rate();

        private double Now()
        {
            return machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
        }

        private readonly IMachine machine;
        private readonly Func<uint> baud;
        private readonly Action<byte> deliver;
        private readonly LimitTimer timer;
        private readonly Queue<Pending> inbox = new Queue<Pending>();
        private readonly Queue<Pending> queue = new Queue<Pending>();
        private readonly List<byte> frame = new List<byte>();
        private int header;
        private int length;
        private double lastHeard = double.MinValue / 2;
        private double lastSent = double.MinValue / 2;

        /// <summary>What a node is given past t3.5 to act on a frame, s: the boot master's
        /// CHUNK_S of 2 ms less t3.5.</summary>
        private const double Act = 0.00025;

        private struct Pending
        {
            public byte Value;
            public bool Starts;
        }

        // 8N1: a start bit, eight data bits, a stop bit.
        private const ulong BitsPerCharacter = 10;
        private const uint FallbackBaud = 115200;
    }

    /// <summary>The console's wire: the terminal's writes onto the UART as a host's on an RTU
    /// line.</summary>
    public class UART_Line : IUART, IGPIOReceiver
    {
        public UART_Line(IMachine machine, IUART uart)
        {
            this.machine = machine;
            this.uart = uart;
            var rates = new UART_RateCache(machine, uart);
            line = new HostLine(machine, this, () =>
            {
                var rate = rates.Rate;
                return rate > 0 ? (uint)Math.Round(rate) : uart.BaudRate;
            }, uart.WriteChar);
            socket = new HostSocket(WriteChar, line.ResetParser);
            machine.LocalTimeSource.SyncHook += FlushTx;
            // Full duplex: buffer the UART's reply on virtual time and hand the frame over whole
            // once the line has been quiet t3.5, so host scheduler stalls under load never split a
            // reply mid-frame.
            uart.CharReceived += value =>
            {
                lock(txFrame)
                {
                    txFrame.Add(value);
                    txAt = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds;
                }
                CharReceived?.Invoke(value);
            };
        }

        public void Listen(int port)
        {
            socket.Listen(port);
        }

        public void Reset()
        {
            line.Reset();
            lock(txFrame)
            {
                txFrame.Clear();
            }
            socket.Reset();
        }

        private void FlushTx(TimeInterval now)
        {
            byte[] whole;
            lock(txFrame)
            {
                if(txFrame.Count == 0 || now.TotalSeconds - txAt < line.Turnaround)
                {
                    return;
                }
                whole = txFrame.ToArray();
                txFrame.Clear();
            }
            socket.Send(whole);
        }

        public void OnGPIO(int number, bool value)
        {
        }

        /// <summary>A byte of the terminal's framed stream.</summary>
        public void WriteChar(byte value)
        {
            line.Receive(value);
        }

        [field: Transient]
        public event Action<byte> CharReceived;

        public uint BaudRate => uart.BaudRate;

        public Bits StopBits => uart.StopBits;

        public Parity ParityBit => uart.ParityBit;

        private readonly IMachine machine;
        private readonly IUART uart;
        private readonly HostLine line;
        private readonly HostSocket socket;
        private readonly List<byte> txFrame = new List<byte>();
        private double txAt;
    }
}
