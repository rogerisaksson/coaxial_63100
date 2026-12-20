// Coaxial63100_Rows.cs - What the plant lays in the world library: world.h's world_body_t, world_load_t and
// world_pmsm_t, field for field, handed by reference and pinned as they lie. Their sizes are held to the library's as
// it loads (emu_mirror_bytes).

using System;
using System.Runtime.InteropServices;

namespace Antmicro.Renode.Peripherals.Analog
{
    /// <summary>world_body_t: what the loads carry together.</summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct WorldBodyRow
    {
        public byte Kind;
        public float Mass, Gravity, Slope, Crr, Cda, Rho, Rider, Period, Duty;
    }

    /// <summary>world_load_t: what a motor's shaft turns, its torque laid live later.</summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct WorldLoadRow
    {
        public byte Kind;
        public float Gear, Inertia, Mass, Arm, Damping, KDrag, KThrust, Radius, Angle, Torque;
    }

    /// <summary>world_pmsm_t: a motor in drive_model's terms and the link it runs from.</summary>
    [StructLayout(LayoutKind.Sequential)]
    public struct WorldMotorRow
    {
        public float R, Ld, Lq, Lambda, PolePairs, J, B, Vdc, Noise;
    }

    public static class WorldRows
    {
        /// <summary>The rows' sizes held to the world library's, `library` its handle.</summary>
        public static void Held(IntPtr library)
        {
            var bytes = Marshal.GetDelegateForFunctionPointer<MirrorBytes>(
                NativeLibrary.GetExport(library, "emu_mirror_bytes"));
            var rows = new[] { Marshal.SizeOf<WorldBodyRow>(), Marshal.SizeOf<WorldLoadRow>(),
                               Marshal.SizeOf<WorldMotorRow>() };
            for(var which = 0U; which < rows.Length; which++)
            {
                if(bytes(which) != rows[which])
                {
                    throw new InvalidOperationException(
                        $"the plant's row {which} is {rows[which]} bytes, world.h's {bytes(which)}");
                }
            }
        }

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        private delegate uint MirrorBytes(uint which);
    }
}
