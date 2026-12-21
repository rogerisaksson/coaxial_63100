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

    public static class WorldNative
    {
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldReset(int motors);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldBody(ref WorldBodyRow body);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldLoad(int i, ref WorldLoadRow load);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void PlantAttach(int i, ref WorldMotorRow motor);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void PlantStep(int i, float d0, float d1, float d2, int driven, float ts,
                                       [Out] float[] got);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void PlantState(int i, [Out] float[] got);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldState([Out] float[] got);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void HeatReset(int i, float ambient);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void HeatStep(int i, float dt, float[] load, [Out] float[] seen);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void HeatRoom(int i, float ambient, float air, float capacity);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldDrag(int i, float kDrag, float torque);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void WorldModel(int i, float j, float b, float load);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void PlantReset(int i);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
        public delegate void HeatApplication(int i, int app);

        public static IntPtr Handle { get; private set; }
        public static WorldReset Reset;
        public static WorldBody Body;
        public static WorldLoad Load;
        public static PlantAttach Attach;
        public static PlantStep Step;
        public static PlantState State;
        public static WorldState World;
        public static HeatReset HeatResetFn;
        public static HeatStep HeatStepFn;
        public static HeatRoom HeatRoomFn;
        public static HeatApplication HeatApp;
        public static WorldDrag Drag;
        public static WorldModel Model;
        public static PlantReset PlantResetFn;

        public static void Open(string path)
        {
            if(Handle != IntPtr.Zero)
            {
                return;
            }
            Handle = NativeLibrary.Load(path);
            WorldRows.Held(Handle);
            Reset = Export<WorldReset>("emu_world_reset");
            Body = Export<WorldBody>("emu_world_body");
            Load = Export<WorldLoad>("emu_world_load");
            Attach = Export<PlantAttach>("emu_plant_attach");
            Step = Export<PlantStep>("emu_plant_step");
            State = Export<PlantState>("emu_plant_state");
            World = Export<WorldState>("emu_world_state");
            HeatResetFn = Export<HeatReset>("emu_heat_reset");
            HeatStepFn = Export<HeatStep>("emu_heat_step");
            HeatRoomFn = Export<HeatRoom>("emu_heat_room");
            HeatApp = Export<HeatApplication>("emu_heat_application");
            Drag = Export<WorldDrag>("emu_world_drag");
            Model = Export<WorldModel>("emu_world_model");
            PlantResetFn = Export<PlantReset>("emu_plant_reset");
        }

        private static T Export<T>(string name) where T : Delegate
        {
            return Marshal.GetDelegateForFunctionPointer<T>(NativeLibrary.GetExport(Handle, name));
        }
    }
}
