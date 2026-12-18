using System.Reflection;
using HarmonyLib;
using KSA;

namespace CustomFC;

[HarmonyPatch]
internal static class NavBallControl {
    internal static bool ManualOnly { get; set; }

    // The navball buttons call SetNavBallFrame directly, outside these automatic changes.
    private static IEnumerable<MethodBase> TargetMethods() {
        yield return AccessTools.Method(typeof(Vehicle), nameof(Vehicle.SetEnum));
        yield return AccessTools.Method(typeof(Vehicle), "UpdateVehicleRegion");
    }

    private static void Prefix(Vehicle __instance, out VehicleReferenceFrame? __state) {
        __state = ManualOnly ? __instance.NavBallData.Frame : null;
    }

    private static void Postfix(Vehicle __instance, VehicleReferenceFrame? __state) {
        if(__state is { } frame && __instance.NavBallData.Frame != frame) {
            __instance.SetNavBallFrame(frame);
        }
    }
}
