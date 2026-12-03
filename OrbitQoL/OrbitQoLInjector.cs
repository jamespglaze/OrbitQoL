using HarmonyLib;
using KSP.UI.Screens.Mapview;
using System;

namespace OrbitQoLInjector
{
    [HarmonyPatch(typeof(PatchRendering), "mnEnd_OnUpdateCaption", new Type[] { typeof(MapNode), typeof(MapNode.CaptionData) })]
    public static class mnEnd_OnUpdateCaptionOverride
    {
        private static void Postfix(PatchRendering __instance, ref MapNode n, ref MapNode.CaptionData cData)
        {
            switch (__instance.patch.patchEndTransition)
            {
                case Orbit.PatchTransitionType.ENCOUNTER:
                    double encounterUT = __instance.patch.UTsoi;
                    Orbit nextPatch = __instance.patch.nextPatch;
                    Vector3d encounterVel = nextPatch.getOrbitalVelocityAtUT(encounterUT);
                    cData.captionLine2 = "Rel-V: " + encounterVel.magnitude.ToString("0.##") + "m/s";
                    cData.captionLine3 = "Encounter Angle: " + Vector3d.Angle(nextPatch.referenceBody.orbit.getOrbitalVelocityAtUT(encounterUT), encounterVel).ToString("0.##") + "°";
                    break;
                case Orbit.PatchTransitionType.ESCAPE:
                    double escapeUT = __instance.patch.UTsoi;
                    Vector3d escapeVel = __instance.patch.getOrbitalVelocityAtUT(escapeUT);
                    cData.captionLine2 = "Exit-V: " + escapeVel.magnitude.ToString("0.##") + "m/s";
                    cData.captionLine3 = "Ejection Angle: " + Vector3d.Angle(__instance.patch.referenceBody.orbit.getOrbitalVelocityAtUT(escapeUT), escapeVel).ToString("0.##") + "°";
                    break;
                default:
                    break;
            }
        }
    }

    [HarmonyPatch(typeof(FlightGlobals), "SetVesselTarget", new Type[] { typeof(ITargetable), typeof(bool) })]
    public static class SetVesselTargetOverride
    {
        private static void Postfix(FlightGlobals __instance, ITargetable tgt, bool overrideInputLock)
        {
            FlightGlobals.ActiveVessel.patchedConicSolver.UpdateFlightPlan();
        }
    }
}
