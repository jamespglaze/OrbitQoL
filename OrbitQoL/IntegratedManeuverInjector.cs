using CommNet.Network;
using HarmonyLib;
using KSP;
using KSP.UI.Screens.Mapview;
using KSP.UI.Screens.Mapview.MapContextMenuOptions;
using OrbitQoL;
using Smooth.Algebraics;
using System;
using System.CodeDom;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Reflection.Emit;
using System.Runtime.CompilerServices;
using UnityEngine;

namespace IntegratedManeuverInjector
{
    [HarmonyPatch]
    public static class SetMenuModeOverride
    {
        public static MethodBase TargetMethod()
        {
            return AccessTools.Method(typeof(OrbitTargeter), "SetMenuMode", new Type[] { AccessTools.Inner(typeof(OrbitTargeter), "MenuDrawMode"), typeof(OrbitDriver) });
        }
        private static void Postfix(OrbitTargeter __instance, ref object m, ref MapContextMenu ___ContextMenu, ref PatchedConicRenderer ___pcr, ref PatchedConics.PatchCastHit ___menuCastHit)
        {
            object menuDrawModePatch = Enum.Parse(AccessTools.Inner(typeof(OrbitTargeter), "MenuDrawMode"), "PATCH");
            Debug.Log(menuDrawModePatch);
            Debug.Log(m.ToString());
            if (m.ToString() == "PATCH")
            {
                Debug.Log("Adding Discretized Maneuver Node option to context menu");
                ref PopupDialog dialog = ref AccessTools.FieldRefAccess<MapContextMenu, PopupDialog>("dialog")(___ContextMenu);
                Stack<Transform> layouts = new Stack<Transform>();
                layouts.Push(dialog.popupWindow.transform);
                AddIntegratedManeuver integratedManeuver = new AddIntegratedManeuver(___pcr, ___menuCastHit.UTatTA);
                integratedManeuver.Create(ref layouts, MapView.OrbitIconsTextSkinDef);
                dialog.dialogToDisplay.Options = dialog.dialogToDisplay.Options.Append((MapContextMenuOption)integratedManeuver).ToArray();
            }
        }
    }

    [HarmonyPatch(typeof(PatchedConicSolver), "CheckNextManeuver")]
    public static class PatchedConicSolverCheckNextManeuverOverride
    {
        private delegate void ProcessDelegate(PatchedConicSolver instance, int nodeIdx, Orbit nodePatch, int patchesAhead);

        private static readonly ProcessDelegate CheckNextManeuver =
            AccessTools.MethodDelegate<ProcessDelegate>(
                AccessTools.Method(typeof(PatchedConicSolver), "CheckNextManeuver")
            );

        private static bool Prefix(PatchedConicSolver __instance, ref int ___patchLimit, ref PatchedConics.SolverParameters ___parameters, ref int nodeIdx, ref Orbit nodePatch, ref int patchesAhead)
        {
            if (nodeIdx >=0 && nodeIdx < __instance.maneuverNodes.Count && __instance.maneuverNodes[nodeIdx] is IntegratedManeuverNode integratedManeuverNode)
            {
                __instance.flightPlan.Add(nodePatch);
                double universalTime = Planetarium.GetUniversalTime();
                Orbit orbit = new Orbit();
                bool flag = false;
                if (nodeIdx != 0)
                    flag = PatchedConics.CalculatePatch(nodePatch, orbit, nodePatch.epoch, ___parameters, __instance.targetBody);
                if (nodeIdx < __instance.maneuverNodes.Count)
                {
                    if (integratedManeuverNode.UT < universalTime && integratedManeuverNode.UT <= nodePatch.StartUT || integratedManeuverNode.UT > nodePatch.StartUT && integratedManeuverNode.UT < nodePatch.EndUT || nodePatch.patchEndTransition == Orbit.PatchTransitionType.FINAL)
                    {
                        integratedManeuverNode.patch = nodePatch;
                        //Orbit.State state;
                        //nodePatch.GetOrbitalStateVectorsAtUT(integratedManeuverNode.UT, out state);
                        //Vector3d xzy1 = state.pos.xzy;
                        //Vector3d xzy2 = state.vel.xzy;
                        //Vector3d vector3d = QuaternionD.LookRotation(xzy2, Vector3d.Cross(-xzy1, xzy2)) * integratedManeuverNode.DeltaV;
                        integratedManeuverNode.patch = nodePatch;
                        integratedManeuverNode.nextPatch = orbit;
                        orbit.previousPatch = nodePatch;
                        double[] finalState = integratedManeuverNode.IntegrateManeuver(out double burnTime);
                        Vector3d finalPosition = new Vector3d(finalState[0], finalState[1], finalState[2]);
                        Vector3d finalVelocity = new Vector3d(finalState[3], finalState[4], finalState[5]);
                        //orbit.UpdateFromFixedVectors(xzy1.xzy, xzy2.xzy + vector3d.xzy, nodePatch.referenceBody, integratedManeuverNode.UT + burnTime);
                        orbit.UpdateFromFixedVectors(finalPosition, finalVelocity, nodePatch.referenceBody, integratedManeuverNode.UT + burnTime);
                        orbit.patchStartTransition = Orbit.PatchTransitionType.MANEUVER;
                        orbit.StartUT = integratedManeuverNode.UT + burnTime;
                        orbit.EndUT = orbit.eccentricity < 1.0 ? integratedManeuverNode.UT + burnTime + orbit.period : orbit.period;
                        orbit.DrawOrbit();
                        if (nodeIdx != 0)
                        {
                            nodePatch.patchEndTransition = Orbit.PatchTransitionType.MANEUVER;
                            nodePatch.EndUT = integratedManeuverNode.UT;
                            nodePatch.activePatch = true;
                        }
                        CheckNextManeuver(__instance, nodeIdx + 1, orbit, 1);
                        return false;
                    }
                }
                if (!flag || patchesAhead >= ___patchLimit && nodeIdx >= __instance.maneuverNodes.Count)
                    return false;
                CheckNextManeuver(__instance, nodeIdx, orbit, patchesAhead + 1);
                return false;
            }
            return true;
        }
    }

    [HarmonyPatch(typeof(PatchedConicSolver), "Load")]
    public static class PatchedConicSolverLoadOverride
    {
        private static bool Prefix(PatchedConicSolver __instance, ref List<ManeuverNode> ___flightPlanLoadList, ref ConfigNode node)
        {
            ConfigNode[] standardNodes = node.GetNodes("MANEUVER");
            foreach (ConfigNode standardNode in standardNodes)
            {
                ManeuverNode maneuverNode = new ManeuverNode();
                maneuverNode.Load(standardNode);
                maneuverNode.solver = __instance;
                ___flightPlanLoadList.Add(maneuverNode);
            }
            ConfigNode[] integratedNodes = node.GetNodes("INTEGRATEDMANEUVER");
            foreach (ConfigNode integratedNode in integratedNodes)
            {
                IntegratedManeuverNode integratedManeuverNode = new IntegratedManeuverNode();
                integratedManeuverNode.Load(integratedNode);
                integratedManeuverNode.solver = __instance;
                ___flightPlanLoadList.Add(integratedManeuverNode);
            }
            return false;
        }
    }

    [HarmonyPatch(typeof(PatchedConicSolver), "Save")]
    public static class PatchedConicSolverSaveOverride
    {
        private static bool Prefix(PatchedConicSolver __instance, ref ConfigNode node)
        {
            foreach (ManeuverNode maneuverNode in __instance.maneuverNodes)
            {
                if (maneuverNode is IntegratedManeuverNode integratedManeuverNode)
                {
                    integratedManeuverNode.Save(node.AddNode("INTEGRATEDMANEUVER"));
                }
                else
                {
                    maneuverNode.Save(node.AddNode("MANEUVER"));
                }
            }
            return false;
        }
    }

    [HarmonyPatch(typeof(PatchedConicRenderer), "LateUpdate")]
    public static class PatchedConicRendererLateUpdateOverride
    {
        private static void Postfix(PatchedConicRenderer __instance)
        {
            if (__instance.obtDriver.updateMode != OrbitDriver.UpdateMode.IDLE && (__instance.obtDriver.vessel != null || !__instance.obtDriver.vessel.LandedOrSplashed))
            {
                if (MapView.MapIsEnabled)
                {
                    foreach (ManeuverNode maneuverNode in __instance.solver.maneuverNodes)
                    {
                        if (maneuverNode is IntegratedManeuverNode integratedManeuverNode)
                        {
                            if (integratedManeuverNode.patch != null)
                            {
                                PatchRendering renderingForPatch = __instance.FindRenderingForPatch(integratedManeuverNode.patch);
                                Vector3 spacePointFromTa = renderingForPatch.GetScaledSpacePointFromTA(renderingForPatch.patch.TrueAnomalyAtUT(integratedManeuverNode.UT), integratedManeuverNode.UT);
                                if(integratedManeuverNode.attachedGizmo != null)
                                {
                                    integratedManeuverNode.attachedGizmo.transform.position = spacePointFromTa;
                                }
                                if(integratedManeuverNode.scaledSpaceTarget != null)
                                {
                                    integratedManeuverNode.scaledSpaceTarget.transform.position = spacePointFromTa;
                                    integratedManeuverNode.scaledSpaceTarget.uiNode.NodeUpdate();
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
