using HarmonyLib;
using System.Reflection;
using UnityEngine;

namespace OrbitQoL
{
    [KSPAddon(KSPAddon.Startup.Instantly, true)]
    public class OrbitQoLHarmonyPatchLoader : MonoBehaviour
    {
        public void Awake()
        {
            Assembly assembly = Assembly.GetExecutingAssembly();
            Harmony harmony = new Harmony("OrbitQoL");
            harmony.PatchAll(assembly);
        }
    }
}
