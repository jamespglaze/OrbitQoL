using KSP.Localization;
using KSP.UI.Screens.Mapview.MapContextMenuOptions;
using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace OrbitQoL
{
    public class AddIntegratedManeuver : MapContextMenuOption
    {
        private PatchedConicRenderer pcr;
        private double UT;

        public AddIntegratedManeuver(PatchedConicRenderer pcr, double UT) : base("Add Integrated Maneuver")
        {
            this.pcr = pcr;
            this.UT = UT;
        }

        protected override void OnSelect()
        {
            if (InputLockManager.IsUnlocked(ControlTypes.MANNODE_ADDEDIT))
                IntegratedManeuverNode.AddIntegratedManeuverNode(this.pcr, this.UT);
            else
                ScreenMessages.PostScreenMessage(Localizer.Format("#autoLOC_465476"), 3f, ScreenMessageStyle.UPPER_CENTER);
        }
    }
}
