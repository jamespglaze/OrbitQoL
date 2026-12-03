using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Text;
using System.Threading.Tasks;
using UnityEngine.UIElements;
using UnityEngine;

namespace OrbitQoL
{
    public class IntegratedManeuverNode : ManeuverNode
    {
        public static ManeuverNode AddIntegratedManeuverNode(PatchedConicRenderer pcr, double UT)
        {
            IntegratedManeuverNode integratedManeuverNode = new IntegratedManeuverNode
            {
                solver = pcr.solver,
                DeltaV = Vector3d.zero,
                UT = UT
            };
            pcr.solver.maneuverNodes.Add(integratedManeuverNode);
            pcr.solver.UpdateFlightPlan();
            GameEvents.onManeuverAdded.Fire(pcr.solver.obtDriver.vessel, pcr.solver);
            return integratedManeuverNode;
        }

        public double[] IntegrateManeuver(out double totalBurnTime)
        {
            totalBurnTime = 0.0;
            patch.GetOrbitalStateVectorsAtUT(UT, out Orbit.State state);

            // A curse on Unity for using a left handed coordinate system
            double[] currentState = { state.pos.x, state.pos.z, state.pos.y, state.vel.x, state.vel.z, state.vel.y };

            VesselDeltaV vesselDeltaV = FlightGlobals.ActiveVessel.VesselDeltaV;
            double totalDeltaV = FlightGlobals.ActiveVessel.VesselDeltaV.TotalDeltaVActual;
            double tripDeltaV = 0;
            foreach (ManeuverNode node in solver.maneuverNodes)
            {
                if (node.UT < UT)
                {
                    tripDeltaV += node.DeltaV.magnitude;
                }
            }
            double availableDeltaV = totalDeltaV - tripDeltaV;
            DeltaV = DeltaV.normalized * Math.Min(DeltaV.magnitude, availableDeltaV);
            double remainingTripDeltaV = tripDeltaV;
            double remainingBurnDeltaV = DeltaV.magnitude;

            foreach (DeltaVStageInfo deltaVStageInfo in vesselDeltaV.OperatingStageInfo)
            {
                double isp = VectoredIspActual(deltaVStageInfo);
                double thrust = deltaVStageInfo.vectoredThrustActual;
                double startMass = deltaVStageInfo.startMass;
                double stageDeltaV = deltaVStageInfo.deltaVActual;
                if (stageDeltaV <= 0)
                    continue;
                if (remainingTripDeltaV > 0)
                {
                    if (remainingTripDeltaV > stageDeltaV)
                    {
                        remainingTripDeltaV -= stageDeltaV;
                        continue;
                    }
                    else
                    {
                        stageDeltaV -= remainingTripDeltaV;
                        remainingTripDeltaV = 0;
                        startMass /= MassRatioForDV(isp, stageDeltaV);
                    }
                }
                double stageBurnTime = remainingBurnDeltaV > stageDeltaV ? deltaVStageInfo.stageBurnTime : CalculateTimeRequiredDV(isp, thrust, startMass, remainingBurnDeltaV);
                (_, currentState, _) = IntegrateStageForManeuverNode(isp, thrust, startMass, stageBurnTime, currentState);
                remainingBurnDeltaV -= stageDeltaV;
                totalBurnTime += stageBurnTime;
                if (remainingBurnDeltaV <= 0)
                    break;
            }
            // A curse on Unity for using a left handed coordinate system
            return new double[] { currentState[0], currentState[2], currentState[1], currentState[3], currentState[5], currentState[4] };
        }

        internal double VectoredIspActual(DeltaVStageInfo deltaVStageInfo) => deltaVStageInfo.ispActual / Math.Min(Math.Max(deltaVStageInfo.vectoredThrustActual / deltaVStageInfo.thrustActual, 0), 1);

        internal double CalculateTimeRequiredDV(double isp, double thrust, double startMass, double deltaV) => (startMass - (startMass / MassRatioForDV(isp, deltaV))) / (thrust / PhysicsGlobals.GravitationalAcceleration / isp);

        internal double MassRatioForDV(double isp, double deltaV) => Math.Exp(deltaV / PhysicsGlobals.GravitationalAcceleration / isp);


        internal (double currentTime, double[] finalState, List<double[]> allStates) IntegrateStageForManeuverNode(double isp, double thrust, double mass, double burnTime, double[] initialState)
        {
            double rtol = 1.7e-5;
            double[] atol = new double[] { 1e-2, 1e-2, 1e-2, 1e-5, 1e-5, 1e-5 };
            Func<double, double[], double[]> stageODE = GetStageODE(isp, thrust, mass);
            Func<double[], bool> stageConstraints = GetStageConstraints();
            (double currentTime, double[] currentState, List<double[]> allStates) = DormandPrince.Integrate(stageODE, 0, initialState, burnTime, rtol, atol, 0.02, stageConstraints);
            Debug.Log($"Integration complete. Final time: {currentTime}, Final state: [{string.Join(", ", currentState)}], Total steps: {allStates.Count}");
            return (currentTime, currentState, allStates);
        }

        internal Func<double, double[], double[]> GetStageODE(double isp, double thrust, double mass)
        {
            double u = patch.referenceBody.gravParameter;
            Vector3d DeltaVNorm = Vector3d.Normalize(DeltaV);
            double massFlowRate = thrust / (isp * PhysicsGlobals.GravitationalAcceleration);

            return (time, state) =>
            {
                double x = state[0], y = state[1], z = state[2];
                double vx = state[3], vy = state[4], vz = state[5];
                double r3 = Math.Pow(x * x + y * y + z * z, 1.5);
                Vector3d positionNorm = Vector3d.Normalize(new Vector3d(state[0], state[1], state[2]));
                Vector3d velocityNorm = Vector3d.Normalize(new Vector3d(state[3], state[4], state[5]));
                Vector3d thrustVector = QuaternionD.LookRotation(velocityNorm, Vector3d.Cross(-positionNorm, velocityNorm)) * DeltaVNorm * thrust;
                double currentMass = mass - (time * massFlowRate);
                return new double[]
                {
                    vx,
                    vy,
                    vz,
                    (-x * u / r3) + thrustVector.x/currentMass,
                    (-y * u / r3) + thrustVector.y/currentMass,
                    (-z * u / r3) + thrustVector.z/currentMass
                };
            };
        }

        internal Func<double[], bool> GetStageConstraints()
        {
            double minimumRadius = patch.referenceBody.Radius;
            double maximumRadius = patch.referenceBody.sphereOfInfluence;
            return (state) =>
            {
                double x = state[0], y = state[1], z = state[2];
                double r = Math.Sqrt(x * x + y * y + z * z);
                if (r < minimumRadius || r > maximumRadius)
                {
                    Debug.Log("Constraints violated, short circuiting integration");
                    Debug.Log($"r: {r}, min: {minimumRadius}, max: {maximumRadius}");
                }
                return r >= minimumRadius && r <= maximumRadius;
            };
        }
    }
}
