using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using UnityEngine;

namespace OrbitQoL
{
    internal class DormandPrince
    {
        // Butcher Tableau for Dormand-Prince 5(4)

        // c array is padded with 0.0 to make indexing easier (1-based)
        private static readonly double[] c = { 0.0, 0.0, 1.0 / 5.0, 3.0 / 10.0, 4.0 / 5.0, 8.0 / 9.0, 1.0, 1.0 };

        private static readonly double[] a2Coefficients = { 1.0 / 5.0 };

        private static readonly double[] a3Coefficients = { 3.0 / 40.0, 9.0 / 40.0 };

        private static readonly double[] a4Coefficients = { 44.0 / 45.0, -56.0 / 15.0, 32.0 / 9.0 } ;

        private static readonly double[] a5Coefficients = { 19372.0 / 6561.0, -25360.0 / 2187.0, 64448.0 / 6561.0, -212.0 / 729.0 };

        private static readonly double[] a6Coefficients = { 9017.0 / 3168.0, -355.0 / 33.0, 46732.0 / 5247.0, 49.0 / 176.0, -5103.0 / 18656.0 };

        // 5th-order solution weights (also used for FSAL 7th stage)
        private static readonly double[] bCoefficients = { 35.0 / 384.0, 0.0, 500.0 / 1113.0, 125.0 / 192.0, -2187.0 / 6784.0, 11.0 / 84.0 };
        
        // Error weights: difference between 5th-order (b) and 4th-order (b*) weights
        private static readonly double[] errorCoefficients = { 35.0 / 384.0 - 5179.0 / 57600.0, 0.0, 500.0 / 1113.0 - 7571.0 / 16695.0, 125.0 / 192.0 - 393.0 / 640.0, -2187.0 / 6784.0 - (-92097.0 / 339200.0), 11.0 / 84.0 - 187.0 / 2100.0, -1.0 / 40.0 };

        public static (double currentTime,double[] finalState, List<double[]> allStates) Integrate(
            Func<double, double[], double[]> f,
            double initialTime,
            double[] initialState,
            double endTime,
            double rtol,
            double[] atol,
            double defaultStep = 0.0,
            Func<double[], bool> constraints = null)
        {
            double currentTime = initialTime;
            double[] currentState = (double[])initialState.Clone();
            List<double[]> allStates = new List<double[]>() { (double[])initialState.Clone() };
            double direction = Math.Sign(endTime - initialTime);
            if (direction == 0) return (currentTime, currentState, allStates);

            // Initial step size guess if not provided
            double timeStep = defaultStep > 0 ? defaultStep * direction : (endTime - initialTime) / 100.0;

            // Initial derivative evaluation (k1)
            double[] k1 = f(currentTime, currentState);
            bool lockStepSize = false;
            while ((direction > 0 && currentTime < endTime) || (direction < 0 && currentTime > endTime))
            {
                // Clamp step size so we don't overshoot tEnd
                if ((direction > 0 && currentTime + timeStep > endTime) || (direction < 0 && currentTime + timeStep < endTime))
                    timeStep = endTime - currentTime;

                // Stages 2 to 6
                double[] k2 = f(currentTime + c[2] * timeStep, AccumulateTerms(currentState, timeStep, a2Coefficients, new double[][] { k1 }));
                double[] k3 = f(currentTime + c[3] * timeStep, AccumulateTerms(currentState, timeStep, a3Coefficients, new double[][] { k1, k2 }));
                double[] k4 = f(currentTime + c[4] * timeStep, AccumulateTerms(currentState, timeStep, a4Coefficients, new double[][] { k1, k2, k3 }));
                double[] k5 = f(currentTime + c[5] * timeStep, AccumulateTerms(currentState, timeStep, a5Coefficients, new double[][] { k1, k2, k3, k4 }));
                double[] k6 = f(currentTime + c[6] * timeStep, AccumulateTerms(currentState, timeStep, a6Coefficients, new double[][] { k1, k2, k3, k4, k5 }));

                // 5th-order candidate solution (Local Extrapolation)
                double[] nextState = AccumulateTerms(currentState, timeStep, bCoefficients, new double[][] { k1, k2, k3, k4, k5, k6 });

                if (constraints != null && !constraints(nextState))
                {
                    if(timeStep > 1)
                    {
                        // Constraint violation: reduce step size and retry
                        timeStep *= 0.5;
                        lockStepSize = true;
                        Debug.Log($"Step rejected for violation constraint at time {currentTime} with step size {timeStep}. reducing step size by factor 2");
                        continue;
                    }
                    else
                    {
                        break;
                    }
                }

                // Stage 7 (FSAL: becomes k1 for the next accepted step)
                double[] k7 = f(currentTime + c[7] * timeStep, nextState);

                // Compute scaled RMS error norm)
                double errNorm = 0.0;
                for (int i = 0; i < currentState.Length; i++)
                {
                    double err = AccumulateTerm(0.0, timeStep, errorCoefficients, new double[][] { k1, k2,k3, k4, k5, k6, k7 }, i);
                    double scale = atol[i] + rtol * Math.Max(Math.Abs(currentState[i]), Math.Abs(nextState[i]));
                    double ratio = err / scale;
                    errNorm += ratio * ratio;
                }
                errNorm = Math.Sqrt(errNorm / (currentState.Length));

                if (errNorm <= 1.0)
                {
                    // Step accepted
                    currentTime += timeStep;
                    currentState = nextState;
                    k1 = k7; // Reuse k7 as k1 (FSAL)
                    allStates.Add((double[])currentState.Clone());
                }
                if(!lockStepSize)
                {
                    // Step acceptance & adaptive step size update (safety factor 0.9, order 5 -> exponent 0.2)
                    double factor = errNorm == 0.0 ? 5.0 : 0.9 * Math.Pow(errNorm, -0.2);
                    factor = Math.Max(0.2, Math.Min(5.0, factor));
                    timeStep *= factor;
                }
                else
                    lockStepSize = false;
            }
            return (currentTime, currentState, allStates);
        }

        // Vector helper: y + h * sum(a_i * k_i)
        //private static double[] AccumulateTerms(double[] inState, double timeStep, double[] aTerms, double[][] kTerms)
        //{
        //    double[] outState = (double[])inState.Clone();
        //    for (int t = 0; t < aTerms.Length; t++)
        //    {
        //        double a = aTerms[t];
        //        double[] k = kTerms[t];
        //        for (int i = 0; i < outState.Length; i++)
        //            outState[i] += timeStep * a * k[i];
        //    }
        //    return outState;
        //}

        private static double[] AccumulateTerms(double[] inTerms, double timeStep, double[] aTerms, double[][] kTerms)
        {
            double[] outTerms = (double[])inTerms.Clone();
            for (int i = 0; i < outTerms.Length; i++)
            {
                outTerms[i] = AccumulateTerm(inTerms[i], timeStep, aTerms, kTerms, i);
            }
            return outTerms;
        }

        private static double AccumulateTerm(double term, double timeStep, double[] aTerms, double[][] kTerms, int i)
        {
            for (int t = 0; t < aTerms.Length; t++)
                term += timeStep * aTerms[t] * kTerms[t][i];
            return term;
        }

        //private static double[] Add(double[] y, double h, params object[] terms)
        //{
        //    double[] res = (double[])y.Clone();
        //    for (int t = 0; t < terms.Length; t += 2)
        //    {
        //        double a = (double)terms[t];
        //        double[] k = (double[])terms[t + 1];
        //        for (int i = 0; i < res.Length; i++)
        //            res[i] += h * a * k[i];
        //    }
        //    return res;
        //}
    }
}
