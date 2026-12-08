using Sandbox.Game.EntityComponents;
using Sandbox.ModAPI.Ingame;
using Sandbox.ModAPI.Interfaces;
using SpaceEngineers.Game.ModAPI.Ingame;
using System;
using System.Collections;
using System.Collections.Generic;
using System.Collections.Immutable;
using System.Linq;
using System.Numerics;
using System.Runtime.InteropServices;
using System.Runtime.InteropServices.WindowsRuntime;
using System.Text;
using System.Xml;
using VRage;
using VRage.Collections;
using VRage.Game;
using VRage.Game.Components;
using VRage.Game.GUI.TextPanel;
using VRage.Game.ModAPI.Ingame;
using VRage.Game.ModAPI.Ingame.Utilities;
using VRage.Game.ObjectBuilders.Definitions;
using VRageMath;

namespace IngameScript
{
    public partial class Program : MyGridProgram
    {
        // SETTINGS ===============================================================================

        // Choose between using delta position or world position
        bool useDeltaPosition = true;

        // Desired Position Delta
        Vector3D deltaPositionCockpitFrame = new Vector3D(0, 0, 0);

        // Desired World Position
        Vector3D referencePosition = new Vector3D(0, 0, 0);

        // Name of refernce cockpit
        string COCKPIT_NAME = "Cockpit";

        // Controller Params
        double gainVel      = 0.2;
        double gainAcc      = 2;
        double gainJerk     = 12;
        double gainOmega    = 6;

        double velControlPower = 1;

        // END OF SETTTINGS ========================================================================



        public const double MAX_OMEGA = Math.PI;

        public double timeStepS = 0;

        public double maxEffectiveThrust = 0;

        public IMyCockpit       cockpit = null;
        public List<IMyThrust>  forwardThrusters = new List<IMyThrust>();
        public List<IMyGyro>    gyros = new List<IMyGyro>();

        public Vector3D[] pastVelocities;

        public static Vector3D InferAccel(Vector3D[] velocities, double timeStepS)
        {
            Vector3D inferredAcceleration = (3 * velocities[0] - 4 * velocities[1] + velocities[2]) / (2 * timeStepS);
            return inferredAcceleration;
        }

        private AccelerationController accelController;

        // Constructor
        public Program()
        {
            Runtime.UpdateFrequency = UpdateFrequency.Update1;

            // Get cockpit
            cockpit = (IMyCockpit)GridTerminalSystem.GetBlockWithName(COCKPIT_NAME);

            // Get forward thrusters
            Base6Directions.Direction thrusterDirection = Base6Directions.Direction.Forward;
            switch (cockpit.Orientation.Forward)
            {
                case Base6Directions.Direction.Forward:     thrusterDirection = Base6Directions.Direction.Backward;     break;
                case Base6Directions.Direction.Backward:    thrusterDirection = Base6Directions.Direction.Forward;      break;
                case Base6Directions.Direction.Left:        thrusterDirection = Base6Directions.Direction.Right;        break;
                case Base6Directions.Direction.Right:       thrusterDirection = Base6Directions.Direction.Left;         break;
                case Base6Directions.Direction.Up:          thrusterDirection = Base6Directions.Direction.Down;         break;
                case Base6Directions.Direction.Down:        thrusterDirection = Base6Directions.Direction.Up;           break;
                default: break;
            }
            GridTerminalSystem.GetBlocksOfType(forwardThrusters, (thruster) => thruster.Orientation.Forward == thrusterDirection);

            // Get gyros
            GridTerminalSystem.GetBlocksOfType(gyros);
            
            // Calculate max effective thrust
            foreach (IMyThrust thruster in forwardThrusters)
            {
                if(thruster.IsWorking)
                {
                    maxEffectiveThrust += thruster.MaxEffectiveThrust;
                }
            }


            if (useDeltaPosition)
            {
                Vector3D forwardShipFrame   = Vector3D.Forward;
                Vector3D leftShipFrame      = Vector3D.Left;
                Vector3D upShipFrame        = Vector3D.Up;

                Vector3D deltaPositionShipFrame =
                    deltaPositionCockpitFrame.X * forwardShipFrame +
                    deltaPositionCockpitFrame.Y * leftShipFrame +
                    deltaPositionCockpitFrame.Z * upShipFrame;

                Vector3D position = cockpit.GetPosition();
                Vector3D deltaPosition = Vector3D.TransformNormal(deltaPositionShipFrame, cockpit.WorldMatrix);
                referencePosition = position + deltaPosition;
            }

            pastVelocities = new Vector3D[3];

            double mass = cockpit.CalculateShipMass().PhysicalMass;
            accelController = new AccelerationController(gainVel, gainAcc, gainJerk, velControlPower, maxEffectiveThrust / mass);
        }

        public void ReleaseOverrides()
        {
            // Release thrusters and re-enable dampeners
            foreach (IMyThrust thruster in forwardThrusters)
            {
                thruster.ThrustOverridePercentage = 0;
            }
            cockpit.DampenersOverride = true;

            // Release gyros
            foreach (IMyGyro gyro in gyros)
            {
                gyro.GyroOverride = false;
            }
        }

        public void Save()
        {
            ReleaseOverrides();
        }

        // Main called every update period
        public void Main(string argument, UpdateType updateSource)
        {
            timeStepS = Runtime.TimeSinceLastRun.TotalSeconds;
            if (timeStepS <= 0 || double.IsNaN(timeStepS) || double.IsInfinity(timeStepS))
            {
                timeStepS = 1.0 / 60.0;
            }

            // Get initial values
            Vector3D pos0 = cockpit.GetPosition();
            Vector3D vel0 = cockpit.GetShipVelocities().LinearVelocity;
            pastVelocities[0] = vel0;
            Vector3D acc0 = InferAccel(pastVelocities, timeStepS);

            // Calculate reference acceleration
            Vector3D accelRef = accelController.CalcRefAccel(referencePosition, pos0, vel0, acc0, timeStepS);

            // Thrust Vector Controller
            double mass = cockpit.CalculateShipMass().PhysicalMass;
            Vector3D thrustRef = mass * accelRef;
            double thrustControlMag = thrustRef.Dot(cockpit.WorldMatrix.Forward);
            thrustControlMag = Math.Min(Math.Max(thrustControlMag, 0), maxEffectiveThrust);
            

            // Gyro Controller
            // Get thrust vector in ship coords
            // accelRefShipCoords = cockPit.WorldMatrix.inverse * accelRef
            Vector3D accelRefShipCoords = Vector3D.TransformNormal(accelRef, MatrixD.Transpose(cockpit.WorldMatrix));

            // Delta Theta in ship coords
            Vector3D forwardVecShipCoords = Vector3D.Forward;
            Vector3D forwardCrossAccelRefShipCoords = forwardVecShipCoords.Cross(AccelerationController.NormalizeOrZero(accelRefShipCoords));
            double deltaThetaMag = Math.Asin(forwardCrossAccelRefShipCoords.Length());
            Vector3D deltaThetaDirection = AccelerationController.NormalizeOrZero(forwardCrossAccelRefShipCoords);
            Vector3D deltaThetaShipCoords = deltaThetaMag * deltaThetaDirection;

            Vector3D omegaInShipCoordsUncapped = gainOmega * deltaThetaShipCoords;
            double omegaControlMagUncapped = gainOmega * deltaThetaMag;
            double omegaControlMag = Math.Min(omegaControlMagUncapped, MAX_OMEGA);
            Vector3D omegaControlShipCoords = omegaControlMag * deltaThetaDirection;

            // Set thruster overrides
            cockpit.DampenersOverride = false;
            float thrustOverridePercentage = (float)(thrustControlMag / maxEffectiveThrust);
            foreach (IMyThrust thruster in forwardThrusters)
            {
                thruster.ThrustOverridePercentage = thrustOverridePercentage;
            }

            // Set gyro overrides
            foreach (IMyGyro gyro in gyros)
            {
                gyro.GyroOverride = true;
                gyro.Pitch  = -(float)omegaControlShipCoords.X;
                gyro.Yaw    = -(float)omegaControlShipCoords.Y;
                gyro.Roll   = -(float)omegaControlShipCoords.Z;
            }

            // Write debug info
            IMyTextSurface middleScreen = cockpit.GetSurface(0);
            IMyTextSurface leftScreen   = cockpit.GetSurface(1);
            IMyTextSurface rightScreen  = cockpit.GetSurface(2);
            middleScreen.ContentType    = ContentType.TEXT_AND_IMAGE;
            leftScreen.ContentType      = ContentType.TEXT_AND_IMAGE;
            rightScreen.ContentType     = ContentType.TEXT_AND_IMAGE;

            leftScreen.WriteText(
                "maxEffectiveThrust: "      + maxEffectiveThrust.ToString("0.0") + "\n" +
                "thrustOverridePercent: "   + thrustOverridePercentage.ToString("0.000") + "\n" +
                "accelRef: "                + Vector3D.Round(accelRef, 2).ToString() + "\n",
                false);

            middleScreen.WriteText(
                "pos0: " + Vector3D.Round(pos0, 2).ToString() + "\n" +
                "vel0: " + Vector3D.Round(vel0, 2).ToString() + "\n" +
                "acc0: " + Vector3D.Round(acc0, 2).ToString() + "\n" +
                "posRef: " + Vector3D.Round(referencePosition, 0).ToString(),
                false);

            rightScreen.WriteText(
                "",
                false);

            // Set vars for next loop
            pastVelocities[2] = pastVelocities[1];
            pastVelocities[1] = pastVelocities[0];
        }
    }
}
