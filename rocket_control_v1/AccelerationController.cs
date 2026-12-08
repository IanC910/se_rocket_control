using System;
using VRageMath;

namespace IngameScript
{
    class AccelerationController
    {
        const double MAX_SPEED = 100;

        public double gainVel;
        public double gainAcc;
        public double gainJerk;
        public double velControlPower;

        public double maxAcceleration;

        public Vector3D accelControl = new Vector3D(0, 0, 0);

        public AccelerationController(
            double gainVel,
            double gainAcc,
            double gainJerk,
            double velControlPower,
            double maxAcceleration
        ) {
            this.gainVel = gainVel;
            this.gainAcc = gainAcc;
            this.gainJerk = gainJerk;
            this.velControlPower = velControlPower;
            this.maxAcceleration = maxAcceleration;
        }

        public Vector3D CalcRefAccel(Vector3D positionRef, Vector3D position, Vector3D velocity, Vector3D acceleration, double timeStepS)
        {
            Vector3D deltaPos = positionRef - position;

            Vector3D velocityRefDirection = NormalizeOrZero(deltaPos);
            double velocityRefMagUncapped = gainVel * Math.Pow(deltaPos.Length(), velControlPower);
            double velocityRefMag = Math.Min(velocityRefMagUncapped, MAX_SPEED);
            Vector3D velocityRef = velocityRefMag * velocityRefDirection;

            Vector3D accelRef = gainAcc * (velocityRef - velocity);
            Vector3D jerkRef = gainJerk * (accelRef - acceleration);

            accelControl += jerkRef * timeStepS;
            accelControl = CapMagnitude(accelControl, maxAcceleration);

            return accelControl;
        }

        public static Vector3D NormalizeOrZero(Vector3D vector)
        {
            double length = vector.Length();
            return length == 0 ? Vector3D.Zero : vector / length;
        }

        static Vector3D CapMagnitude(Vector3D vector, double maxMagnitude)
        {
            if (maxMagnitude <= 0)
            {
                return Vector3D.Zero;
            }

            double magnitude = vector.Length();
            if (magnitude > maxMagnitude)
            {
                return (maxMagnitude / magnitude) * vector;
            }

            return vector;
        }
    }
}
