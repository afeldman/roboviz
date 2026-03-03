package robot

import (
	"github.com/afeldman/screw-theory/kinematics"
)

// GetR30iBJointLimits returns the mechanical joint limits for the FANUC R-30iB robot.
// These are the official specifications from FANUC documentation.
//
// The FANUC R-30iB is a 6-axis vertical articulated robot with:
//   - Weight capacity: 30 kg
//   - Reach: 1700 mm
//   - Repeatability: ±0.03 mm
//
// Joint limits (degrees):
//   - J1 (Waist/Base): ±180°
//   - J2 (Shoulder): -125° to +125°
//   - J3 (Elbow): -180° to +65°
//   - J4 (Wrist Pitch): ±180°
//   - J5 (Wrist Roll): ±120°
//   - J6 (Wrist Yaw): ±360°
func GetR30iBJointLimits() kinematics.JointLimits {
	return kinematics.JointLimits{
		J1Min: -180, J1Max: 180,
		J2Min: -125, J2Max: 125,
		J3Min: -180, J3Max: 65,
		J4Min: -180, J4Max: 180,
		J5Min: -120, J5Max: 120,
		J6Min: -360, J6Max: 360,
	}
}

// NewR30iBRobot: Create FANUC R-30iB robot with screw theory kinematics
// This is Fanuc-specific and should only be used in RoboViz
func NewR30iBRobot() *kinematics.Robot {
	twists := []kinematics.Twist{
		{Omega: [3]float64{0, 0, 1}, V: [3]float64{0, 0, 0}},
		{Omega: [3]float64{0, 1, 0}, V: [3]float64{0, 0, 330}},
		{Omega: [3]float64{0, 1, 0}, V: [3]float64{600, 0, 330}},
		{Omega: [3]float64{0, 1, 0}, V: [3]float64{1075, 0, 330}},
		{Omega: [3]float64{0, 0, 1}, V: [3]float64{1075, 0, 800}},
		{Omega: [3]float64{0, 1, 0}, V: [3]float64{1075, 0, 800}},
	}

	M := kinematics.DualQuaternion{
		Real: kinematics.Quaternion{W: 1},
		Dual: kinematics.Quaternion{
			W: 0,
			X: 1075.0 / 2.0,
			Z: 900.0 / 2.0,
		},
	}

	return &kinematics.Robot{
		Name:        "FANUC R-30iB",
		Twists:      twists,
		M:           M,
		NumJoints:   6,
		LinkLengths: []float64{330, 600, 475, 470, 0, 100},
	}
}
