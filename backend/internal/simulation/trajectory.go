package simulation

import (
	"fmt"
	"math"

	"github.com/afeldman/screw-theory/kinematics"
)

// Trajectory: Path planning utilities
type Trajectory struct {
	startAngles       [6]float64
	endAngles         [6]float64
	numPoints         int
	interpolationType string
}

// NewTrajectory: Create trajectory generator
func NewTrajectory(start, end [6]float64, numPoints int, interpType string) *Trajectory {
	return &Trajectory{
		startAngles:       start,
		endAngles:         end,
		numPoints:         numPoints,
		interpolationType: interpType,
	}
}

// GenerateLinear: Linear interpolation in joint space
func (t *Trajectory) GenerateLinear() [][6]float64 {
	points := make([][6]float64, t.numPoints)

	for i := 0; i < t.numPoints; i++ {
		s := float64(i) / float64(t.numPoints-1) // Parameter from 0 to 1

		for j := 0; j < 6; j++ {
			// Linear interpolation
			points[i][j] = t.startAngles[j] + s*(t.endAngles[j]-t.startAngles[j])
		}
	}

	return points
}

// GenerateSpline: Cubic spline interpolation (smoother motion)
func (t *Trajectory) GenerateSpline() [][6]float64 {
	points := make([][6]float64, t.numPoints)

	for i := 0; i < t.numPoints; i++ {
		s := float64(i) / float64(t.numPoints-1) // Parameter from 0 to 1

		// Cubic hermite spline: s³(10 - 15s + 6s²)
		smoothStep := s * s * (3 - 2*s)

		for j := 0; j < 6; j++ {
			points[i][j] = t.startAngles[j] + smoothStep*(t.endAngles[j]-t.startAngles[j])
		}
	}

	return points
}

// GenerateTrajectory: Generate trajectory with specified interpolation
func (t *Trajectory) GenerateTrajectory() ([][6]float64, error) {
	switch t.interpolationType {
	case "linear":
		return t.GenerateLinear(), nil
	case "spline":
		return t.GenerateSpline(), nil
	case "joint":
		// Joint-space trajectory (exponential blending)
		return t.GenerateJoint(), nil
	default:
		return nil, fmt.Errorf("unknown interpolation type: %s", t.interpolationType)
	}
}

// GenerateJoint: Joint space trajectory with exponential blending
func (t *Trajectory) GenerateJoint() [][6]float64 {
	points := make([][6]float64, t.numPoints)
	tau := 0.3 // Time constant for blending

	for i := 0; i < t.numPoints; i++ {
		s := float64(i) / float64(t.numPoints-1)

		// Exponential blending: avoids abrupt starts/stops
		blended := 1 - math.Exp(-3*s*tau)/tau

		for j := 0; j < 6; j++ {
			points[i][j] = t.startAngles[j] + blended*(t.endAngles[j]-t.startAngles[j])
		}
	}

	return points
}

// CartesianTrajectory: Generate trajectory in Cartesian space (pose interpolation)
type CartesianTrajectory struct {
	startPose  *kinematics.XYZWPR
	endPose    *kinematics.XYZWPR
	numPoints  int
	robot      *kinematics.Robot
	seedAngles [6]float64
}

// NewCartesianTrajectory: Create a Cartesian trajectory planner
func NewCartesianTrajectory(start, end *kinematics.XYZWPR, numPoints int, robot *kinematics.Robot, seed [6]float64) *CartesianTrajectory {
	return &CartesianTrajectory{
		startPose:  start,
		endPose:    end,
		numPoints:  numPoints,
		robot:      robot,
		seedAngles: seed,
	}
}

// GenerateLinear: Linear interpolation in Cartesian space
func (ct *CartesianTrajectory) GenerateLinear() ([][6]float64, error) {
	trajectory := make([][6]float64, ct.numPoints)
	var currentSeed [6]float64
	copy(currentSeed[:], ct.seedAngles[:])

	for i := 0; i < ct.numPoints; i++ {
		s := float64(i) / float64(ct.numPoints-1)

		// Interpolate Cartesian pose
		interpPose := kinematics.XYZWPR{
			X: ct.startPose.X + s*(ct.endPose.X-ct.startPose.X),
			Y: ct.startPose.Y + s*(ct.endPose.Y-ct.startPose.Y),
			Z: ct.startPose.Z + s*(ct.endPose.Z-ct.startPose.Z),
			W: ct.startPose.W + s*(ct.endPose.W-ct.startPose.W),
			P: ct.startPose.P + s*(ct.endPose.P-ct.startPose.P),
			R: ct.startPose.R + s*(ct.endPose.R-ct.startPose.R),
		}

		// Solve IK for this pose using previous solution as seed
		angles, err := ct.robot.InverseKinematics(&interpPose, currentSeed)
		if err != nil {
			return nil, fmt.Errorf("IK failed at trajectory point %d: %v", i, err)
		}

		trajectory[i] = angles
		currentSeed = angles
	}

	return trajectory, nil
}

// InterpolateAngles: Simple time-based interpolation between two angle sets
func InterpolateAngles(start, end [6]float64, t float64) [6]float64 {
	// t should be between 0 and 1
	if t < 0 {
		t = 0
	} else if t > 1 {
		t = 1
	}

	var result [6]float64
	for i := 0; i < 6; i++ {
		result[i] = start[i] + t*(end[i]-start[i])
	}
	return result
}

// ComputeVelocityProfile: Compute velocity along trajectory
type VelocityProfile struct {
	Profile kinematics.MotionProfile
}

// ComputeTrajectoryTime: Estimate time to execute trajectory
func (vp *VelocityProfile) ComputeTrajectoryTime(trajectory [][6]float64) float64 {
	if len(trajectory) < 2 {
		return 0
	}

	totalTime := 0.0

	for i := 0; i < len(trajectory)-1; i++ {
		// Compute max joint displacement
		maxDelta := 0.0
		for j := 0; j < 6; j++ {
			delta := math.Abs(trajectory[i+1][j] - trajectory[i][j])
			if delta > maxDelta {
				maxDelta = delta
			}
		}

		// Time = distance / velocity
		// Distance in joint space (degrees), velocity as degrees/s
		velocityDegPerSec := vp.Profile.MaxVelocity / 60 // Assuming MaxVelocity in degrees/min
		segmentTime := maxDelta / velocityDegPerSec

		totalTime += segmentTime
	}

	return totalTime
}
