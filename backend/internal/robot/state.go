package robot

import (
	"sync"
	"time"

	"github.com/afeldman/screw-theory/kinematics"
)

// RobotState: Current state of the robot
type RobotState struct {
	JointAngles [6]float64        `json:"joint_angles"` // Degrees
	TCP         kinematics.XYZWPR `json:"tcp"`          // End effector position
	Velocity    float64           `json:"velocity"`     // mm/s
	IsMoving    bool              `json:"is_moving"`
	LastUpdated time.Time         `json:"last_updated"`
	Error       string            `json:"error,omitempty"`
}

// Manager: Manages robot state and trajectory
type Manager struct {
	mu              sync.RWMutex
	state           RobotState
	robot           *kinematics.Robot
	limits          kinematics.JointLimits
	motionProfile   kinematics.MotionProfile
	jointTrajectory [][6]float64        // Joint angles trajectory
	trajectory      []kinematics.XYZWPR // Cached trajectory
	currentIdx      int
	statusChan      chan RobotState
}

// NewManager: Create a new robot state manager
func NewManager(robot *kinematics.Robot) *Manager {
	m := &Manager{
		robot:      robot,
		limits:     robot.GetDefaultJointLimits(),
		statusChan: make(chan RobotState, 10),
		state: RobotState{
			JointAngles: [6]float64{0, 0, 0, 0, 0, 0},
			IsMoving:    false,
			LastUpdated: time.Now(),
		},
		motionProfile: kinematics.MotionProfile{
			MaxVelocity:       500,  // mm/s
			MaxAccel:          1000, // mm/s²
			TimeStep:          0.01, // 10ms
			InterpolationType: "linear",
		},
	}

	// Initialize TCP position
	m.updateTCPPosition()

	return m
}

// GetState: Get current robot state (thread-safe)
func (m *Manager) GetState() RobotState {
	m.mu.RLock()
	defer m.mu.RUnlock()
	return m.state
}

// SetJointAngles: Set joint angles and update TCP
func (m *Manager) SetJointAngles(angles [6]float64) error {
	// Check limits
	if !m.robot.CheckJointLimits(angles[:], m.limits) {
		// Log which joint exceeded limit
		m.state.Error = "Joint limit exceeded"
		m.state.LastUpdated = time.Now()

		for i, a := range angles {
			var min, max float64
			switch i {
			case 0:
				min, max = m.limits.J1Min, m.limits.J1Max
			case 1:
				min, max = m.limits.J2Min, m.limits.J2Max
			case 2:
				min, max = m.limits.J3Min, m.limits.J3Max
			case 3:
				min, max = m.limits.J4Min, m.limits.J4Max
			case 4:
				min, max = m.limits.J5Min, m.limits.J5Max
			case 5:
				min, max = m.limits.J6Min, m.limits.J6Max
			}

			if a < min || a > max {
				return ErrJointLimitExceeded
			}
		}
	}

	defer m.mu.Unlock()
	m.mu.Lock()

	m.state.JointAngles = angles
	m.state.LastUpdated = time.Now()
	m.state.Error = ""
	m.updateTCPPosition()

	return nil
}

// updateTCPPosition: Compute TCP from forward kinematics
func (m *Manager) updateTCPPosition() {
	// Convert angles to interface{} for ForwardKinematics
	angleIfaces := make([]interface{}, 6)
	for i := range m.state.JointAngles {
		angleIfaces[i] = m.state.JointAngles[i]
	}

	pose := m.robot.ForwardKinematics(angleIfaces)
	if pose == nil {
		m.state.Error = "FK failed"
		return
	}

	m.state.TCP = *pose
}

// StartMovement: Begin trajectory execution
func (m *Manager) StartMovement() {
	defer m.mu.Unlock()
	m.mu.Lock()

	m.state.IsMoving = true
	m.currentIdx = 0
	m.state.LastUpdated = time.Now()
}

// StopMovement: Stop trajectory execution
func (m *Manager) StopMovement() {
	defer m.mu.Unlock()
	m.mu.Lock()

	m.state.IsMoving = false
	m.state.LastUpdated = time.Now()
}

// IsMoving: Check if robot is currently moving
func (m *Manager) IsMoving() bool {
	defer m.mu.RUnlock()
	m.mu.RLock()
	return m.state.IsMoving
}

// SetTrajectory: Load a joint trajectory
func (m *Manager) SetTrajectory(trajectory [][6]float64) error {
	// Validate trajectory points
	for _, point := range trajectory {
		if !m.robot.CheckJointLimits(point[:], m.limits) {
			return ErrTrajectoryInvalid
		}
	}

	defer m.mu.Unlock()
	m.mu.Lock()

	m.jointTrajectory = trajectory
	m.currentIdx = 0

	return nil
}

// GetNextTrajectoryPoint: Get next point in trajectory
func (m *Manager) GetNextTrajectoryPoint() *[6]float64 {
	defer m.mu.Unlock()
	m.mu.Lock()

	if m.currentIdx >= len(m.jointTrajectory) {
		m.state.IsMoving = false
		return nil
	}

	point := m.jointTrajectory[m.currentIdx]
	m.currentIdx++

	return &point
}

// GetTrajectoryProgress: Get progress through trajectory (0.0 to 1.0)
func (m *Manager) GetTrajectoryProgress() float64 {
	defer m.mu.RUnlock()
	m.mu.RLock()

	if len(m.jointTrajectory) == 0 {
		return 0.0
	}

	return float64(m.currentIdx) / float64(len(m.jointTrajectory))
}

// SetMotionProfile: Update motion constraints
func (m *Manager) SetMotionProfile(profile kinematics.MotionProfile) {
	defer m.mu.Unlock()
	m.mu.Lock()

	m.motionProfile = profile
}

// GetMotionProfile: Get current motion constraints
func (m *Manager) GetMotionProfile() kinematics.MotionProfile {
	defer m.mu.RUnlock()
	m.mu.RLock()
	return m.motionProfile
}

// StatusChannel: Get channel for state updates
func (m *Manager) StatusChannel() <-chan RobotState {
	return m.statusChan
}

// PublishStatus: Publish current state to subscribers
func (m *Manager) PublishStatus() {
	m.mu.RLock()
	state := m.state
	m.mu.RUnlock()

	select {
	case m.statusChan <- state:
	default:
		// Channel full, skip this update
	}
}

// ResetState: Reset to home position
func (m *Manager) ResetState() error {
	return m.SetJointAngles([6]float64{0, 0, 0, 0, 0, 0})
}

// IsSafe: Check if current state is within safety bounds
func (m *Manager) IsSafe() bool {
	m.mu.RLock()
	defer m.mu.RUnlock()
	return m.robot.CheckJointLimits(m.state.JointAngles[:], m.limits) && m.state.Error == ""
}
