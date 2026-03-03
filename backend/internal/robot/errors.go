package robot

import "errors"

var (
	ErrJointLimitExceeded = errors.New("joint limit exceeded")
	ErrTrajectoryInvalid  = errors.New("trajectory contains invalid points")
	ErrNoTrajectory       = errors.New("no trajectory loaded")
	ErrRobotNotReady      = errors.New("robot not in ready state")
)
