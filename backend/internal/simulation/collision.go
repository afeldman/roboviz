package simulation

import (
	"fmt"
	"math"

	"github.com/afeldman/screw-theory/kinematics"
)

// CollisionVolume: Bounding geometry for collision detection
type CollisionVolume interface {
	GetPosition() kinematics.Vector3
	CheckCollision(other CollisionVolume) (bool, float64) // Returns (collided, distance)
	GetRadius() float64
}

// SphereBound: Sphere for collision detection
type SphereBound struct {
	Name     string
	Position kinematics.Vector3
	Radius   float64
}

func (s *SphereBound) GetPosition() kinematics.Vector3 {
	return s.Position
}

func (s *SphereBound) GetRadius() float64 {
	return s.Radius
}

func (s *SphereBound) CheckCollision(other CollisionVolume) (bool, float64) {
	otherPos := other.GetPosition()
	distance := kinematics.Distance(s.Position, otherPos)
	minDist := s.Radius + other.GetRadius()
	return distance < minDist, distance
}

// AABBBound: Axis-aligned bounding box
type AABBBound struct {
	Name        string
	Center      kinematics.Vector3
	HalfExtents kinematics.Vector3 // Half-sizes in x, y, z
}

func (b *AABBBound) GetPosition() kinematics.Vector3 {
	return b.Center
}

func (b *AABBBound) GetRadius() float64 {
	return math.Sqrt(b.HalfExtents[0]*b.HalfExtents[0] +
		b.HalfExtents[1]*b.HalfExtents[1] +
		b.HalfExtents[2]*b.HalfExtents[2])
}

func (b *AABBBound) CheckCollision(other CollisionVolume) (bool, float64) {
	otherPos := other.GetPosition()
	closest := kinematics.Vector3{
		kinematics.Clamp(otherPos[0], b.Center[0]-b.HalfExtents[0], b.Center[0]+b.HalfExtents[0]),
		kinematics.Clamp(otherPos[1], b.Center[1]-b.HalfExtents[1], b.Center[1]+b.HalfExtents[1]),
		kinematics.Clamp(otherPos[2], b.Center[2]-b.HalfExtents[2], b.Center[2]+b.HalfExtents[2]),
	}
	distance := kinematics.Distance(closest, otherPos)
	return distance < other.GetRadius(), distance
}

// CollisionEvent: Collision detection result
type CollisionEvent struct {
	Link1    string
	Link2    string
	Distance float64
	Severity string
	Position kinematics.Vector3
}

// Detector: Collision detection system
type Detector struct {
	volumes map[string]CollisionVolume
	events  []CollisionEvent
}

// NewDetector: Create a new collision detector
func NewDetector() *Detector {
	return &Detector{
		volumes: make(map[string]CollisionVolume),
		events:  []CollisionEvent{},
	}
}

// AddVolume: Add a collision geometry
func (d *Detector) AddVolume(name string, volume CollisionVolume) {
	d.volumes[name] = volume
}

// UpdateVolume: Update position of a known volume
func (d *Detector) UpdateVolume(name string, newPosition kinematics.Vector3) error {
	vol, ok := d.volumes[name]
	if !ok {
		return fmt.Errorf("volume not found: %s", name)
	}
	switch v := vol.(type) {
	case *SphereBound:
		v.Position = newPosition
	case *AABBBound:
		v.Center = newPosition
	}
	return nil
}

// CheckCollisions: Detect all collisions between volumes
func (d *Detector) CheckCollisions() []CollisionEvent {
	d.events = []CollisionEvent{}
	volumeNames := make([]string, 0, len(d.volumes))
	for name := range d.volumes {
		volumeNames = append(volumeNames, name)
	}
	for i := 0; i < len(volumeNames); i++ {
		for j := i + 1; j < len(volumeNames); j++ {
			name1 := volumeNames[i]
			name2 := volumeNames[j]
			vol1 := d.volumes[name1]
			vol2 := d.volumes[name2]
			collided, distance := vol1.CheckCollision(vol2)
			if collided {
				severity := "warning"
				if distance < 5.0 {
					severity = "critical"
				}
				event := CollisionEvent{
					Link1:    name1,
					Link2:    name2,
					Distance: distance,
					Severity: severity,
					Position: vol1.GetPosition(),
				}
				d.events = append(d.events, event)
			}
		}
	}
	return d.events
}

// GetLastCollisions: Get detected collisions
func (d *Detector) GetLastCollisions() []CollisionEvent {
	return d.events
}

// HasCollisions: Check if any collisions present
func (d *Detector) HasCollisions() bool {
	return len(d.events) > 0
}

// GetCriticalCollisions: Get only critical collisions
func (d *Detector) GetCriticalCollisions() []CollisionEvent {
	critical := []CollisionEvent{}
	for _, event := range d.events {
		if event.Severity == "critical" {
			critical = append(critical, event)
		}
	}
	return critical
}
