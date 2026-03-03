package main

import (
	"context"
	"encoding/json"
	"fmt"
	"log"
	"net/http"
	"os"
	"os/signal"
	"time"

	"github.com/spf13/cobra"
	"github.com/spf13/viper"

	"github.com/afeldman/roboviz/internal/robot"
	"github.com/afeldman/roboviz/internal/simulation"
	"github.com/afeldman/roboviz/internal/ws"
	"github.com/afeldman/screw-theory/kinematics"
)

var rootCmd = &cobra.Command{
	Use:   "roboviz",
	Short: "Digital Twin for FANUC Robots",
	Long:  `RoboViz: Real-time 3D visualization and simulation of FANUC industrial robots.`,
}

var serveCmd = &cobra.Command{
	Use:   "serve",
	Short: "Start the RoboViz server",
	RunE:  runServer,
}

var simCmd = &cobra.Command{
	Use:   "sim",
	Short: "Run simulation mode (no real robot)",
	RunE:  runSimulation,
}

func init() {
	rootCmd.AddCommand(serveCmd, simCmd)

	// Global flags
	serveCmd.Flags().StringP("bind", "b", "0.0.0.0:3000", "Bind address")
	serveCmd.Flags().StringP("robot", "r", "192.168.1.100", "Robot IP address")
	serveCmd.Flags().StringP("ellis", "e", "http://localhost:8080", "Ellis API URL")
	serveCmd.Flags().IntP("port", "p", 3000, "Server port")

	viper.BindPFlags(serveCmd.Flags())
}

func main() {
	if err := rootCmd.Execute(); err != nil {
		fmt.Println(err)
		os.Exit(1)
	}
}

func runServer(cmd *cobra.Command, args []string) error {
	// Load kinematics engine for R-30iB
	kinemRobot := robot.NewR30iBRobot()
	log.Printf("Loaded robot: %s with 6 DOF\n", kinemRobot.Name)

	// Create robot state manager
	rbManager := robot.NewManager(kinemRobot)

	// Create collision detector
	collisionDetector := simulation.NewDetector()

	// Initialize websocket server
	wsServer := ws.NewWSServer()

	// Setup HTTP handlers
	mux := http.NewServeMux()

	// WebSocket endpoint
	mux.HandleFunc("/ws", wsServer.HandleClient)

	// REST API endpoints
	mux.HandleFunc("/api/forward", func(w http.ResponseWriter, r *http.Request) {
		handleForwardKinematics(w, r, rbManager)
	})

	mux.HandleFunc("/api/inverse", func(w http.ResponseWriter, r *http.Request) {
		handleInverseKinematics(w, r, rbManager)
	})

	mux.HandleFunc("/api/trajectory", func(w http.ResponseWriter, r *http.Request) {
		handleTrajectory(w, r, rbManager, collisionDetector)
	})

	mux.HandleFunc("/api/state", func(w http.ResponseWriter, r *http.Request) {
		handleGetState(w, r, rbManager)
	})

	mux.HandleFunc("/api/collision", func(w http.ResponseWriter, r *http.Request) {
		handleCollisionCheck(w, r, collisionDetector)
	})

	mux.HandleFunc("/health", func(w http.ResponseWriter, r *http.Request) {
		w.Header().Set("Content-Type", "application/json")
		w.WriteHeader(http.StatusOK)
		w.Write([]byte(`{"status":"ok"}`))
	})

	// Serve static frontend files
	mux.Handle("/", http.FileServer(http.Dir("../../frontend/dist")))

	// Start server
	addr := viper.GetString("bind")
	log.Printf("Starting RoboViz server on %s\n", addr)

	server := &http.Server{
		Addr:    addr,
		Handler: mux,
	}

	// Graceful shutdown
	sigChan := make(chan os.Signal, 1)
	signal.Notify(sigChan, os.Interrupt)

	// Goroutine to publish robot state to subscribers
	go func() {
		ticker := time.NewTicker(100 * time.Millisecond)
		defer ticker.Stop()

		for range ticker.C {
			rbManager.PublishStatus()
		}
	}()

	go func() {
		<-sigChan
		log.Println("Shutting down...")
		ctx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
		defer cancel()
		server.Shutdown(ctx)
	}()

	if err := server.ListenAndServe(); err != nil && err != http.ErrServerClosed {
		return err
	}

	return nil
}

func runSimulation(cmd *cobra.Command, args []string) error {
	log.Println("Starting RoboViz in simulation mode (no real robot)")

	kinemRobot := robot.NewR30iBRobot()
	rbManager := robot.NewManager(kinemRobot)

	// Simulate some joint movements
	angles := [6]float64{0, 0, 0, 0, 90, 0}
	if err := rbManager.SetJointAngles(angles); err != nil {
		return err
	}

	state := rbManager.GetState()
	fmt.Printf("Joint angles: %v\n", state.JointAngles)
	fmt.Printf("End effector pose: %+v\n", state.TCP)

	// Test inverse kinematics
	targetAngles, err := kinemRobot.InverseKinematics(&state.TCP, angles)
	if err != nil {
		return err
	}
	fmt.Printf("IK result: %v\n", targetAngles)

	// Test trajectory generation
	traj := simulation.NewTrajectory(
		[6]float64{0, 0, 0, 0, 0, 0},
		[6]float64{45, -30, 60, 0, 45, 90},
		20,
		"spline",
	)

	points, err := traj.GenerateTrajectory()
	if err != nil {
		return err
	}

	fmt.Printf("Generated trajectory with %d points\n", len(points))
	if err := rbManager.SetTrajectory(points); err != nil {
		return err
	}

	rbManager.StartMovement()
	for rbManager.IsMoving() {
		point := rbManager.GetNextTrajectoryPoint()
		if point != nil {
			rbManager.SetJointAngles(*point)
			state := rbManager.GetState()
			fmt.Printf("Progress: %.2f%%, Angles: %v\n", rbManager.GetTrajectoryProgress()*100, state.JointAngles)
			time.Sleep(50 * time.Millisecond)
		}
	}

	fmt.Println("Trajectory complete!")
	return nil
}

func handleForwardKinematics(w http.ResponseWriter, r *http.Request, rbManager *robot.Manager) {
	if r.Method != http.MethodPost {
		http.Error(w, "Method not allowed", http.StatusMethodNotAllowed)
		return
	}

	// Parse joint angles from request body
	var req struct {
		Angles [6]float64 `json:"angles"`
	}

	if err := parseJSONRequest(r, &req); err != nil {
		http.Error(w, "Invalid request body", http.StatusBadRequest)
		return
	}

	// Get robot's kinematics engine
	state := rbManager.GetState()

	// Forward kinematics is already computed in state
	if err := rbManager.SetJointAngles(req.Angles); err != nil {
		http.Error(w, err.Error(), http.StatusBadRequest)
		return
	}

	state = rbManager.GetState()

	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusOK)
	writeJSONResponse(w, map[string]interface{}{
		"angles": state.JointAngles,
		"pose":   state.TCP,
	})
}

func handleInverseKinematics(w http.ResponseWriter, r *http.Request, rbManager *robot.Manager) {
	if r.Method != http.MethodPost {
		http.Error(w, "Method not allowed", http.StatusMethodNotAllowed)
		return
	}

	// Parse target pose from request body
	var req struct {
		Target *kinematics.XYZWPR `json:"target"`
		Seed   [6]float64         `json:"seed,omitempty"`
	}

	if err := parseJSONRequest(r, &req); err != nil {
		http.Error(w, "Invalid request body", http.StatusBadRequest)
		return
	}

	state := rbManager.GetState()
	seed := state.JointAngles
	if req.Seed != [6]float64{} {
		seed = req.Seed
	}

	// Get the robot from manager (we'll need to expose this or add a method)
	// For now, we'll use the kinematics directly
	// This is a limitation we should fix by adding an IK method to Manager
	angles, err := robot.NewR30iBRobot().InverseKinematics(req.Target, seed)
	if err != nil {
		http.Error(w, "IK failed: "+err.Error(), http.StatusBadRequest)
		return
	}

	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusOK)
	writeJSONResponse(w, map[string]interface{}{
		"angles": angles,
	})
}

func handleTrajectory(w http.ResponseWriter, r *http.Request, rbManager *robot.Manager, detector *simulation.Detector) {
	if r.Method != http.MethodPost {
		http.Error(w, "Method not allowed", http.StatusMethodNotAllowed)
		return
	}

	var req struct {
		Type        string      `json:"type"` // "joint" or "cartesian"
		Waypoints   [][]float64 `json:"waypoints"`
		NumPoints   int         `json:"num_points,omitempty"`
		Interpolate string      `json:"interpolate,omitempty"`
	}

	if err := parseJSONRequest(r, &req); err != nil {
		http.Error(w, "Invalid request body", http.StatusBadRequest)
		return
	}

	if len(req.Waypoints) < 2 {
		http.Error(w, "Need at least 2 waypoints", http.StatusBadRequest)
		return
	}

	if req.NumPoints == 0 {
		req.NumPoints = 50
	}

	if req.Interpolate == "" {
		req.Interpolate = "linear"
	}

	// Generate trajectory between waypoints
	var allPoints [][6]float64
	state := rbManager.GetState()
	currentAngles := state.JointAngles

	for i := 1; i < len(req.Waypoints); i++ {
		start := currentAngles
		end := [6]float64{}
		for j := 0; j < 6 && j < len(req.Waypoints[i]); j++ {
			end[j] = req.Waypoints[i][j]
		}

		traj := simulation.NewTrajectory(start, end, req.NumPoints, req.Interpolate)
		points, err := traj.GenerateTrajectory()
		if err != nil {
			http.Error(w, "Trajectory generation failed: "+err.Error(), http.StatusBadRequest)
			return
		}

		allPoints = append(allPoints, points...)
		currentAngles = end
	}

	// Set trajectory on manager
	if err := rbManager.SetTrajectory(allPoints); err != nil {
		http.Error(w, "Invalid trajectory: "+err.Error(), http.StatusBadRequest)
		return
	}

	rbManager.StartMovement()

	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusOK)
	writeJSONResponse(w, map[string]interface{}{
		"status":    "executing",
		"waypoints": len(req.Waypoints),
		"points":    len(allPoints),
	})
}

func handleGetState(w http.ResponseWriter, r *http.Request, rbManager *robot.Manager) {
	if r.Method != http.MethodGet {
		http.Error(w, "Method not allowed", http.StatusMethodNotAllowed)
		return
	}

	state := rbManager.GetState()

	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusOK)
	writeJSONResponse(w, state)
}

func handleCollisionCheck(w http.ResponseWriter, r *http.Request, detector *simulation.Detector) {
	if r.Method != http.MethodGet {
		http.Error(w, "Method not allowed", http.StatusMethodNotAllowed)
		return
	}

	collisions := detector.CheckCollisions()

	w.Header().Set("Content-Type", "application/json")
	w.WriteHeader(http.StatusOK)
	writeJSONResponse(w, map[string]interface{}{
		"collisions": collisions,
		"count":      len(collisions),
	})
}

// Helper functions

func parseJSONRequest(r *http.Request, v interface{}) error {
	defer r.Body.Close()
	decoder := json.NewDecoder(r.Body)
	return decoder.Decode(v)
}

func writeJSONResponse(w http.ResponseWriter, v interface{}) error {
	encoder := json.NewEncoder(w)
	return encoder.Encode(v)
}
