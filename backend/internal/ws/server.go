package ws

import (
	"log"
	"net/http"
	"sync"
	"time"

	"github.com/gorilla/websocket"
)

// Message types for WebSocket communication
type MessageType string

const (
	RobotState    MessageType = "robot_state"
	JointUpdate   MessageType = "joint_update"
	CollisionCmd  MessageType = "collision"
	ErrorMsg      MessageType = "error"
	TrajectoryMsg MessageType = "trajectory"
)

// WSMessage: Generic WebSocket message
type WSMessage struct {
	Type      MessageType `json:"type"`
	Payload   interface{} `json:"payload"`
	Timestamp int64       `json:"timestamp"`
}

// RobotStateMsg: Robot state update
type RobotStateMsg struct {
	JointAngles [6]float64 `json:"joint_angles"`
	TCP         struct {
		X float64 `json:"x"`
		Y float64 `json:"y"`
		Z float64 `json:"z"`
		W float64 `json:"w"`
		P float64 `json:"p"`
		R float64 `json:"r"`
	} `json:"tcp"`
	IsMoving bool `json:"is_moving"`
}

// TrajectoryMsg: Trajectory for visualization
type TrajectoryUpdateMsg struct {
	Points [][6]float64 `json:"points"` // Joint angles at each point
	Speed  float64      `json:"speed"`  // % of max speed
	Time   float64      `json:"time"`   // seconds
}

// CollisionEvent: Collision detected
type CollisionEventMsg struct {
	Link1    string     `json:"link1"`
	Link2    string     `json:"link2"`
	Distance float64    `json:"distance"`
	Severity string     `json:"severity"` // "warning", "critical"
	Position [3]float64 `json:"position"`
}

// Client: Connected WebSocket client
type Client struct {
	conn *websocket.Conn
	send chan WSMessage
	id   string
}

// WSServer: WebSocket server
type WSServer struct {
	clients    map[*Client]bool
	broadcast  chan WSMessage
	register   chan *Client
	unregister chan *Client
	mu         sync.RWMutex
}

var upgrader = websocket.Upgrader{
	ReadBufferSize:  1024,
	WriteBufferSize: 1024,
}

// NewWSServer: Create WebSocket server
func NewWSServer() *WSServer {
	return &WSServer{
		clients:    make(map[*Client]bool),
		broadcast:  make(chan WSMessage, 256),
		register:   make(chan *Client),
		unregister: make(chan *Client),
	}
}

// Start: Begin listening for client connections and broadcast messages
func (s *WSServer) Start() {
	go func() {
		for {
			select {
			case client := <-s.register:
				s.mu.Lock()
				s.clients[client] = true
				s.mu.Unlock()
				log.Printf("Client %s registered. Total clients: %d\n", client.id, len(s.clients))

			case client := <-s.unregister:
				s.mu.Lock()
				if _, ok := s.clients[client]; ok {
					delete(s.clients, client)
					close(client.send)
				}
				s.mu.Unlock()
				log.Printf("Client %s unregistered. Total clients: %d\n", client.id, len(s.clients))

			case msg := <-s.broadcast:
				s.mu.RLock()
				for client := range s.clients {
					select {
					case client.send <- msg:
					default:
						// Client's send channel is full
						go func(c *Client) {
							s.unregister <- c
						}(client)
					}
				}
				s.mu.RUnlock()
			}
		}
	}()
}

// HandleClient: Handle new WebSocket connection
func (s *WSServer) HandleClient(w http.ResponseWriter, r *http.Request) {
	conn, err := upgrader.Upgrade(w, r, nil)
	if err != nil {
		log.Println("Upgrade error:", err)
		return
	}

	client := &Client{
		conn: conn,
		send: make(chan WSMessage, 16),
		id:   r.Header.Get("X-Client-ID"),
	}

	s.register <- client

	go client.handle(s)
}

// handle: Process messages from client
func (c *Client) handle(s *WSServer) {
	defer func() {
		s.unregister <- c
		c.conn.Close()
	}()

	for {
		var msg WSMessage
		if err := c.conn.ReadJSON(&msg); err != nil {
			if websocket.IsUnexpectedCloseError(err, websocket.CloseGoingAway, websocket.CloseAbnormalClosure) {
				log.Printf("WebSocket error: %v", err)
			}
			break
		}

		// Handle different message types
		switch msg.Type {
		case JointUpdate:
			// Client sent joint angles - broadcast to others
			s.broadcast <- msg

		case TrajectoryMsg:
			// Client requesting trajectory visualization
			s.broadcast <- msg

		default:
			log.Printf("Unknown message type: %s\n", msg.Type)
		}
	}
}

// SendRobotState: Broadcast robot state to all connected clients
func (s *WSServer) SendRobotState(state RobotStateMsg) {
	msg := WSMessage{
		Type:      RobotState,
		Payload:   state,
		Timestamp: time.Now().UnixMilli(),
	}
	s.broadcast <- msg
}

// SendCollision: Broadcast collision event
func (s *WSServer) SendCollision(collision CollisionEventMsg) {
	msg := WSMessage{
		Type:      CollisionCmd,
		Payload:   collision,
		Timestamp: time.Now().UnixMilli(),
	}
	s.broadcast <- msg
}

// SendError: Broadcast error message
func (s *WSServer) SendError(errMsg string) {
	msg := WSMessage{
		Type:      ErrorMsg,
		Payload:   map[string]string{"error": errMsg},
		Timestamp: time.Now().UnixMilli(),
	}
	s.broadcast <- msg
}

// ReadMessage: Read and unmarshal incoming message
func (c *Client) readMessage(v interface{}) error {
	return c.conn.ReadJSON(v)
}

// WriteMessage: Marshal and send outgoing message
func (c *Client) writeMessage(msg WSMessage) error {
	return c.conn.WriteJSON(msg)
}
