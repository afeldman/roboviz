import React, { useEffect, useState, useRef } from 'react';
import * as THREE from 'three';

interface JointAngles {
  j1: number;
  j2: number;
  j3: number;
  j4: number;
  j5: number;
  j6: number;
}

interface RobotPose {
  x: number;
  y: number;
  z: number;
  w: number;
  p: number;
  r: number;
}

const Viewport3D: React.FC = () => {
  const containerRef = useRef<HTMLDivElement>(null);
  const sceneRef = useRef<THREE.Scene | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const rendererRef = useRef<THREE.WebGLRenderer | null>(null);
  
  const [joints, setJoints] = useState<JointAngles>({
    j1: 0, j2: 0, j3: 0, j4: 0, j5: 0, j6: 0
  });
  
  const [pose, setPose] = useState<RobotPose>({
    x: 0, y: 0, z: 500, w: 0, p: 0, r: 0
  });

  const [isConnected, setIsConnected] = useState(false);
  const wsRef = useRef<WebSocket | null>(null);

  // Initialize Three.js scene
  useEffect(() => {
    if (!containerRef.current) return;

    // Scene setup
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x1a1a1a);
    
    const camera = new THREE.PerspectiveCamera(
      75,
      containerRef.current.clientWidth / containerRef.current.clientHeight,
      0.1,
      10000
    );
    camera.position.set(1000, 800, 1200);
    camera.lookAt(0, 0, 500);

    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setSize(containerRef.current.clientWidth, containerRef.current.clientHeight);
    renderer.shadowMap.enabled = true;
    containerRef.current.appendChild(renderer.domElement);

    // Lighting
    const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
    scene.add(ambientLight);

    const directionalLight = new THREE.DirectionalLight(0xffffff, 0.8);
    directionalLight.position.set(500, 800, 600);
    directionalLight.castShadow = true;
    scene.add(directionalLight);

    // Grid
    const gridHelper = new THREE.GridHelper(2000, 20, 0x444444, 0x222222);
    scene.add(gridHelper);

    // Axes (X=red, Y=green, Z=blue)
    const axesHelper = new THREE.AxesHelper(500);
    scene.add(axesHelper);

    // Robot base (placeholder cube)
    const baseGeometry = new THREE.BoxGeometry(200, 100, 200);
    const baseMaterial = new THREE.MeshPhongMaterial({ color: 0xcccccc });
    const base = new THREE.Mesh(baseGeometry, baseMaterial);
    base.position.z = 50;
    base.castShadow = true;
    scene.add(base);

    // Simple robot arm visualization (6 links)
    const armGroup = new THREE.Group();
    const links: THREE.Mesh[] = [];

    for (let i = 0; i < 6; i++) {
      const linkGeometry = new THREE.CylinderGeometry(20, 20, 100, 32);
      const linkMaterial = new THREE.MeshPhongMaterial({
        color: i % 2 === 0 ? 0xff6b6b : 0x4ecdc4
      });
      const link = new THREE.Mesh(linkGeometry, linkMaterial);
      link.castShadow = true;
      link.receiveShadow = true;
      links.push(link);
    }

    // Add links to arm group
    links.forEach((link, i) => {
      if (i === 0) {
        link.position.y = 150;
      } else {
        link.position.y = links[i - 1].position.y + 120;
      }
      armGroup.add(link);
    });

    armGroup.position.z = 330;
    scene.add(armGroup);

    // TCP marker (end effector)
    const tcpGeometry = new THREE.SphereGeometry(30, 16, 16);
    const tcpMaterial = new THREE.MeshPhongMaterial({ color: 0xffff00 });
    const tcp = new THREE.Mesh(tcpGeometry, tcpMaterial);
    tcp.position.set(0, links[5].position.y + 100, 330);
    tcp.castShadow = true;
    scene.add(tcp);

    // Handle window resize
    const handleResize = () => {
      if (!containerRef.current) return;
      const width = containerRef.current.clientWidth;
      const height = containerRef.current.clientHeight;
      camera.aspect = width / height;
      camera.updateProjectionMatrix();
      renderer.setSize(width, height);
    };
    window.addEventListener('resize', handleResize);

    // Animation loop
    const animate = () => {
      requestAnimationFrame(animate);
      
      // Update robot based on joint angles
      links.forEach((link, i) => {
        // Simplified joint rotation visualization
        link.rotation.z = (joints[`j${i + 1}` as keyof JointAngles] * Math.PI) / 180;
      });

      // Update TCP position based on pose
      tcp.position.x = pose.x;
      tcp.position.y = pose.y;
      tcp.position.z = pose.z;

      renderer.render(scene, camera);
    };
    animate();

    sceneRef.current = scene;
    cameraRef.current = camera;
    rendererRef.current = renderer;

    return () => {
      window.removeEventListener('resize', handleResize);
      containerRef.current?.removeChild(renderer.domElement);
      renderer.dispose();
    };
  }, []);

  // Update robot visualization when joints change
  useEffect(() => {
    // Three.js scene will be updated in animation loop
  }, [joints, pose]);

  // WebSocket connection
  useEffect(() => {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const ws = new WebSocket(`${protocol}//${window.location.host}/ws`);

    ws.onopen = () => {
      console.log('Connected to RoboViz server');
      setIsConnected(true);
    };

    ws.onmessage = (event) => {
      try {
        const msg = JSON.parse(event.data);
        
        if (msg.type === 'robot_state') {
          setJoints(msg.payload.joint_angles);
          setPose(msg.payload.tcp);
        } else if (msg.type === 'error') {
          console.error('Robot error:', msg.payload.error);
        }
      } catch (e) {
        console.error('WebSocket message parse error:', e);
      }
    };

    ws.onerror = () => {
      console.error('WebSocket error');
      setIsConnected(false);
    };

    ws.onclose = () => {
      console.log('Disconnected from RoboViz server');
      setIsConnected(false);
    };

    wsRef.current = ws;

    return () => {
      if (ws.readyState === WebSocket.OPEN) {
        ws.close();
      }
    };
  }, []);

  return (
    <div className="viewport-root">
      <div className="viewport-container" ref={containerRef} />
      <div className="viewport-hud">
        <div className={`connection-status ${isConnected ? 'connected' : 'disconnected'}`}>
          {isConnected ? '● Online' : '● Offline'}
        </div>
        <div className="robot-info">
          <h3>FANUC R-30iB</h3>
          <div className="joint-display">
            <div>J1: {joints.j1.toFixed(1)}°</div>
            <div>J2: {joints.j2.toFixed(1)}°</div>
            <div>J3: {joints.j3.toFixed(1)}°</div>
            <div>J4: {joints.j4.toFixed(1)}°</div>
            <div>J5: {joints.j5.toFixed(1)}°</div>
            <div>J6: {joints.j6.toFixed(1)}°</div>
          </div>
          <div className="pose-display">
            <div>TCP X: {pose.x.toFixed(1)} mm</div>
            <div>TCP Y: {pose.y.toFixed(1)} mm</div>
            <div>TCP Z: {pose.z.toFixed(1)} mm</div>
          </div>
        </div>
      </div>
    </div>
  );
};

export default Viewport3D;
