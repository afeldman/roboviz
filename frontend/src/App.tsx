import React from 'react';
import Viewport3D from './Viewport3D';
import './App.css';

function App() {
  return (
    <div className="app">
      <header className="app-header">
        <h1>RoboViz</h1>
        <p>Digital Twin for FANUC Industrial Robots</p>
      </header>
      <main className="app-main">
        <Viewport3D />
      </main>
    </div>
  );
}

export default App;
