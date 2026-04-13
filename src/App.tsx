import React, { useState, useEffect, useRef, useMemo } from 'react';
import { 
  Settings2, 
  Play, 
  RotateCcw, 
  MousePointer2, 
  Target, 
  Activity, 
  Info,
  ChevronRight,
  Maximize2,
  Layers,
  Zap
} from 'lucide-react';
import { motion, AnimatePresence } from 'motion/react';
import { 
  forwardKinematics, 
  inverseKinematics, 
  LinkageParams, 
  LinkageState, 
  Point 
} from '@/src/lib/kinematics';

import { Button } from '@/components/ui/button';
import { Card, CardContent, CardHeader, CardTitle, CardDescription } from '@/components/ui/card';
import { Slider } from '@/components/ui/slider';
import { Input } from '@/components/ui/input';
import { Label } from '@/components/ui/label';
import { Tabs, TabsContent, TabsList, TabsTrigger } from '@/components/ui/tabs';
import { Separator } from '@/components/ui/separator';
import { Badge } from '@/components/ui/badge';
import { cn } from '@/lib/utils';

// --- Constants ---
const INITIAL_PARAMS: LinkageParams = {
  d: 38,
  l1: 63,
  l2: 63,
  l3: 90,
  l4: 90,
};

const COLORS = {
  l1: '#3b82f6', // blue
  l2: '#ef4444', // red
  l3: '#10b981', // emerald
  l4: '#f59e0b', // amber
  ground: '#64748b', // slate
  joint: '#ffffff',
  target: '#a855f7', // purple
  trajectory: 'rgba(168, 85, 247, 0.2)',
};

export default function App() {
  // --- State ---
  const [params, setParams] = useState<LinkageParams>(INITIAL_PARAMS);
  const [theta1, setTheta1] = useState(Math.PI); // 180 deg
  const [theta2, setTheta2] = useState(0); // 0 deg
  const [targetTheta1, setTargetTheta1] = useState(Math.PI);
  const [targetTheta2, setTargetTheta2] = useState(0);
  const [targetPos, setTargetPos] = useState<Point | null>(null);
  const [trajectory, setTrajectory] = useState<Point[]>([]);
  const [showTrajectory, setShowTrajectory] = useState(true);
  const [showWorkspace, setShowWorkspace] = useState(true);
  const [draggedJoint, setDraggedJoint] = useState<number | null>(null);
  const [viewMode, setViewMode] = useState<'2d' | 'perspective'>('2d');
  const [activeTab, setActiveTab] = useState('manual');

  const svgRef = useRef<SVGSVGElement>(null);
  const containerRef = useRef<HTMLDivElement>(null);
  const [dimensions, setDimensions] = useState({ width: 800, height: 600 });

  // --- Derived State ---
  const currentState = useMemo(() => {
    return forwardKinematics(theta1, theta2, params, true);
  }, [theta1, theta2, params]);

  const targetState = useMemo(() => {
    if (!targetPos) return null;
    return inverseKinematics(targetPos, params, true, false);
  }, [targetPos, params]);

  // --- Effects ---
  useEffect(() => {
    if (!containerRef.current) return;
    const observer = new ResizeObserver((entries) => {
      for (let entry of entries) {
        setDimensions({
          width: entry.contentRect.width,
          height: entry.contentRect.height,
        });
      }
    });
    observer.observe(containerRef.current);
    return () => observer.disconnect();
  }, []);

  // Smoothly interpolate angles
  useEffect(() => {
    let frameId: number;
    const step = () => {
      setTheta1(prev => {
        const diff = targetTheta1 - prev;
        if (Math.abs(diff) < 0.001) return targetTheta1;
        return prev + diff * 0.3; // Damping factor
      });
      setTheta2(prev => {
        const diff = targetTheta2 - prev;
        if (Math.abs(diff) < 0.001) return targetTheta2;
        return prev + diff * 0.3;
      });
      frameId = requestAnimationFrame(step);
    };
    frameId = requestAnimationFrame(step);
    return () => cancelAnimationFrame(frameId);
  }, [targetTheta1, targetTheta2]);

  // Update trajectory
  useEffect(() => {
    if (currentState.valid) {
      setTrajectory(prev => {
        const newPoint = { x: currentState.j4.x, y: currentState.j4.y };
        // Avoid duplicate points
        if (prev.length > 0) {
          const last = prev[prev.length - 1];
          const dist = Math.sqrt(Math.pow(last.x - newPoint.x, 2) + Math.pow(last.y - newPoint.y, 2));
          if (dist < 1) return prev;
        }
        const next = [...prev, newPoint];
        return next.slice(-200); // Keep last 200 points
      });
    }
  }, [currentState.j4.x, currentState.j4.y, currentState.valid]);

  // Calculate workspace boundary (Denser mesh for better visualization)
  const workspacePoints = useMemo(() => {
    if (!showWorkspace) return [];
    const points: Point[] = [];
    const step = 8; // Denser step for mesh feel
    
    // Calculate bounds based on link lengths
    const maxReach = params.l1 + params.l3 + params.d;
    const minX = -params.l1 - params.l3;
    const maxX = params.d + params.l2 + params.l4;
    const minY = -params.l1 - params.l3;
    const maxY = params.l1 + params.l3 + 100;

    for (let x = minX; x <= maxX; x += step) {
      for (let y = minY; y <= maxY; y += step) {
        const ik = inverseKinematics({ x, y }, params, true, false);
        if (ik.valid) {
          // Check if angles are within limits
          let t1 = ik.theta1;
          while (t1 < 0) t1 += Math.PI * 2;
          while (t1 > Math.PI * 2) t1 -= Math.PI * 2;
          
          let t2 = ik.theta2;
          while (t2 < -Math.PI) t2 += Math.PI * 2;
          while (t2 > Math.PI) t2 -= Math.PI * 2;

          const t1Valid = t1 >= 0.5 * Math.PI && t1 <= 1.5 * Math.PI;
          const t2Valid = t2 >= -0.5 * Math.PI && t2 <= 0.5 * Math.PI;

          if (t1Valid && t2Valid) {
            points.push({ x, y });
          }
        }
      }
    }
    return points;
  }, [params, showWorkspace]);

  // --- Handlers ---
  const handleParamChange = (key: keyof LinkageParams, value: number) => {
    setParams(prev => ({ ...prev, [key]: value }));
  };

  const handleReset = () => {
    setParams(INITIAL_PARAMS);
    setTargetTheta1(Math.PI);
    setTargetTheta2(0);
    setTargetPos(null);
    setTrajectory([]);
  };

  const handleCoordinateChange = (axis: 'x' | 'y', value: string) => {
    const numValue = parseFloat(value);
    if (isNaN(numValue)) return;

    const currentTarget = targetPos || currentState.j4;
    const newTarget = {
      ...currentTarget,
      [axis]: numValue
    };

    const ik = inverseKinematics(newTarget, params, true, false);
    if (ik.valid) {
      // Apply limits
      let t1 = ik.theta1;
      while (t1 < 0) t1 += Math.PI * 2;
      while (t1 > Math.PI * 2) t1 -= Math.PI * 2;
      const clampedT1 = Math.max(0.5 * Math.PI, Math.min(1.5 * Math.PI, t1));

      let t2 = ik.theta2;
      while (t2 < -Math.PI) t2 += Math.PI * 2;
      while (t2 > Math.PI) t2 -= Math.PI * 2;
      const clampedT2 = Math.max(-0.5 * Math.PI, Math.min(0.5 * Math.PI, t2));

      setTargetTheta1(clampedT1);
      setTargetTheta2(clampedT2);
      setTargetPos(ik.j4);
    } else {
      // Even if invalid, update targetPos so the input reflects the user's intent
      // but the mechanism won't reach it (IK will project it)
      setTargetPos(newTarget);
    }
  };

  const handleSvgMouseMove = (e: React.MouseEvent) => {
    if (draggedJoint === null || !svgRef.current) return;
    
    const rect = svgRef.current.getBoundingClientRect();
    const x = e.clientX - rect.left - dimensions.width / 2;
    const y = e.clientY - rect.top - dimensions.height / 3;

    if (draggedJoint === 4) {
      // Dragging Foot (J4) - Use IK
      const newTarget = { x, y };
      const ik = inverseKinematics(newTarget, params, true, false);
      
      if (ik.valid) {
        // Left (theta1): 90° to 270° CCW (0.5*PI to 1.5*PI)
        let t1 = ik.theta1;
        while (t1 < 0) t1 += Math.PI * 2;
        while (t1 > Math.PI * 2) t1 -= Math.PI * 2;
        const clampedT1 = Math.max(0.5 * Math.PI, Math.min(1.5 * Math.PI, t1));

        // Right (theta2): 90° CW to 270° (Right side: -90 to 90 or 270 to 90)
        let t2 = ik.theta2;
        // Normalize to [-PI, PI] for smooth slider/rotation handling
        while (t2 < -Math.PI) t2 += Math.PI * 2;
        while (t2 > Math.PI) t2 -= Math.PI * 2;
        const clampedT2 = Math.max(-0.5 * Math.PI, Math.min(0.5 * Math.PI, t2));
        
        setTargetTheta1(clampedT1);
        setTargetTheta2(clampedT2);
        setTargetPos(ik.j4);
      }
    } else if (draggedJoint === 2) {
      // Dragging Left Elbow (J2)
      let angle = Math.atan2(y - 0, x - 0);
      while (angle < 0) angle += Math.PI * 2;
      const clamped = Math.max(0.5 * Math.PI, Math.min(1.5 * Math.PI, angle));
      setTargetTheta1(clamped);
    } else if (draggedJoint === 3) {
      // Dragging Right Elbow (J3)
      let angle = Math.atan2(y - 0, x - params.d);
      while (angle < -Math.PI) angle += Math.PI * 2;
      while (angle > Math.PI) angle -= Math.PI * 2;
      const clamped = Math.max(-0.5 * Math.PI, Math.min(0.5 * Math.PI, angle));
      setTargetTheta2(clamped);
    }
  };

  const handleSvgClick = (e: React.MouseEvent) => {
    // Removed click-to-move as per request: "move only when dragged or angle manually adjusted"
  };

  // --- Render Helpers ---
  const toDeg = (rad: number) => (rad * 180 / Math.PI).toFixed(1);

  const center = { x: dimensions.width / 2, y: dimensions.height / 3 };

  return (
    <div className="min-h-screen bg-[#0f1115] text-slate-200 font-sans selection:bg-blue-500/30">
      {/* Header */}
      <header className="h-16 border-b border-slate-800 flex items-center justify-between px-6 bg-[#151921]/80 backdrop-blur-md sticky top-0 z-50">
        <div className="flex items-center gap-3">
          <div className="w-10 h-10 rounded-xl bg-gradient-to-br from-blue-600 to-indigo-600 flex items-center justify-center shadow-lg shadow-blue-900/20">
            <Zap className="text-white w-6 h-6 fill-current" />
          </div>
          <div>
            <h1 className="text-lg font-bold tracking-tight text-white">VMC-RoboLeg <span className="text-blue-500 font-mono text-xs ml-1">v2.4.0</span></h1>
            <p className="text-[10px] uppercase tracking-widest text-slate-500 font-semibold">5-Bar Linkage Kinematics Engine</p>
          </div>
        </div>
        
        <div className="flex items-center gap-4">
          <div className="hidden md:flex items-center gap-6 mr-6">
            <div className="flex flex-col items-end">
              <span className="text-[10px] text-slate-500 uppercase font-bold tracking-tighter">System Status</span>
              <span className="text-xs font-mono text-emerald-500 flex items-center gap-1.5">
                <span className="w-1.5 h-1.5 rounded-full bg-emerald-500 animate-pulse" />
                NOMINAL
              </span>
            </div>
            <div className="flex flex-col items-end">
              <span className="text-[10px] text-slate-500 uppercase font-bold tracking-tighter">Solver Precision</span>
              <span className="text-xs font-mono text-blue-400">64-BIT FLOAT</span>
            </div>
          </div>
          <Button variant="outline" size="sm" onClick={handleReset} className="bg-slate-900/50 border-slate-700 hover:bg-slate-800 text-slate-300">
            <RotateCcw className="w-4 h-4 mr-2" />
            Reset System
          </Button>
        </div>
      </header>

      <main className="grid grid-cols-1 lg:grid-cols-[400px_1fr_320px] h-[calc(100vh-64px)] overflow-hidden">
        {/* Left Sidebar: Controls */}
        <aside className="border-r border-slate-800 bg-[#11141b] overflow-y-auto custom-scrollbar">
          <Tabs value={activeTab} onValueChange={setActiveTab} className="w-full">
            <div className="px-4 pt-4">
              <TabsList className="grid w-full grid-cols-2 bg-slate-900/50 border border-slate-800">
                <TabsTrigger value="manual" className="data-[state=active]:bg-slate-800 data-[state=active]:text-white">
                  <Settings2 className="w-4 h-4 mr-2" />
                  Manual
                </TabsTrigger>
                <TabsTrigger value="vmc" className="data-[state=active]:bg-slate-800 data-[state=active]:text-white">
                  <Target className="w-4 h-4 mr-2" />
                  VMC / IK
                </TabsTrigger>
              </TabsList>
            </div>

            <TabsContent value="manual" className="p-6 space-y-8 mt-0">
              <section className="space-y-6">
                <div className="flex items-center justify-between">
                  <h3 className="text-xs font-bold uppercase tracking-widest text-slate-400 flex items-center gap-2">
                    <Activity className="w-4 h-4 text-blue-500" />
                    Actuator Angles
                  </h3>
                  <Badge variant="outline" className="font-mono text-[10px] border-slate-700 text-slate-400">REAL-TIME</Badge>
                </div>
                
                <div className="space-y-6">
                  <div className="space-y-3">
                    <div className="flex justify-between items-center">
                      <Label className="text-xs text-slate-400">Motor A (Left)</Label>
                      <span className="font-mono text-sm text-blue-400">{toDeg(theta1)}°</span>
                    </div>
                    <Slider 
                      value={[targetTheta1]} 
                      min={0.5 * Math.PI} 
                      max={1.5 * Math.PI} 
                      step={0.01} 
                      onValueChange={(v) => setTargetTheta1(Array.isArray(v) ? v[0] : v)}
                      className="[&_[role=slider]]:bg-blue-500"
                    />
                  </div>

                  <div className="space-y-3">
                    <div className="flex justify-between items-center">
                      <Label className="text-xs text-slate-400">Motor B (Right)</Label>
                      <span className="font-mono text-sm text-red-400">{toDeg(targetTheta2)}°</span>
                    </div>
                    <Slider 
                      value={[targetTheta2]} 
                      min={-0.5 * Math.PI} 
                      max={0.5 * Math.PI} 
                      step={0.01} 
                      onValueChange={(v) => {
                        const val = Array.isArray(v) ? v[0] : v;
                        setTargetTheta2(val);
                      }}
                      className="[&_[role=slider]]:bg-red-500"
                    />
                  </div>
                </div>
              </section>

              <Separator className="bg-slate-800" />

              <section className="space-y-6">
                <h3 className="text-xs font-bold uppercase tracking-widest text-slate-400 flex items-center gap-2">
                  <Layers className="w-4 h-4 text-emerald-500" />
                  Linkage Geometry
                </h3>
                
                <div className="grid grid-cols-1 gap-6">
                  {(Object.keys(params) as Array<keyof LinkageParams>).map((key) => (
                    <div key={key} className="space-y-3">
                      <div className="flex justify-between items-center">
                        <Label className="text-xs text-slate-400 capitalize">
                          {key === 'd' ? 'Base Distance' : `Link ${key.toUpperCase()}`}
                        </Label>
                        <span className="font-mono text-xs text-slate-300 bg-slate-800 px-2 py-0.5 rounded">{params[key]}mm</span>
                      </div>
                      <Slider 
                        value={[params[key]]} 
                        min={10} 
                        max={300} 
                        step={1} 
                        onValueChange={(v) => handleParamChange(key, Array.isArray(v) ? v[0] : v)}
                        className="[&_[role=slider]]:bg-slate-600"
                      />
                    </div>
                  ))}
                </div>
              </section>
            </TabsContent>

            <TabsContent value="vmc" className="p-6 space-y-8 mt-0">
              <div className="bg-blue-500/10 border border-blue-500/20 rounded-lg p-4 space-y-2">
                <div className="flex items-center gap-2 text-blue-400">
                  <Info className="w-4 h-4" />
                  <span className="text-xs font-bold uppercase tracking-tight">VMC Active</span>
                </div>
                <p className="text-xs text-slate-400 leading-relaxed">
                  Click anywhere on the simulation canvas to set a target position for the end effector. The system will solve the inverse kinematics in real-time.
                </p>
              </div>

              <section className="space-y-4">
                <Label className="text-xs text-slate-400 uppercase tracking-widest font-bold">Target Coordinates</Label>
                <div className="grid grid-cols-2 gap-3">
                  <div className="space-y-1.5">
                    <Label className="text-[10px] text-slate-500">X-AXIS (mm)</Label>
                    <Input 
                      type="number" 
                      value={targetPos?.x !== undefined ? targetPos.x.toFixed(1) : currentState.j4.x.toFixed(1)} 
                      onChange={(e) => handleCoordinateChange('x', e.target.value)}
                      className="bg-slate-900 border-slate-800 font-mono text-sm text-purple-400 focus:ring-purple-500/20"
                    />
                  </div>
                  <div className="space-y-1.5">
                    <Label className="text-[10px] text-slate-500">Y-AXIS (mm)</Label>
                    <Input 
                      type="number" 
                      value={targetPos?.y !== undefined ? targetPos.y.toFixed(1) : currentState.j4.y.toFixed(1)} 
                      onChange={(e) => handleCoordinateChange('y', e.target.value)}
                      className="bg-slate-900 border-slate-800 font-mono text-sm text-purple-400 focus:ring-purple-500/20"
                    />
                  </div>
                </div>
              </section>

              <Separator className="bg-slate-800" />

              <section className="space-y-4">
                <Label className="text-xs text-slate-400 uppercase tracking-widest font-bold">Simulation Options</Label>
                <div className="space-y-3">
                  <div className="flex items-center justify-between p-3 rounded-lg bg-slate-900/50 border border-slate-800">
                    <div className="flex flex-col">
                      <span className="text-xs font-medium text-slate-300">Show Workspace</span>
                      <span className="text-[10px] text-slate-500">Reachable area map</span>
                    </div>
                    <Button 
                      variant="ghost" 
                      size="sm" 
                      onClick={() => setShowWorkspace(!showWorkspace)}
                      className={cn("w-12 h-6 rounded-full p-1 transition-colors", showWorkspace ? "bg-blue-600" : "bg-slate-700")}
                    >
                      <div className={cn("w-4 h-4 rounded-full bg-white transition-transform", showWorkspace ? "translate-x-6" : "translate-x-0")} />
                    </Button>
                  </div>

                  <div className="flex items-center justify-between p-3 rounded-lg bg-slate-900/50 border border-slate-800">
                    <div className="flex flex-col">
                      <span className="text-xs font-medium text-slate-300">Show Trajectory</span>
                      <span className="text-[10px] text-slate-500">Trace foot movement</span>
                    </div>
                    <Button 
                      variant="ghost" 
                      size="sm" 
                      onClick={() => setShowTrajectory(!showTrajectory)}
                      className={cn("w-12 h-6 rounded-full p-1 transition-colors", showTrajectory ? "bg-blue-600" : "bg-slate-700")}
                    >
                      <div className={cn("w-4 h-4 rounded-full bg-white transition-transform", showTrajectory ? "translate-x-6" : "translate-x-0")} />
                    </Button>
                  </div>

                  <Button 
                    variant="outline" 
                    size="sm" 
                    className="w-full bg-slate-900/50 border-slate-800 text-slate-400 hover:text-white"
                    onClick={() => setTrajectory([])}
                  >
                    Clear Trajectory Path
                  </Button>
                  
                  <div className="flex items-center justify-between p-3 rounded-lg bg-slate-900/50 border border-slate-800">
                    <div className="flex flex-col">
                      <span className="text-xs font-medium text-slate-300">Perspective View</span>
                      <span className="text-[10px] text-slate-500">3D-hybrid projection</span>
                    </div>
                    <Button 
                      variant="ghost" 
                      size="sm" 
                      onClick={() => setViewMode(viewMode === '2d' ? 'perspective' : '2d')}
                      className={cn("w-12 h-6 rounded-full p-1 transition-colors", viewMode === 'perspective' ? "bg-blue-600" : "bg-slate-700")}
                    >
                      <div className={cn("w-4 h-4 rounded-full bg-white transition-transform", viewMode === 'perspective' ? "translate-x-6" : "translate-x-0")} />
                    </Button>
                  </div>
                </div>
              </section>
            </TabsContent>
          </Tabs>
        </aside>

        {/* Middle: Visualization */}
        <div className="relative bg-[#0a0c10] overflow-hidden" ref={containerRef}>
          {/* Grid Background */}
          <div className="absolute inset-0 pointer-events-none opacity-[0.03]" 
            style={{ 
              backgroundImage: `radial-gradient(#fff 1px, transparent 1px)`, 
              backgroundSize: '20px 20px' 
            }} 
          />
          
          <svg 
            ref={svgRef}
            width="100%" 
            height="100%" 
            className="cursor-crosshair"
            onMouseMove={handleSvgMouseMove}
            onMouseUp={() => setDraggedJoint(null)}
            onMouseLeave={() => setDraggedJoint(null)}
            onClick={handleSvgClick}
          >
            <g transform={`translate(${center.x}, ${center.y}) ${viewMode === 'perspective' ? 'skewX(-10) scale(1, 0.9)' : ''}`}>
              {/* Angle Limit Sectors */}
              {/* Left: 90 to 270 CCW (Standard) -> 270 to 90 CCW (SVG) -> Left Side */}
              <path 
                d={`M 0 0 L 0 ${-params.l1} A ${params.l1} ${params.l1} 0 0 0 0 ${params.l1} Z`} 
                fill="rgba(59, 130, 246, 0.08)" 
                stroke="rgba(59, 130, 246, 0.3)" 
                strokeDasharray="4 2"
              />
              {/* Right: 90 to 270 CW (Standard) -> 270 to 90 CW (SVG) -> Right Side */}
              <path 
                d={`M ${params.d} 0 L ${params.d} ${-params.l2} A ${params.l2} ${params.l2} 0 0 1 ${params.d} ${params.l2} Z`} 
                fill="rgba(239, 68, 68, 0.08)" 
                stroke="rgba(239, 68, 68, 0.3)" 
                strokeDasharray="4 2"
              />

              {/* Workspace Visualization (Mesh/Area) */}
              {showWorkspace && workspacePoints.map((p, i) => (
                <rect 
                  key={i} 
                  x={p.x - 3} 
                  y={p.y - 3} 
                  width="6" 
                  height="6" 
                  fill="rgba(59, 130, 246, 0.15)" 
                  rx="1"
                  className="transition-opacity duration-500"
                />
              ))}

              {/* Trajectory */}
              {showTrajectory && trajectory.length > 1 && (
                <polyline
                  points={trajectory.map(p => `${p.x},${p.y}`).join(' ')}
                  fill="none"
                  stroke={COLORS.trajectory}
                  strokeWidth="2"
                  strokeLinecap="round"
                  strokeLinejoin="round"
                />
              )}

              {/* Target Indicator */}
              {targetPos && (
                <g transform={`translate(${targetPos.x}, ${targetPos.y})`}>
                  <circle r="12" fill="none" stroke={COLORS.target} strokeWidth="1" strokeDasharray="4 2" className="animate-spin-slow" />
                  <line x1="-8" y1="0" x2="8" y2="0" stroke={COLORS.target} strokeWidth="1" />
                  <line x1="0" y1="-8" x2="0" y2="8" stroke={COLORS.target} strokeWidth="1" />
                </g>
              )}

              {/* Mechanism Rods */}
              {currentState.valid && (
                <g>
                  {/* Ground Link */}
                  <line 
                    x1={currentState.j0.x} y1={currentState.j0.y} 
                    x2={currentState.j1.x} y2={currentState.j1.y} 
                    stroke={COLORS.ground} strokeWidth="6" strokeLinecap="round" 
                  />
                  
                  {/* Link 1 (Left Active) */}
                  <motion.line 
                    x1={currentState.j0.x} y1={currentState.j0.y} 
                    x2={currentState.j2.x} y2={currentState.j2.y} 
                    stroke={COLORS.l1} strokeWidth="8" strokeLinecap="round"
                  />
                  
                  {/* Link 2 (Right Active) */}
                  <motion.line 
                    x1={currentState.j1.x} y1={currentState.j1.y} 
                    x2={currentState.j3.x} y2={currentState.j3.y} 
                    stroke={COLORS.l2} strokeWidth="8" strokeLinecap="round"
                  />
                  
                  {/* Link 3 (Left Passive) */}
                  <motion.line 
                    x1={currentState.j2.x} y1={currentState.j2.y} 
                    x2={currentState.j4.x} y2={currentState.j4.y} 
                    stroke={COLORS.l3} strokeWidth="6" strokeLinecap="round"
                  />
                  
                  {/* Link 4 (Right Passive) */}
                  <motion.line 
                    x1={currentState.j3.x} y1={currentState.j3.y} 
                    x2={currentState.j4.x} y2={currentState.j4.y} 
                    stroke={COLORS.l4} strokeWidth="6" strokeLinecap="round"
                  />

                  {/* Contact Point Annotation */}
                  <g transform={`translate(${currentState.j4.x}, ${currentState.j4.y})`}>
                    <line y1="0" y2="40" stroke="#64748b" strokeWidth="1" strokeDasharray="4 4" />
                    <rect x="-40" y="40" width="80" height="2" fill="#64748b" opacity="0.3" />
                    <text y="55" textAnchor="middle" className="text-[8px] font-mono fill-slate-500 uppercase tracking-widest">
                      Ground Contact Plane
                    </text>
                  </g>

                  {/* Joints */}
                  {[currentState.j0, currentState.j1, currentState.j2, currentState.j3, currentState.j4].map((j, i) => (
                    <g 
                      key={i} 
                      transform={`translate(${j.x}, ${j.y})`}
                      onMouseDown={(e) => {
                        if (i >= 2) {
                          e.stopPropagation();
                          setDraggedJoint(i);
                        }
                      }}
                    >
                      <circle 
                        r={i >= 2 ? (i === 4 ? 10 : 8) : 6} 
                        fill={i === 4 ? COLORS.target : (i >= 2 ? COLORS.joint : COLORS.ground)} 
                        stroke={draggedJoint === i ? "#fff" : "#000"} 
                        strokeWidth={draggedJoint === i ? "3" : "2"} 
                        className={cn(i >= 2 ? "cursor-grab active:cursor-grabbing hover:scale-110 transition-transform" : "")}
                      />
                      <circle r="2" fill="#000" />
                      
                      {/* Joint Labels */}
                      <text 
                        y="-18" 
                        textAnchor="middle" 
                        className="text-[10px] font-mono fill-slate-400 font-bold select-none"
                      >
                        {i === 4 ? 'FOOT (J4)' : `J${i}`}
                      </text>
                      
                      {i >= 2 && draggedJoint === null && (
                        <text 
                          y="24" 
                          textAnchor="middle" 
                          className="text-[8px] font-mono fill-slate-500 font-bold select-none opacity-0 group-hover:opacity-100 transition-opacity"
                        >
                          DRAG
                        </text>
                      )}
                    </g>
                  ))}
                </g>
              )}

              {/* Error State */}
              {!currentState.valid && (
                <text x="0" y="0" textAnchor="middle" className="fill-red-500 font-bold text-sm uppercase tracking-widest">
                  Kinematic Singularity / Out of Range
                </text>
              )}
            </g>
          </svg>

          {/* Overlay Info */}
          <div className="absolute bottom-6 left-6 flex flex-col gap-2">
            <div className="bg-slate-900/80 backdrop-blur-md border border-slate-800 p-3 rounded-lg flex items-center gap-4">
              <div className="flex flex-col">
                <span className="text-[10px] text-slate-500 uppercase font-bold">End Effector</span>
                <span className="font-mono text-sm text-white">X: {currentState.j4.x.toFixed(2)} Y: {currentState.j4.y.toFixed(2)}</span>
              </div>
              <Separator orientation="vertical" className="h-8 bg-slate-700" />
              <div className="flex flex-col">
                <span className="text-[10px] text-slate-500 uppercase font-bold">Velocity</span>
                <span className="font-mono text-sm text-emerald-400">0.00 mm/s</span>
              </div>
            </div>
          </div>

          <div className="absolute top-6 right-6 flex flex-col gap-2">
             <div className="flex gap-2">
                <Badge className="bg-blue-500/20 text-blue-400 border-blue-500/30">L1: {params.l1}mm</Badge>
                <Badge className="bg-red-500/20 text-red-400 border-red-500/30">L2: {params.l2}mm</Badge>
                <Badge className="bg-emerald-500/20 text-emerald-400 border-emerald-500/30">L3: {params.l3}mm</Badge>
                <Badge className="bg-amber-500/20 text-amber-400 border-amber-500/30">L4: {params.l4}mm</Badge>
             </div>
          </div>
        </div>

        {/* Right Sidebar: Analysis */}
        <aside className="border-l border-slate-800 bg-[#11141b] p-6 overflow-y-auto custom-scrollbar space-y-8">
          <section className="space-y-4">
            <h3 className="text-xs font-bold uppercase tracking-widest text-slate-400 flex items-center gap-2">
              <Activity className="w-4 h-4 text-blue-500" />
              Joint Analysis
            </h3>
            
            <div className="space-y-3">
              {[
                { label: 'J0-J2 Angle', val: toDeg(theta1), color: 'text-blue-400' },
                { label: 'J1-J3 Angle', val: toDeg(theta2), color: 'text-red-400' },
                { label: 'J2-J4 Angle', val: toDeg(Math.atan2(currentState.j4.y - currentState.j2.y, currentState.j4.x - currentState.j2.x)), color: 'text-emerald-400' },
                { label: 'J3-J4 Angle', val: toDeg(Math.atan2(currentState.j4.y - currentState.j3.y, currentState.j4.x - currentState.j3.x)), color: 'text-amber-400' },
              ].map((item, i) => (
                <div key={i} className="flex items-center justify-between p-3 rounded-lg bg-slate-900/30 border border-slate-800/50">
                  <span className="text-xs text-slate-500 font-medium">{item.label}</span>
                  <span className={cn("font-mono text-sm font-bold", item.color)}>{item.val}°</span>
                </div>
              ))}
            </div>
          </section>

          <section className="space-y-4">
            <h3 className="text-xs font-bold uppercase tracking-widest text-slate-400 flex items-center gap-2">
              <Maximize2 className="w-4 h-4 text-purple-500" />
              Workspace
            </h3>
            <div className="aspect-square rounded-xl bg-slate-900/50 border border-slate-800 relative flex items-center justify-center overflow-hidden">
               <div className="absolute inset-0 opacity-20" 
                 style={{ 
                   backgroundImage: `radial-gradient(circle at center, #a855f7 0%, transparent 70%)`,
                 }} 
               />
               <div className="text-center z-10">
                  <p className="text-[10px] text-slate-500 uppercase font-bold tracking-widest mb-1">Reachability</p>
                  <p className="text-2xl font-mono text-white">{(params.l1 + params.l3).toFixed(0)}mm</p>
                  <p className="text-[10px] text-slate-400 mt-2 italic">Max radial extension</p>
               </div>
            </div>
          </section>

          <section className="space-y-4">
             <div className="p-4 rounded-xl bg-gradient-to-br from-slate-800 to-slate-900 border border-slate-700/50 space-y-3">
                <div className="flex items-center gap-2">
                   <div className="w-2 h-2 rounded-full bg-blue-500" />
                   <span className="text-xs font-bold text-white">VMC Engine v2.4</span>
                </div>
                <p className="text-[11px] text-slate-400 leading-relaxed">
                  Virtual Model Control allows mapping task-space forces to joint torques. This simulation visualizes the geometric constraints of the 5-bar linkage.
                </p>
                <Button variant="link" className="p-0 h-auto text-blue-400 text-[10px] uppercase font-bold tracking-widest hover:text-blue-300">
                  Read Documentation <ChevronRight className="w-3 h-3 ml-1" />
                </Button>
             </div>
          </section>
        </aside>
      </main>

      <style>{`
        .custom-scrollbar::-webkit-scrollbar {
          width: 4px;
        }
        .custom-scrollbar::-webkit-scrollbar-track {
          background: transparent;
        }
        .custom-scrollbar::-webkit-scrollbar-thumb {
          background: #1e293b;
          border-radius: 10px;
        }
        .custom-scrollbar::-webkit-scrollbar-thumb:hover {
          background: #334155;
        }
        @keyframes spin-slow {
          from { transform: rotate(0deg); }
          to { transform: rotate(360deg); }
        }
        .animate-spin-slow {
          animation: spin-slow 8s linear infinite;
        }
      `}</style>
    </div>
  );
}
