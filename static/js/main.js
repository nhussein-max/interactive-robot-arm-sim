// Robot Arm Simulation - Main JavaScript

class RobotArmSimulator {
    constructor() {
        // Get canvas elements
        this.topCanvas = document.getElementById('top-view-canvas');
        this.sideCanvas = document.getElementById('side-view-canvas');
        this.topCtx = this.topCanvas.getContext('2d');
        this.sideCtx = this.sideCanvas.getContext('2d');
        
        // Get slider elements
        this.baseSlider = document.getElementById('base-angle');
        this.shoulderSlider = document.getElementById('shoulder-angle');
        this.elbowSlider = document.getElementById('elbow-angle');
        this.wristSlider = document.getElementById('wrist-angle');
        
        // Get value display elements
        this.baseValue = document.getElementById('base-value');
        this.shoulderValue = document.getElementById('shoulder-value');
        this.elbowValue = document.getElementById('elbow-value');
        this.wristValue = document.getElementById('wrist-value');
        
        // Store current arm data
        this.armData = null;
        
        // Store view transform parameters for hit detection
        this.sideViewTransform = {
            centerX: 80,
            baseY: 320,
            scale: 300
        };
        
        // Mode: 'fk' (forward kinematics) or 'ik' (inverse kinematics)
        this.mode = 'fk';
        
        // IK state
        this.ikState = {
            targetJoint: 'tool',  // 'tool', 'wrist', 'elbow'
            activeView: 'top',    // 'top' or 'side'
            isDragging: false,
            dragStart: null,
            hoveredJoint: null,
            lockedJoints: {
                base: false,
                shoulder: false,
                elbow: false,
                wrist: false
            }
        };
        
        // Default configuration (will be loaded from server)
        this.config = {
            l_bs: 0.1333,
            l1: 0.425,
            l2: 0.39225,
            l3: 0.1267,
            l_wt: 0.0997,
            offset_z: 0.14
        };
        
        // Colors for arm segments
        this.colors = {
            base: '#667eea',
            upperArm: '#00d4ff',
            forearm: '#ffa500',
            wrist: '#ff4444',
            tool: '#333333',
            grid: 'rgba(100, 116, 139, 0.2)',
            axis: 'rgba(100, 116, 139, 0.5)',
            text: '#94a3b8',
            highlight: '#00d4ff'
        };
        
        // Initialize
        this.init();
    }
    
    async init() {
        // Set up high DPI canvas
        this.setupCanvas(this.topCanvas, this.topCtx);
        this.setupCanvas(this.sideCanvas, this.sideCtx);
        
        // Load configuration from server
        await this.loadConfig();
        
        // Add event listeners - use 'input' for immediate feedback
        this.baseSlider.addEventListener('input', () => this.onSliderChange());
        this.shoulderSlider.addEventListener('input', () => this.onSliderChange());
        this.elbowSlider.addEventListener('input', () => this.onSliderChange());
        this.wristSlider.addEventListener('input', () => this.onSliderChange());
        
        document.getElementById('reset-angles').addEventListener('click', () => this.resetAngles());
        
        // Mode toggle buttons
        document.getElementById('fk-mode-btn').addEventListener('click', () => this.setMode('fk'));
        document.getElementById('ik-mode-btn').addEventListener('click', () => this.setMode('ik'));
        
        // IK controls
        this.setupIKControls();
        
        // Reload config when page becomes visible (in case user changed settings)
        document.addEventListener('visibilitychange', () => {
            if (document.visibilityState === 'visible') {
                this.loadConfig().then(() => this.onSliderChange());
            }
        });
        
        // Initial calculation and draw
        this.onSliderChange();
    }
    
    setMode(mode) {
        this.mode = mode;
        
        // Update button states
        document.getElementById('fk-mode-btn').classList.toggle('active', mode === 'fk');
        document.getElementById('ik-mode-btn').classList.toggle('active', mode === 'ik');
        
        // Show/hide control panels
        document.getElementById('fk-controls').classList.toggle('hidden', mode !== 'fk');
        document.getElementById('ik-controls').classList.toggle('hidden', mode !== 'ik');
        
        // Update canvas cursors
        this.topCanvas.classList.toggle('ik-mode', mode === 'ik');
        this.sideCanvas.classList.toggle('ik-mode', mode === 'ik');
        
        // Update target inputs with current position
        if (mode === 'ik' && this.armData) {
            const tool = this.armData.joint_positions.tool;
            document.getElementById('target-x').value = tool.x.toFixed(3);
            document.getElementById('target-y').value = tool.y.toFixed(3);
            document.getElementById('target-z').value = tool.z.toFixed(3);
        }
        
        // Redraw
        this.drawTopView();
        this.drawSideView();
    }
    
    setupIKControls() {
        // Joint selection buttons
        document.querySelectorAll('.joint-btn').forEach(btn => {
            btn.addEventListener('click', () => {
                document.querySelectorAll('.joint-btn').forEach(b => b.classList.remove('active'));
                btn.classList.add('active');
                this.ikState.targetJoint = btn.dataset.joint;
                this.updateTargetInputsFromJoint();
            });
        });
        
        // View selection buttons
        document.querySelectorAll('.view-btn').forEach(btn => {
            btn.addEventListener('click', () => {
                document.querySelectorAll('.view-btn').forEach(b => b.classList.remove('active'));
                btn.classList.add('active');
                this.ikState.activeView = btn.dataset.view;
            });
        });
        
        // Apply IK button
        document.getElementById('apply-ik').addEventListener('click', () => this.applyIKFromInputs());
        
        // Reset IK button
        document.getElementById('reset-ik').addEventListener('click', () => this.resetAngles());
        
        // Joint lock checkboxes
        ['base', 'shoulder', 'elbow', 'wrist'].forEach(joint => {
            const checkbox = document.getElementById(`lock-${joint}`);
            if (checkbox) {
                checkbox.addEventListener('change', (e) => {
                    this.ikState.lockedJoints[joint] = e.target.checked;
                });
            }
        });
        
        // Canvas mouse events for dragging
        this.setupCanvasEvents(this.topCanvas, 'top');
        this.setupCanvasEvents(this.sideCanvas, 'side');
    }
    
    setupCanvasEvents(canvas, viewType) {
        const getMousePos = (e) => {
            const rect = canvas.getBoundingClientRect();
            const scaleX = 400 / rect.width;
            const scaleY = 400 / rect.height;
            return {
                x: (e.clientX - rect.left) * scaleX,
                y: (e.clientY - rect.top) * scaleY
            };
        };
        
        canvas.addEventListener('mousedown', (e) => {
            if (this.mode !== 'ik') return;
            
            const pos = getMousePos(e);
            const joint = this.findJointAtPosition(pos, viewType);
            
            if (joint) {
                this.ikState.isDragging = true;
                this.ikState.dragStart = pos;
                this.ikState.activeView = viewType;
                canvas.classList.add('dragging');
                
                // Select the joint being dragged
                this.ikState.targetJoint = joint;
                document.querySelectorAll('.joint-btn').forEach(b => {
                    b.classList.toggle('active', b.dataset.joint === joint);
                });
                
                // Update view selection
                document.querySelectorAll('.view-btn').forEach(b => {
                    b.classList.toggle('active', b.dataset.view === viewType);
                });
            }
        });
        
        // Double-click to lock/unlock joints
        canvas.addEventListener('dblclick', (e) => {
            if (this.mode !== 'ik') return;
            
            const pos = getMousePos(e);
            const joint = this.findJointAtPosition(pos, viewType);
            
            if (joint) {
                // Map joint name to lock name
                const lockMap = {
                    'base': 'base',
                    'shoulderPivot': 'shoulder',
                    'shoulder': 'elbow',  // "shoulder" position is actually end of upper arm = elbow joint
                    'elbow': 'wrist',     // "elbow" position is end of forearm = wrist joint  
                    'wrist': 'wrist',
                    'tool': 'wrist'
                };
                
                const lockName = lockMap[joint];
                if (lockName) {
                    // Toggle the lock
                    this.ikState.lockedJoints[lockName] = !this.ikState.lockedJoints[lockName];
                    
                    // Update the checkbox
                    const checkbox = document.getElementById(`lock-${lockName}`);
                    if (checkbox) {
                        checkbox.checked = this.ikState.lockedJoints[lockName];
                    }
                    
                    // Redraw to show lock state
                    this.drawTopView();
                    this.drawSideView();
                    
                    // Prevent drag from starting
                    this.ikState.isDragging = false;
                    canvas.classList.remove('dragging');
                }
            }
        });
        
        canvas.addEventListener('mousemove', (e) => {
            if (this.mode !== 'ik') return;
            
            const pos = getMousePos(e);
            
            if (this.ikState.isDragging && this.ikState.activeView === viewType) {
                this.handleDrag(pos, viewType);
            } else {
                // Hover detection
                const joint = this.findJointAtPosition(pos, viewType);
                this.ikState.hoveredJoint = joint;
                canvas.style.cursor = joint ? 'grab' : 'crosshair';
            }
        });
        
        canvas.addEventListener('mouseup', () => {
            if (this.ikState.isDragging) {
                this.ikState.isDragging = false;
                canvas.classList.remove('dragging');
                canvas.style.cursor = this.mode === 'ik' ? 'crosshair' : 'default';
            }
        });
        
        canvas.addEventListener('mouseleave', () => {
            if (this.ikState.isDragging) {
                this.ikState.isDragging = false;
                canvas.classList.remove('dragging');
            }
            this.ikState.hoveredJoint = null;
        });
    }
    
    findJointAtPosition(pos, viewType) {
        if (!this.armData) return null;
        
        const hitRadius = 15; // pixels
        const scale = 300;
        
        if (viewType === 'top') {
            const centerX = 200;
            const centerY = 200;
            
            // Check base circle first (for locking/rotating base)
            const baseDist = Math.sqrt((pos.x - centerX) ** 2 + (pos.y - centerY) ** 2);
            if (baseDist < 0.1333 * scale + 10 && baseDist > 0.1333 * scale - 15) {
                return 'base';
            }
            
            // Check shoulder pivot (base of blue limb)
            const baseTangent = this.armData.top_view.base_tangent;
            const pivotX = centerX + baseTangent.x * scale;
            const pivotY = centerY - baseTangent.y * scale;
            const pivotDist = Math.sqrt((pos.x - pivotX) ** 2 + (pos.y - pivotY) ** 2);
            if (pivotDist < hitRadius) {
                return 'shoulderPivot';
            }
            
            const joints = {
                tool: this.armData.top_view.wrist,
                elbow: this.armData.top_view.elbow,
                shoulder: this.armData.top_view.shoulder
            };
            
            for (const [name, joint] of Object.entries(joints)) {
                const jx = centerX + joint.x * scale;
                const jy = centerY - joint.y * scale;
                const dist = Math.sqrt((pos.x - jx) ** 2 + (pos.y - jy) ** 2);
                if (dist < hitRadius) return name;
            }
        } else {
            // Use stored transform from side view
            const { centerX, baseY, scale: sideScale } = this.sideViewTransform;
            
            // Check shoulder pivot (base of blue limb) - this is at (0, 0) in side view
            const pivotDist = Math.sqrt((pos.x - centerX) ** 2 + (pos.y - baseY) ** 2);
            if (pivotDist < hitRadius) {
                return 'shoulderPivot';
            }
            
            const joints = {
                tool: this.armData.side_view.tool,
                wrist: this.armData.side_view.wrist,
                elbow: this.armData.side_view.elbow,
                shoulder: this.armData.side_view.shoulder
            };
            
            for (const [name, joint] of Object.entries(joints)) {
                const jx = centerX + joint.r * sideScale;
                const jy = baseY - joint.z * sideScale;
                const dist = Math.sqrt((pos.x - jx) ** 2 + (pos.y - jy) ** 2);
                if (dist < hitRadius) return name;
            }
        }
        
        return null;
    }
    
    handleDrag(pos, viewType) {
        const scale = 300;
        let targetX, targetY, targetZ;
        
        // Get the current position of the joint being dragged
        const joint = this.ikState.targetJoint;
        let currentJointPos = null;
        if (this.armData) {
            if (joint === 'elbow') {
                currentJointPos = this.armData.joint_positions.elbow;
            } else if (joint === 'shoulder') {
                currentJointPos = this.armData.joint_positions.shoulder;
            } else if (joint === 'wrist') {
                currentJointPos = this.armData.joint_positions.wrist;
            } else {
                currentJointPos = this.armData.joint_positions.tool;
            }
        }
        
        if (viewType === 'top') {
            const centerX = 200;
            const centerY = 200;
            
            // Convert canvas position to world coordinates
            targetX = (pos.x - centerX) / scale;
            targetY = (centerY - pos.y) / scale;
            
            // Keep current Z of the dragged joint
            targetZ = currentJointPos ? currentJointPos.z : 0.2;
        } else {
            // Use stored transform from side view
            const { centerX, baseY, scale: sideScale } = this.sideViewTransform;
            
            // Convert canvas position to world coordinates (r, z)
            const r = (pos.x - centerX) / sideScale;
            targetZ = (baseY - pos.y) / sideScale;
            
            // Hard limit: don't allow Z to go below the minimum visible area
            // The bottom of the visible frame is at baseY, which corresponds to Z = 0
            // Add a small margin (Z >= -0.25) to keep the arm visible
            const minZ = -0.25;
            if (targetZ < minZ) {
                targetZ = minZ;
            }
            
            // Calculate X, Y from r while maintaining current base angle
            // Base angle doesn't change in side view
            const baseAngle = parseFloat(this.baseSlider.value) * Math.PI / 180;
            const lineAngle = Math.PI / 2 + baseAngle;
            targetX = this.config.l_bs * Math.cos(baseAngle) + r * Math.cos(lineAngle);
            targetY = this.config.l_bs * Math.sin(baseAngle) + r * Math.sin(lineAngle);
        }
        
        // Update target inputs
        document.getElementById('target-x').value = targetX.toFixed(3);
        document.getElementById('target-y').value = targetY.toFixed(3);
        document.getElementById('target-z').value = targetZ.toFixed(3);
        
        // Solve IK with the view type
        this.solveIK(targetX, targetY, targetZ, viewType);
    }
    
    applyIKFromInputs() {
        const x = parseFloat(document.getElementById('target-x').value);
        const y = parseFloat(document.getElementById('target-y').value);
        const z = parseFloat(document.getElementById('target-z').value);
        
        // Apply from inputs uses the selected view mode
        this.solveIK(x, y, z, this.ikState.activeView);
    }
    
    updateTargetInputsFromJoint() {
        if (!this.armData) return;
        
        const joint = this.ikState.targetJoint;
        let pos;
        
        if (joint === 'tool') {
            pos = this.armData.joint_positions.tool;
        } else if (joint === 'wrist') {
            pos = this.armData.joint_positions.wrist;
        } else if (joint === 'elbow') {
            pos = this.armData.joint_positions.elbow;
        } else if (joint === 'shoulder') {
            pos = this.armData.joint_positions.shoulder;
        } else if (joint === 'shoulderPivot') {
            pos = this.armData.joint_positions.base_tangent;
        }
        
        if (pos) {
            document.getElementById('target-x').value = pos.x.toFixed(3);
            document.getElementById('target-y').value = pos.y.toFixed(3);
            document.getElementById('target-z').value = (pos.z || 0).toFixed(3);
        }
    }
    
    solveIK(targetX, targetY, targetZ, viewType = 'top') {
        const { l_bs, l1, l2, l3, offset_z } = this.config;
        const locks = this.ikState.lockedJoints;
        const joint = this.ikState.targetJoint;
        
        // Get current values
        const currentBase = parseFloat(this.baseSlider.value);
        const currentShoulder = parseFloat(this.shoulderSlider.value);
        const currentElbow = parseFloat(this.elbowSlider.value);
        const currentWrist = parseFloat(this.wristSlider.value);
        
        let newBase = currentBase;
        let newShoulder = currentShoulder;
        let newElbow = currentElbow;
        let newWrist = currentWrist;
        
        if (viewType === 'top') {
            // TOP VIEW: Only rotate the base, don't change other angles
            if (!locks.base) {
                // Calculate base angle to point toward the target
                const baseAngle = this.calculateBaseAngle(targetX, targetY, l_bs);
                newBase = baseAngle * 180 / Math.PI;
            }
        } else {
            // SIDE VIEW: Adjust shoulder, elbow, wrist based on which joint is targeted
            // Base never changes in side view
            
            // Calculate r (radial distance in the arm's plane)
            const baseRad = currentBase * Math.PI / 180;
            const cx = l_bs * Math.cos(baseRad);
            const cy = l_bs * Math.sin(baseRad);
            const lineAngle = Math.PI / 2 + baseRad;
            const dx = targetX - cx;
            const dy = targetY - cy;
            const r = dx * Math.cos(lineAngle) + dy * Math.sin(lineAngle);
            
            // Adjust Z for tool offset if targeting tool
            const z = joint === 'tool' ? targetZ + offset_z : targetZ;
            
            if (joint === 'shoulder' || joint === 'shoulderPivot') {
                // Dragging shoulder pivot - only change shoulder angle
                if (!locks.shoulder) {
                    const dist = Math.sqrt(r * r + z * z);
                    if (dist > 0) {
                        newShoulder = Math.atan2(z, r) * 180 / Math.PI;
                    }
                }
            } else if (joint === 'elbow') {
                // Dragging elbow - change shoulder to position elbow at target
                if (!locks.shoulder) {
                    const dist = Math.sqrt(r * r + z * z);
                    if (dist > 0) {
                        // Elbow is at end of l1, so shoulder points toward target
                        newShoulder = Math.atan2(z, r) * 180 / Math.PI;
                    }
                }
            } else {
                // Dragging wrist or tool - full IK solve
                const result = this.solve2LinkIK(Math.max(0, r), z, l1, l2, l3, joint, locks);
                
                if (result) {
                    if (!locks.shoulder) newShoulder = result.shoulder;
                    if (!locks.elbow) newElbow = result.elbow;
                    if (!locks.wrist) newWrist = result.wrist;
                }
            }
        }
        
        // Clamp angles to valid ranges
        newBase = Math.max(-180, Math.min(180, newBase));
        newShoulder = Math.max(0, Math.min(180, newShoulder));
        newElbow = Math.max(-180, Math.min(180, newElbow));
        newWrist = Math.max(-180, Math.min(180, newWrist));
        
        // Update sliders
        this.baseSlider.value = newBase;
        this.shoulderSlider.value = newShoulder;
        this.elbowSlider.value = newElbow;
        this.wristSlider.value = newWrist;
        
        // Trigger update
        this.onSliderChange();
    }
    
    calculateBaseAngle(x, y, a) {
        // Calculate the base angle to reach point (x, y) considering the shoulder offset circle
        // This finds the tangent point on a circle of radius 'a' centered at origin
        
        const distSq = x * x + y * y;
        const dist = Math.sqrt(distSq);
        
        if (dist < a) {
            // Target is inside the base circle - can't reach
            return Math.atan2(y, x);
        }
        
        // Calculate tangent angle
        // The tangent point is where a line from (x,y) touches the circle
        const theta = Math.atan2(y, x);
        const alpha = Math.acos(a / dist);
        
        // Choose the tangent that points "outward" toward the target
        return theta - alpha;
    }
    
    solve2LinkIK(r, z, l1, l2, l3, targetType, locks = {}) {
        // Solve inverse kinematics for a 3-link arm in the r-z plane
        // Returns shoulder, elbow, and wrist angles in degrees
        // Respects locked joints by using their current angles
        
        const currentShoulder = parseFloat(this.shoulderSlider.value) * Math.PI / 180;
        const currentElbow = parseFloat(this.elbowSlider.value) * Math.PI / 180;
        const currentWrist = parseFloat(this.wristSlider.value) * Math.PI / 180;
        
        // If elbow is locked, we need a different approach
        if (locks.elbow) {
            // With locked elbow, the arm has a fixed shape
            // We can only rotate the shoulder to reach the target
            const elbowAngle = Math.PI - currentElbow;
            
            // Calculate the effective reach with this elbow angle
            // The wrist position relative to shoulder is determined by shoulder angle
            
            // Effective target for wrist
            let wristR = r, wristZ = z;
            if (targetType === 'tool') {
                wristR = r - l3;
            }
            
            // For locked elbow, find shoulder angle that gets closest to target
            // Using law of cosines for the triangle formed
            const effectiveLength = Math.sqrt(l1*l1 + l2*l2 - 2*l1*l2*Math.cos(elbowAngle));
            const dist = Math.sqrt(wristR * wristR + wristZ * wristZ);
            
            if (dist > effectiveLength + 0.01) {
                // Can't reach - return stretched position
                const angle = Math.atan2(wristZ, wristR);
                return {
                    shoulder: angle * 180 / Math.PI,
                    elbow: currentElbow * 180 / Math.PI,
                    wrist: 0
                };
            }
            
            const angleToTarget = Math.atan2(wristZ, wristR);
            // Angle offset within the arm due to bent elbow
            const internalAngle = Math.asin(l2 * Math.sin(elbowAngle) / effectiveLength);
            const shoulderAngle = angleToTarget + internalAngle;
            
            // Calculate wrist angle
            const armAngle = shoulderAngle - (Math.PI - elbowAngle);
            const wristAngle = locks.wrist ? currentWrist : -armAngle;
            
            return {
                shoulder: shoulderAngle * 180 / Math.PI,
                elbow: currentElbow * 180 / Math.PI,
                wrist: wristAngle * 180 / Math.PI
            };
        }
        
        // If shoulder is locked, solve for elbow to reach target
        if (locks.shoulder) {
            // With locked shoulder, we rotate elbow to reach
            // Calculate where the elbow joint is
            const elbowX = l1 * Math.cos(currentShoulder);
            const elbowZ = l1 * Math.sin(currentShoulder);
            
            // Effective target for wrist
            let wristR = r, wristZ = z;
            if (targetType === 'tool') {
                wristR = r - l3;
            }
            
            // Distance from elbow to target
            const dx = wristR - elbowX;
            const dz = wristZ - elbowZ;
            const dist = Math.sqrt(dx * dx + dz * dz);
            
            if (dist > l2 + 0.01) {
                // Can't reach - extend fully
                const angle = Math.atan2(dz, dx);
                return {
                    shoulder: currentShoulder * 180 / Math.PI,
                    elbow: (currentShoulder - angle) * 180 / Math.PI,
                    wrist: 0
                };
            }
            
            // Elbow angle to reach target
            const angleToTarget = Math.atan2(dz, dx);
            const elbowAngle = currentShoulder - angleToTarget;
            
            // Wrist angle
            const armAngle = angleToTarget;
            const wristAngle = locks.wrist ? currentWrist : -armAngle;
            
            return {
                shoulder: currentShoulder * 180 / Math.PI,
                elbow: elbowAngle * 180 / Math.PI,
                wrist: wristAngle * 180 / Math.PI
            };
        }
        
        // Standard 2-link IK (no locks on shoulder/elbow)
        // Effective target for the wrist (end of l2)
        let wristR, wristZ;
        
        if (targetType === 'tool') {
            // Tool is at the end of l3, pointing down from wrist
            // Assume wrist segment is horizontal for simplicity
            wristR = r - l3;
            wristZ = z;
        } else {
            wristR = r;
            wristZ = z;
        }
        
        // 2-link IK for shoulder (l1) and elbow (l2) to reach wrist position
        const dist = Math.sqrt(wristR * wristR + wristZ * wristZ);
        
        // Check reachability
        if (dist > l1 + l2) {
            // Target too far - extend arm fully
            const angle = Math.atan2(wristZ, wristR);
            return {
                shoulder: angle * 180 / Math.PI,
                elbow: 0,
                wrist: 0
            };
        }
        
        if (dist < Math.abs(l1 - l2)) {
            // Target too close
            return null;
        }
        
        // Law of cosines to find elbow angle
        const cosElbow = (l1 * l1 + l2 * l2 - dist * dist) / (2 * l1 * l2);
        const elbowAngle = Math.acos(Math.max(-1, Math.min(1, cosElbow)));
        
        // Angle to target
        const angleToTarget = Math.atan2(wristZ, wristR);
        
        // Angle offset due to arm geometry
        const cosOffset = (l1 * l1 + dist * dist - l2 * l2) / (2 * l1 * dist);
        const offsetAngle = Math.acos(Math.max(-1, Math.min(1, cosOffset)));
        
        const shoulderAngle = angleToTarget + offsetAngle;
        
        // Calculate wrist angle to keep end effector at desired orientation
        // For now, calculate based on making the wrist segment horizontal
        const armAngle = shoulderAngle - (Math.PI - elbowAngle);
        let wristAngle = locks.wrist ? currentWrist : -armAngle; // To make wrist horizontal
        
        // Convert to our angle convention (relative angles)
        return {
            shoulder: shoulderAngle * 180 / Math.PI,
            elbow: (Math.PI - elbowAngle) * 180 / Math.PI,
            wrist: wristAngle * 180 / Math.PI
        };
    }
    
    async loadConfig() {
        try {
            const response = await fetch('/api/config');
            this.config = await response.json();
        } catch (error) {
            console.error('Failed to load config, using defaults:', error);
        }
    }
    
    setupCanvas(canvas, ctx) {
        // Get the display size
        const rect = canvas.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        
        // Set the canvas size in pixels
        canvas.width = 400 * dpr;
        canvas.height = 400 * dpr;
        
        // Scale the context for high DPI
        ctx.scale(dpr, dpr);
    }
    
    // Calculate arm positions locally in JavaScript for instant feedback
    calculateArmPositions(baseAngle, shoulderAngle, elbowAngle, wristAngle) {
        const { l_bs, l1, l2, l3, offset_z } = this.config;
        
        // Convert to radians
        const baseRad = baseAngle * Math.PI / 180;
        const shoulderRad = shoulderAngle * Math.PI / 180;
        const elbowRad = elbowAngle * Math.PI / 180;
        const wristRad = wristAngle * Math.PI / 180;
        
        // Line angle for top view (perpendicular to base)
        const lineAngle = Math.PI / 2 + baseRad;
        
        // Base tangent point
        const cx = l_bs * Math.cos(baseRad);
        const cy = l_bs * Math.sin(baseRad);
        
        // Shoulder joint position
        const x1_top = cx + l1 * Math.cos(shoulderRad) * Math.cos(lineAngle);
        const y1_top = cy + l1 * Math.cos(shoulderRad) * Math.sin(lineAngle);
        const z1 = l1 * Math.sin(shoulderRad);
        
        // Elbow joint position
        const elbowCombined = shoulderRad - elbowRad;
        const x2_top = x1_top + l2 * Math.cos(elbowCombined) * Math.cos(lineAngle);
        const y2_top = y1_top + l2 * Math.cos(elbowCombined) * Math.sin(lineAngle);
        const z2 = z1 + l2 * Math.sin(elbowCombined);
        
        // Wrist/Tool position
        const wristCombined = elbowCombined - wristRad;
        const x3_top = x2_top + l3 * Math.cos(wristCombined) * Math.cos(lineAngle);
        const y3_top = y2_top + l3 * Math.cos(wristCombined) * Math.sin(lineAngle);
        const z3 = z2 + l3 * Math.sin(wristCombined);
        
        // Side view positions (r, z plane)
        const r1 = l1 * Math.cos(shoulderRad);
        const r2 = r1 + l2 * Math.cos(elbowCombined);
        const r3 = r2 + l3 * Math.cos(wristCombined);
        
        // Distances
        const distanceXY = Math.sqrt(x3_top * x3_top + y3_top * y3_top);
        const toolZ = z3 - offset_z;
        const distanceXYZ = Math.sqrt(x3_top * x3_top + y3_top * y3_top + toolZ * toolZ);
        
        return {
            top_view: {
                base: { x: 0, y: 0 },
                base_tangent: { x: cx, y: cy },
                shoulder: { x: x1_top, y: y1_top },
                elbow: { x: x2_top, y: y2_top },
                wrist: { x: x3_top, y: y3_top }
            },
            side_view: {
                base: { r: 0, z: 0 },
                shoulder: { r: r1, z: z1 },
                elbow: { r: r2, z: z2 },
                wrist: { r: r3, z: z3 },
                tool: { r: r3, z: toolZ }
            },
            angles: {
                base: baseAngle,
                shoulder: shoulderAngle,
                elbow: elbowAngle,
                wrist: wristAngle
            },
            distances: {
                x: parseFloat(x3_top.toFixed(4)),
                y: parseFloat(y3_top.toFixed(4)),
                z: parseFloat(toolZ.toFixed(4)),
                r: parseFloat(distanceXY.toFixed(4)),
                total: parseFloat(distanceXYZ.toFixed(4))
            },
            joint_positions: {
                base_tangent: { x: parseFloat(cx.toFixed(4)), y: parseFloat(cy.toFixed(4)), z: 0 },
                shoulder: { x: parseFloat(x1_top.toFixed(4)), y: parseFloat(y1_top.toFixed(4)), z: parseFloat(z1.toFixed(4)) },
                elbow: { x: parseFloat(x2_top.toFixed(4)), y: parseFloat(y2_top.toFixed(4)), z: parseFloat(z2.toFixed(4)) },
                wrist: { x: parseFloat(x3_top.toFixed(4)), y: parseFloat(y3_top.toFixed(4)), z: parseFloat(z3.toFixed(4)) },
                tool: { x: parseFloat(x3_top.toFixed(4)), y: parseFloat(y3_top.toFixed(4)), z: parseFloat(toolZ.toFixed(4)) }
            }
        };
    }
    
    onSliderChange() {
        // Update displayed values
        this.baseValue.textContent = this.baseSlider.value;
        this.shoulderValue.textContent = this.shoulderSlider.value;
        this.elbowValue.textContent = this.elbowSlider.value;
        this.wristValue.textContent = this.wristSlider.value;
        
        // Get angles
        const baseAngle = parseFloat(this.baseSlider.value);
        const shoulderAngle = parseFloat(this.shoulderSlider.value);
        const elbowAngle = parseFloat(this.elbowSlider.value);
        const wristAngle = parseFloat(this.wristSlider.value);
        
        // Calculate positions locally for instant feedback
        this.armData = this.calculateArmPositions(baseAngle, shoulderAngle, elbowAngle, wristAngle);
        
        // Update displays immediately
        this.updateInfoPanel();
        this.drawTopView();
        this.drawSideView();
    }
    
    updateInfoPanel() {
        const data = this.armData;
        
        // Update angle info
        document.getElementById('info-base').textContent = `${data.angles.base.toFixed(1)}°`;
        document.getElementById('info-shoulder').textContent = `${data.angles.shoulder.toFixed(1)}°`;
        document.getElementById('info-elbow').textContent = `${data.angles.elbow.toFixed(1)}°`;
        document.getElementById('info-wrist').textContent = `${data.angles.wrist.toFixed(1)}°`;
        
        // Update distance info
        document.getElementById('info-x').textContent = `${data.distances.x.toFixed(4)} m`;
        document.getElementById('info-y').textContent = `${data.distances.y.toFixed(4)} m`;
        document.getElementById('info-z').textContent = `${data.distances.z.toFixed(4)} m`;
        document.getElementById('info-r').textContent = `${data.distances.r.toFixed(4)} m`;
        document.getElementById('info-total').textContent = `${data.distances.total.toFixed(4)} m`;
        
        // Update tool position
        const tool = data.joint_positions.tool;
        document.getElementById('info-tool-pos').textContent = 
            `(${tool.x.toFixed(4)}, ${tool.y.toFixed(4)}, ${tool.z.toFixed(4)})`;
    }
    
    drawTopView() {
        const ctx = this.topCtx;
        const width = 400;
        const height = 400;
        const centerX = width / 2;
        const centerY = height / 2;
        const scale = 300; // pixels per meter
        
        // Clear canvas
        ctx.clearRect(0, 0, width, height);
        
        // Draw grid
        this.drawGrid(ctx, width, height, centerX, centerY, scale);
        
        // Draw axes
        this.drawAxes(ctx, width, height, centerX, centerY, '+X', '+Y');
        
        const data = this.armData;
        if (!data) return;
        
        const topView = data.top_view;
        
        // Transform coordinates (flip Y for canvas)
        const transform = (point) => ({
            x: centerX + point.x * scale,
            y: centerY - point.y * scale
        });
        
        const base = transform(topView.base);
        const baseTangent = transform(topView.base_tangent);
        const shoulder = transform(topView.shoulder);
        const elbow = transform(topView.elbow);
        const wrist = transform(topView.wrist);
        
        // Draw base circle
        ctx.beginPath();
        ctx.arc(centerX, centerY, 0.1333 * scale, 0, Math.PI * 2);
        ctx.strokeStyle = this.colors.base;
        ctx.lineWidth = 2;
        ctx.stroke();
        
        // Draw base radius line
        ctx.beginPath();
        ctx.moveTo(base.x, base.y);
        ctx.lineTo(baseTangent.x, baseTangent.y);
        ctx.strokeStyle = this.colors.base;
        ctx.lineWidth = 2;
        ctx.stroke();
        
        // Draw upper arm
        ctx.beginPath();
        ctx.moveTo(baseTangent.x, baseTangent.y);
        ctx.lineTo(shoulder.x, shoulder.y);
        ctx.strokeStyle = this.colors.upperArm;
        ctx.lineWidth = 8;
        ctx.lineCap = 'round';
        ctx.stroke();
        
        // Draw forearm
        ctx.beginPath();
        ctx.moveTo(shoulder.x, shoulder.y);
        ctx.lineTo(elbow.x, elbow.y);
        ctx.strokeStyle = this.colors.forearm;
        ctx.lineWidth = 6;
        ctx.stroke();
        
        // Draw wrist
        ctx.beginPath();
        ctx.moveTo(elbow.x, elbow.y);
        ctx.lineTo(wrist.x, wrist.y);
        ctx.strokeStyle = this.colors.wrist;
        ctx.lineWidth = 4;
        ctx.stroke();
        
        // Draw joints
        this.drawJoint(ctx, baseTangent.x, baseTangent.y, 6, this.colors.base);
        this.drawJoint(ctx, shoulder.x, shoulder.y, 6, this.colors.upperArm);
        this.drawJoint(ctx, elbow.x, elbow.y, 6, this.colors.forearm);
        this.drawJoint(ctx, wrist.x, wrist.y, 8, this.colors.wrist);
        
        // Draw end effector marker
        ctx.beginPath();
        ctx.arc(wrist.x, wrist.y, 12, 0, Math.PI * 2);
        ctx.strokeStyle = '#10b981';
        ctx.lineWidth = 2;
        ctx.stroke();
        
        // In IK mode, draw larger draggable indicators
        if (this.mode === 'ik') {
            // Base lock indicator (on the circle)
            this.drawBaseLockIndicator(ctx, centerX, centerY, 0.1333 * scale);
            // Shoulder pivot (base of blue limb) - controls shoulder angle
            this.drawDraggableIndicator(ctx, baseTangent.x, baseTangent.y, 'shoulderPivot');
            // End of upper arm - controls elbow angle
            this.drawDraggableIndicator(ctx, shoulder.x, shoulder.y, 'shoulder');
            // End of forearm - controls wrist angle
            this.drawDraggableIndicator(ctx, elbow.x, elbow.y, 'elbow');
            // Tool/end effector
            this.drawDraggableIndicator(ctx, wrist.x, wrist.y, 'tool');
        }
        
        // Draw coordinate arrows and labels
        this.drawDistanceArrow(ctx, centerX, wrist.y, wrist.x, wrist.y, 
            `x=${data.distances.x.toFixed(3)}m`, true);
        this.drawDistanceArrow(ctx, wrist.x, centerY, wrist.x, wrist.y, 
            `y=${data.distances.y.toFixed(3)}m`, false);
        
        // Draw base angle arc
        if (data.angles.base !== 0) {
            const angleRad = data.angles.base * Math.PI / 180;
            ctx.beginPath();
            ctx.arc(centerX, centerY, 40, -Math.PI/2, -Math.PI/2 + angleRad, angleRad < 0);
            ctx.strokeStyle = this.colors.highlight;
            ctx.lineWidth = 2;
            ctx.stroke();
            
            // Angle label
            const labelAngle = -Math.PI/2 + angleRad/2;
            const labelX = centerX + 55 * Math.cos(labelAngle);
            const labelY = centerY + 55 * Math.sin(labelAngle);
            ctx.fillStyle = this.colors.highlight;
            ctx.font = '11px Arial';
            ctx.fillText(`${data.angles.base.toFixed(1)}°`, labelX - 15, labelY + 4);
        }
    }
    
    drawSideView() {
        const ctx = this.sideCtx;
        const width = 400;
        const height = 400;
        const centerX = 80;
        const baseY = height - 80;  // Fixed position
        const scale = 300;  // Fixed scale
        
        // Store transform for hit detection
        this.sideViewTransform = { centerX, baseY, scale };
        
        const data = this.armData;
        
        // Clear canvas
        ctx.clearRect(0, 0, width, height);
        
        // Draw grid
        ctx.strokeStyle = this.colors.grid;
        ctx.lineWidth = 1;
        for (let i = 0; i <= width; i += 40) {
            ctx.beginPath();
            ctx.moveTo(i, 0);
            ctx.lineTo(i, height);
            ctx.stroke();
        }
        for (let i = 0; i <= height; i += 40) {
            ctx.beginPath();
            ctx.moveTo(0, i);
            ctx.lineTo(width, i);
            ctx.stroke();
        }
        
        // Draw axes
        ctx.strokeStyle = this.colors.axis;
        ctx.lineWidth = 2;
        
        // R axis (horizontal)
        ctx.beginPath();
        ctx.moveTo(0, baseY);
        ctx.lineTo(width, baseY);
        ctx.stroke();
        
        // Z axis (vertical)  
        ctx.beginPath();
        ctx.moveTo(centerX, 0);
        ctx.lineTo(centerX, height);
        ctx.stroke();
        
        // Axis labels
        ctx.fillStyle = this.colors.text;
        ctx.font = '12px Arial';
        ctx.fillText('+R', width - 25, baseY + 20);
        ctx.fillText('+Z', centerX + 10, 20);
        
        // Draw limit line (minimum Z = -0.25)
        const limitY = baseY - (-0.25) * scale;  // -0.25 in world coords
        if (limitY < height) {
            ctx.strokeStyle = 'rgba(239, 68, 68, 0.3)';
            ctx.lineWidth = 1;
            ctx.setLineDash([5, 5]);
            ctx.beginPath();
            ctx.moveTo(0, limitY);
            ctx.lineTo(width, limitY);
            ctx.stroke();
            ctx.setLineDash([]);
            
            ctx.fillStyle = 'rgba(239, 68, 68, 0.5)';
            ctx.font = '10px Arial';
            ctx.fillText('limit', width - 30, limitY - 5);
        }
        
        if (!data) return;
        
        const sideView = data.side_view;
        
        // Transform coordinates
        const transform = (point) => ({
            x: centerX + point.r * scale,
            y: baseY - point.z * scale
        });
        
        const base = transform(sideView.base);
        const shoulder = transform(sideView.shoulder);
        const elbow = transform(sideView.elbow);
        const wrist = transform(sideView.wrist);
        const tool = transform(sideView.tool);
        
        // Draw upper arm
        ctx.beginPath();
        ctx.moveTo(base.x, base.y);
        ctx.lineTo(shoulder.x, shoulder.y);
        ctx.strokeStyle = this.colors.upperArm;
        ctx.lineWidth = 8;
        ctx.lineCap = 'round';
        ctx.stroke();
        
        // Draw forearm
        ctx.beginPath();
        ctx.moveTo(shoulder.x, shoulder.y);
        ctx.lineTo(elbow.x, elbow.y);
        ctx.strokeStyle = this.colors.forearm;
        ctx.lineWidth = 6;
        ctx.stroke();
        
        // Draw wrist segment
        ctx.beginPath();
        ctx.moveTo(elbow.x, elbow.y);
        ctx.lineTo(wrist.x, wrist.y);
        ctx.strokeStyle = this.colors.wrist;
        ctx.lineWidth = 4;
        ctx.stroke();
        
        // Draw tool
        ctx.beginPath();
        ctx.moveTo(wrist.x, wrist.y);
        ctx.lineTo(tool.x, tool.y);
        ctx.strokeStyle = this.colors.tool;
        ctx.lineWidth = 3;
        ctx.stroke();
        
        // Draw tool tip
        ctx.beginPath();
        ctx.arc(tool.x, tool.y, 5, 0, Math.PI * 2);
        ctx.fillStyle = this.colors.tool;
        ctx.fill();
        
        // Draw joints
        this.drawJoint(ctx, base.x, base.y, 6, this.colors.base);
        this.drawJoint(ctx, shoulder.x, shoulder.y, 6, this.colors.upperArm);
        this.drawJoint(ctx, elbow.x, elbow.y, 6, this.colors.forearm);
        this.drawJoint(ctx, wrist.x, wrist.y, 6, this.colors.wrist);
        
        // Draw angle annotations
        const angles = data.angles;
        
        // Shoulder angle arc
        if (angles.shoulder !== 0) {
            ctx.beginPath();
            ctx.arc(base.x, base.y, 30, 0, -angles.shoulder * Math.PI / 180, true);
            ctx.strokeStyle = this.colors.highlight;
            ctx.lineWidth = 2;
            ctx.stroke();
            ctx.fillStyle = this.colors.highlight;
            ctx.font = '10px Arial';
            ctx.fillText(`${angles.shoulder.toFixed(0)}°`, base.x + 35, base.y - 10);
        }
        
        // Draw distance arrows
        // R distance
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = 'rgba(0, 212, 255, 0.5)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(tool.x, tool.y);
        ctx.lineTo(tool.x, baseY);
        ctx.stroke();
        ctx.beginPath();
        ctx.moveTo(centerX, tool.y);
        ctx.lineTo(tool.x, tool.y);
        ctx.stroke();
        ctx.setLineDash([]);
        
        // R label
        ctx.fillStyle = this.colors.text;
        ctx.font = '11px Arial';
        const rMid = (centerX + tool.x) / 2;
        ctx.fillText(`r=${data.distances.r.toFixed(3)}m`, rMid - 30, baseY + 15);
        
        // Z label
        const zMid = (baseY + tool.y) / 2;
        ctx.fillText(`z=${data.distances.z.toFixed(3)}m`, tool.x + 5, zMid);
        
        // In IK mode, draw larger draggable indicators
        if (this.mode === 'ik') {
            // Shoulder pivot (base of blue limb) - controls shoulder angle
            this.drawDraggableIndicator(ctx, base.x, base.y, 'shoulderPivot');
            // End of upper arm - controls elbow angle
            this.drawDraggableIndicator(ctx, shoulder.x, shoulder.y, 'shoulder');
            // End of forearm - controls wrist angle  
            this.drawDraggableIndicator(ctx, elbow.x, elbow.y, 'elbow');
            // Wrist end
            this.drawDraggableIndicator(ctx, wrist.x, wrist.y, 'wrist');
            // Tool tip
            this.drawDraggableIndicator(ctx, tool.x, tool.y, 'tool');
        }
    }
    
    drawBaseLockIndicator(ctx, centerX, centerY, radius) {
        const isLocked = this.ikState.lockedJoints.base;
        const isHovered = this.ikState.hoveredJoint === 'base';
        
        if (isLocked) {
            // Draw lock indicator on the base circle
            ctx.beginPath();
            ctx.arc(centerX, centerY, radius, 0, Math.PI * 2);
            ctx.strokeStyle = '#f59e0b';
            ctx.lineWidth = 3;
            ctx.stroke();
            
            // Lock icon at top of circle
            const iconX = centerX;
            const iconY = centerY - radius - 5;
            ctx.fillStyle = '#f59e0b';
            ctx.font = '14px Arial';
            ctx.textAlign = 'center';
            ctx.fillText('🔒', iconX, iconY);
        } else if (isHovered) {
            ctx.beginPath();
            ctx.arc(centerX, centerY, radius + 3, 0, Math.PI * 2);
            ctx.strokeStyle = 'rgba(255, 255, 255, 0.3)';
            ctx.lineWidth = 2;
            ctx.setLineDash([5, 5]);
            ctx.stroke();
            ctx.setLineDash([]);
        }
    }
    
    drawDraggableIndicator(ctx, x, y, jointName) {
        const isSelected = this.ikState.targetJoint === jointName;
        const isHovered = this.ikState.hoveredJoint === jointName;
        
        // Map joint name to the angle it controls
        const lockMap = {
            'base': 'base',
            'shoulderPivot': 'shoulder',  // Base of blue limb controls shoulder angle
            'shoulder': 'elbow',          // End of blue limb controls elbow angle
            'elbow': 'wrist',             // End of orange limb controls wrist angle
            'wrist': 'wrist',
            'tool': 'wrist'
        };
        
        const lockName = lockMap[jointName];
        const isLocked = lockName ? this.ikState.lockedJoints[lockName] : false;
        
        // Outer glow for selected/hovered
        if (isSelected || isHovered) {
            ctx.beginPath();
            ctx.arc(x, y, 18, 0, Math.PI * 2);
            if (isLocked) {
                ctx.fillStyle = 'rgba(245, 158, 11, 0.3)';
            } else {
                ctx.fillStyle = isSelected ? 'rgba(0, 212, 255, 0.3)' : 'rgba(255, 255, 255, 0.2)';
            }
            ctx.fill();
        }
        
        // Draggable ring
        ctx.beginPath();
        ctx.arc(x, y, 12, 0, Math.PI * 2);
        if (isLocked) {
            ctx.strokeStyle = '#f59e0b';
            ctx.lineWidth = 2;
            ctx.setLineDash([]);
        } else {
            ctx.strokeStyle = isSelected ? '#00d4ff' : 'rgba(255, 255, 255, 0.5)';
            ctx.lineWidth = isSelected ? 3 : 2;
            ctx.setLineDash(isSelected ? [] : [3, 3]);
        }
        ctx.stroke();
        ctx.setLineDash([]);
        
        // Center indicator
        if (isLocked) {
            // Draw lock icon (simplified as a filled circle with different color)
            ctx.beginPath();
            ctx.arc(x, y, 5, 0, Math.PI * 2);
            ctx.fillStyle = '#f59e0b';
            ctx.fill();
            
            // Small lock symbol
            ctx.fillStyle = '#1a1a2e';
            ctx.fillRect(x - 3, y - 1, 6, 4);
            ctx.beginPath();
            ctx.arc(x, y - 2, 2.5, Math.PI, 0, false);
            ctx.strokeStyle = '#1a1a2e';
            ctx.lineWidth = 1.5;
            ctx.stroke();
        } else if (isSelected) {
            ctx.beginPath();
            ctx.arc(x, y, 4, 0, Math.PI * 2);
            ctx.fillStyle = '#00d4ff';
            ctx.fill();
        }
    }
    
    drawGrid(ctx, width, height, centerX, centerY, scale) {
        ctx.strokeStyle = this.colors.grid;
        ctx.lineWidth = 1;
        
        // Draw grid lines
        const gridSpacing = 40;
        for (let i = 0; i <= width; i += gridSpacing) {
            ctx.beginPath();
            ctx.moveTo(i, 0);
            ctx.lineTo(i, height);
            ctx.stroke();
        }
        for (let i = 0; i <= height; i += gridSpacing) {
            ctx.beginPath();
            ctx.moveTo(0, i);
            ctx.lineTo(width, i);
            ctx.stroke();
        }
    }
    
    drawAxes(ctx, width, height, centerX, centerY, xLabel, yLabel) {
        ctx.strokeStyle = this.colors.axis;
        ctx.lineWidth = 2;
        
        // X axis
        ctx.beginPath();
        ctx.moveTo(0, centerY);
        ctx.lineTo(width, centerY);
        ctx.stroke();
        
        // Y axis
        ctx.beginPath();
        ctx.moveTo(centerX, 0);
        ctx.lineTo(centerX, height);
        ctx.stroke();
        
        // Axis labels
        ctx.fillStyle = this.colors.text;
        ctx.font = '12px Arial';
        ctx.fillText(xLabel, width - 25, centerY + 20);
        ctx.fillText(yLabel, centerX + 10, 20);
    }
    
    drawJoint(ctx, x, y, radius, color) {
        ctx.beginPath();
        ctx.arc(x, y, radius, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 2;
        ctx.stroke();
    }
    
    drawDistanceArrow(ctx, x1, y1, x2, y2, label, horizontal) {
        ctx.save();
        ctx.setLineDash([3, 3]);
        ctx.strokeStyle = 'rgba(0, 212, 255, 0.5)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(x1, y1);
        ctx.lineTo(x2, y2);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();
    }
    
    resetAngles() {
        this.baseSlider.value = 0;
        this.shoulderSlider.value = 45;
        this.elbowSlider.value = 45;
        this.wristSlider.value = 0;
        this.onSliderChange();
        
        // Update IK target inputs
        if (this.mode === 'ik') {
            this.updateTargetInputsFromJoint();
        }
    }
    
    unlockAllJoints() {
        // Clear all locks
        ['base', 'shoulder', 'elbow', 'wrist'].forEach(joint => {
            this.ikState.lockedJoints[joint] = false;
            const checkbox = document.getElementById(`lock-${joint}`);
            if (checkbox) {
                checkbox.checked = false;
            }
        });
    }
}

// Initialize the simulator when DOM is ready
document.addEventListener('DOMContentLoaded', () => {
    window.robotArm = new RobotArmSimulator();
});
