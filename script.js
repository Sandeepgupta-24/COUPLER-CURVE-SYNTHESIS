// --- State Management ---
const state = {
    points: [], 
    maxPoints: 4, 
    draggedPointIndex: -1,
    linkage: null, 
    isPlaying: false,
    theta2: 0,
    speed: 5,
    direction: 1, 
    trace: [], 
    theme: 'dark',
    showPath: true, showVel: false, showAcc: false, showCenters: false,
    inputMode: 'auto' // 'auto' or 'manual'
};

// --- DOM Elements ---
const canvas = document.getElementById('canvas'); const ctx = canvas.getContext('2d');
const pointList = document.getElementById('pointList'); const statusMsg = document.getElementById('statusMsg');
const synthesizeBtn = document.getElementById('synthesizeBtn'); const playPauseBtn = document.getElementById('playPauseBtn');
const stepBtn = document.getElementById('stepBtn'); const speedSlider = document.getElementById('speedSlider');

// Visual Toggles
document.getElementById('showPathToggle').onchange = e => { state.showPath = e.target.checked; draw(); };
document.getElementById('showVelToggle').onchange = e => { state.showVel = e.target.checked; draw(); };
document.getElementById('showAccToggle').onchange = e => { state.showAcc = e.target.checked; draw(); };
document.getElementById('showCentersToggle').onchange = e => { state.showCenters = e.target.checked; draw(); };

// Mode Toggles (4 vs 5 points)
document.getElementById('mode4Btn').onclick = () => { 
    state.maxPoints = 4; 
    // Reset state completely when switching modes
    state.points = []; state.linkage = null; state.trace = []; state.isPlaying = false;
    document.getElementById('mode4Btn').className = 'btn-primary'; 
    document.getElementById('mode5Btn').className = 'btn-secondary';
    updateUI(); draw(); 
};

document.getElementById('mode5Btn').onclick = () => { 
    state.maxPoints = 5; 
    // Reset state completely when switching modes
    state.points = []; state.linkage = null; state.trace = []; state.isPlaying = false;
    document.getElementById('mode5Btn').className = 'btn-primary'; 
    document.getElementById('mode4Btn').className = 'btn-secondary';
    updateUI(); draw(); 
};

// Initialization
function resizeCanvas() { canvas.width = canvas.parentElement.clientWidth; canvas.height = canvas.parentElement.clientHeight; draw(); }
window.addEventListener('resize', resizeCanvas); resizeCanvas();

// --- Utility Math ---
function dist(p1, p2) { return Math.hypot(p2.x - p1.x, p2.y - p1.y); }
function toRadians(deg) { return deg * (Math.PI / 180); }
function screenToWorld(x, y) { return { x: x - canvas.width / 2, y: canvas.height / 2 - y }; }
function worldToScreen(x, y) { return { x: x + canvas.width / 2, y: canvas.height / 2 - y }; }

function getIntersection(p1, p2, p3, p4) {
    let den = (p4.y - p3.y)*(p2.x - p1.x) - (p4.x - p3.x)*(p2.y - p1.y);
    if (Math.abs(den) < 0.001) return null; // Parallel
    let uA = ((p4.x - p3.x)*(p1.y - p3.y) - (p4.y - p3.y)*(p1.x - p3.x)) / den;
    return { x: p1.x + uA * (p2.x - p1.x), y: p1.y + uA * (p2.y - p1.y) };
}

function drawArrow(ctx, fromX, fromY, vecX, vecY, color, label, magnitude = null) {
    const headlen = 10; 
    const angle = Math.atan2(vecY, vecX);
    const toX = fromX + vecX; 
    const toY = fromY - vecY;
    
    ctx.strokeStyle = color; 
    ctx.lineWidth = 2;
    ctx.beginPath(); 
    ctx.moveTo(fromX, fromY); 
    ctx.lineTo(toX, toY);
    ctx.lineTo(toX - headlen * Math.cos(angle - Math.PI / 6), toY + headlen * Math.sin(angle - Math.PI / 6));
    ctx.moveTo(toX, toY); 
    ctx.lineTo(toX - headlen * Math.cos(angle + Math.PI / 6), toY + headlen * Math.sin(angle + Math.PI / 6));
    ctx.stroke();
    
    if (label) { 
        let displayText = magnitude !== null ? `${label}: ${magnitude.toFixed(1)}` : label;
        ctx.fillStyle = color; 
        ctx.font = "12px monospace"; 
        ctx.fillText(displayText, toX + 8, toY - 8); 
    }
}

// --- Kinematics Engine ---
class FourBarKinematics {
    constructor(x0, y0, x1, y1, r1, r2, r3, rp, gamma) {
        this.A0 = { x: x0, y: y0 }; this.B0 = { x: x1, y: y1 }; 
        this.d = dist(this.A0, this.B0); this.a = Math.abs(r1); this.b = Math.abs(r2); this.c = Math.abs(r3); 
        this.rp = Math.abs(rp); this.gamma = gamma; 
        this.groundAngle = Math.atan2(this.B0.y - this.A0.y, this.B0.x - this.A0.x);
        this.params = [x0, y0, x1, y1, r1, r2, r3, rp, gamma]; 
    }

    checkGrashof() {
        const links = [this.a, this.b, this.c, this.d].sort((a, b) => a - b);
        return (links[0] + links[3] <= links[1] + links[2]) ? "Grashof (Continuous)" : "Non-Grashof (Rocker)";
    }

    solve(theta2) {
        let t2 = theta2 - this.groundAngle;
        let K1 = this.d / this.a; let K2 = this.d / this.c; let K3 = (this.a**2 - this.b**2 + this.c**2 + this.d**2) / (2 * this.a * this.c);
        let A_coef = Math.cos(t2) - K1 - K2 * Math.cos(t2) + K3;
        let B_coef = -2 * Math.sin(t2);
        let C_coef = K1 - (K2 + 1) * Math.cos(t2) + K3;

        let disc = B_coef**2 - 4 * A_coef * C_coef;
        if (disc < 0) return null;

        let t4_open = 2 * Math.atan((-B_coef - Math.sqrt(disc)) / (2 * A_coef));
        let theta4 = t4_open + this.groundAngle;

        let A_pos = { x: this.A0.x + this.a * Math.cos(theta2), y: this.A0.y + this.a * Math.sin(theta2) };
        let B_pos = { x: this.B0.x + this.c * Math.cos(theta4), y: this.B0.y + this.c * Math.sin(theta4) };

        let theta3 = Math.atan2(B_pos.y - A_pos.y, B_pos.x - A_pos.x);
        let P_pos = { x: A_pos.x + this.rp * Math.cos(theta3 + this.gamma), y: A_pos.y + this.rp * Math.sin(theta3 + this.gamma) };

        // Transmission Angle 
        let dist_A_B0 = dist(A_pos, this.B0);
        let cos_mu = (this.b**2 + this.c**2 - dist_A_B0**2) / (2 * this.b * this.c);
        let mu = Math.acos(Math.max(-1, Math.min(1, cos_mu))); 

        return { A: A_pos, B: B_pos, P: P_pos, t3: theta3, t4: theta4, mu: mu };
    }

    getDynamics(theta2, omega2) {
        let pos = this.solve(theta2);
        if (!pos) return null;
        let t2 = theta2; let t3 = pos.t3; let t4 = pos.t4;
        
        let sinDiff = Math.sin(t3 - t4);
        if (Math.abs(sinDiff) < 0.001) sinDiff = Math.sign(sinDiff) * 0.001 || 0.001; 
        
        let w3 = (this.a * omega2 * Math.sin(t4 - t2)) / (this.b * sinDiff);
        let w4 = (this.a * omega2 * Math.sin(t3 - t2)) / (this.c * sinDiff);
        
        let num_a3 = this.a * (omega2**2) * Math.cos(t4 - t2) + this.b * (w3**2) * Math.cos(t4 - t3) - this.c * (w4**2);
        let alpha3 = num_a3 / (this.b * sinDiff);
        
        let num_a4 = this.a * (omega2**2) * Math.cos(t3 - t2) + this.b * (w3**2) - this.c * (w4**2) * Math.cos(t4 - t3);
        let alpha4 = num_a4 / (this.c * sinDiff);

        let vA = { x: -omega2 * this.a * Math.sin(t2), y: omega2 * this.a * Math.cos(t2) };
        let vB = { x: -w4 * this.c * Math.sin(t4), y: w4 * this.c * Math.cos(t4) };
        let vP = { x: vA.x - w3 * this.rp * Math.sin(t3 + this.gamma), y: vA.y + w3 * this.rp * Math.cos(t3 + this.gamma) };

        let aA = { x: -this.a * (omega2**2) * Math.cos(t2), y: -this.a * (omega2**2) * Math.sin(t2) };
        let aB_rad = { x: -this.c * (w4**2) * Math.cos(t4), y: -this.c * (w4**2) * Math.sin(t4) };
        let aB_tan = { x: -alpha4 * this.c * Math.sin(t4), y: alpha4 * this.c * Math.cos(t4) };
        let aB = { x: aB_rad.x + aB_tan.x, y: aB_rad.y + aB_tan.y };

        // NEW: Calculate Acceleration of Coupler Point P
        let thetaP = t3 + this.gamma;
        let aP_rad = { x: -this.rp * (w3**2) * Math.cos(thetaP), y: -this.rp * (w3**2) * Math.sin(thetaP) };
        let aP_tan = { x: -alpha3 * this.rp * Math.sin(thetaP), y: alpha3 * this.rp * Math.cos(thetaP) };
        let aP = { x: aA.x + aP_rad.x + aP_tan.x, y: aA.y + aP_rad.y + aP_tan.y };

        return { 
            w3, w4, alpha3, alpha4, mu: pos.mu, 
            vel: { A: vA, B: vB, P: vP }, 
            acc: { A: aA, B: aB, P: aP }, 
            pos: pos 
        };
    }

    generateCurve(steps = 100) {
        let curve = [];
        for (let i = 0; i < steps; i++) {
            let res = this.solve((i / steps) * Math.PI * 2);
            if (res) curve.push(res.P);
        }
        return curve;
    }
}

// --- Multi-Seed Optimization Solver ---
function evaluateFitness(params, targetPoints, is5Point) {
    const kin = new FourBarKinematics(...params);
    
    if (kin.a < 10 || kin.b < 10 || kin.c < 10 || kin.d < 10) return 999999;

    const links = [kin.a, kin.b, kin.c, kin.d].sort((x, y) => x - y);
    const isGrashof = (links[0] + links[3] <= links[1] + links[2]);
    const isCrankRocker = isGrashof && (links[0] === kin.a || links[0] === kin.d);
    
    let penalty = 0;
    if (!isCrankRocker) {
        if (is5Point) penalty = 5000; 
        else return 999999; 
    }
    
    const curve = kin.generateCurve(72);
    if (curve.length < 20) return 999999; 

    let error = 0;
    for (let tp of targetPoints) {
        let minErr = Infinity;
        for (let cp of curve) {
            let d = dist(tp, cp);
            if (d < minErr) minErr = d;
        }
        error += minErr;
    }
    return error + penalty;
}

function optimizeLinkage(targetPoints, is5Point) {
    const rand = (min, max) => Math.random() * (max - min) + min;
    let bestParams = null; let bestError = Infinity;

    for (let seed = 0; seed < 10; seed++) {
        let currentParams = [ 
            rand(-250, 250), rand(-250, 250), rand(-250, 250), rand(-250, 250), 
            rand(20, 200), rand(50, 250), rand(50, 250), rand(20, 200), rand(-Math.PI, Math.PI) 
        ];
        let currentError = evaluateFitness(currentParams, targetPoints, is5Point);

        for (let i = 0; i < 4000; i++) { 
            let mutRate = Math.max(0.05, 1 - (i / 4000));
            let newParams = currentParams.map((p, idx) => idx === 8 ? p + rand(-0.5, 0.5) * mutRate : p + rand(-40, 40) * mutRate);
            let newError = evaluateFitness(newParams, targetPoints, is5Point);
            
            if (newError < currentError) {
                currentParams = newParams; currentError = newError;
                if (newError < bestError) { bestParams = [...currentParams]; bestError = newError; }
            }
        }
    }
    return bestParams ? new FourBarKinematics(...bestParams) : null;
}

// Local Dragging Solver (Fast)
function refineLinkage(targetPoints, currentKinematics, is5Point) {
    let currentParams = [...currentKinematics.params];
    let currentError = evaluateFitness(currentParams, targetPoints, is5Point);
    for (let i = 0; i < 2000; i++) {
        let newParams = currentParams.map((p, idx) => idx === 8 ? p + (Math.random()-0.5)*0.1 : p + (Math.random()-0.5)*10);
        let newError = evaluateFitness(newParams, targetPoints, is5Point);
        if (newError < currentError) { currentParams = newParams; currentError = newError; }
    }
    if(currentError < 1000) return new FourBarKinematics(...currentParams);
    return currentKinematics; 
}

// --- Interaction & Events ---
canvas.addEventListener('mousedown', (e) => {
    const rect = canvas.getBoundingClientRect();
    const worldP = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
    for (let i = 0; i < state.points.length; i++) {
        if (dist(worldP, state.points[i]) < 15) { state.draggedPointIndex = i; return; }
    }
    if (state.points.length < state.maxPoints) { state.points.push(worldP); updateUI(); draw(); }
});

canvas.addEventListener('mousemove', (e) => {
    if (state.draggedPointIndex > -1) {
        const rect = canvas.getBoundingClientRect();
        state.points[state.draggedPointIndex] = screenToWorld(e.clientX - rect.left, e.clientY - rect.top);
        if(state.linkage) {
            state.linkage = refineLinkage(state.points, state.linkage, state.maxPoints === 5);
            state.trace = state.linkage.generateCurve(100); 
        }
        updateUI(); draw();
    }
});

canvas.addEventListener('mouseup', () => { 
    state.draggedPointIndex = -1; 
    if(state.linkage) state.trace = state.linkage.generateCurve(300);
    draw();
});

// --- UI Controls ---
function updateUI() {
    pointList.innerHTML = '';
    state.points.forEach((p, i) => {
        let li = document.createElement('li');
        li.textContent = `P${i+1}: (${Math.round(p.x)}, ${Math.round(p.y)})`;
        pointList.appendChild(li);
    });
    if (state.points.length === 0) pointList.innerHTML = '<li>No points selected</li>';

    if (state.points.length === state.maxPoints) {
        synthesizeBtn.disabled = false;
        statusMsg.textContent = state.linkage ? "Mechanism updated dynamically." : "Ready to synthesize.";
    } else {
        synthesizeBtn.disabled = true;
        statusMsg.textContent = `Click canvas to add ${state.maxPoints - state.points.length} more points.`;
    }

    playPauseBtn.disabled = !state.linkage; stepBtn.disabled = !state.linkage;
    
    if (state.linkage) { grashofStatus.textContent = "Condition: " + state.linkage.checkGrashof(); } 
    else { grashofStatus.textContent = "Condition: N/A"; state.trace = []; state.isPlaying = false; }
}

function updateDashboard(dyn) {
    if(!dyn) return;
    const f = n => (!Number.isFinite(n) ? 0 : Math.abs(n)).toFixed(2);
    
    let muDisp = document.getElementById('data_mu');
    if (muDisp) {
        let muDeg = dyn.mu * (180/Math.PI);
        muDisp.innerText = (!Number.isFinite(muDeg) ? 0 : muDeg).toFixed(1) + "°";
        if (muDeg < 40 || muDeg > 140) { muDisp.className = "warn-text"; } else { muDisp.className = ""; }
    }

    // Angular Data
    document.getElementById('data_w3').innerText = f(dyn.w3);
    document.getElementById('data_w4').innerText = f(dyn.w4);
    document.getElementById('data_a3').innerText = f(dyn.alpha3);
    document.getElementById('data_a4').innerText = f(dyn.alpha4);
    
    // Velocity Magnitudes
    document.getElementById('data_va').innerText = f(Math.hypot(dyn.vel.A.x, dyn.vel.A.y));
    document.getElementById('data_vb').innerText = f(Math.hypot(dyn.vel.B.x, dyn.vel.B.y));
    document.getElementById('data_vp').innerText = f(Math.hypot(dyn.vel.P.x, dyn.vel.P.y));
    
    // Acceleration Magnitudes
    document.getElementById('data_aa').innerText = f(Math.hypot(dyn.acc.A.x, dyn.acc.A.y));
    document.getElementById('data_ab').innerText = f(Math.hypot(dyn.acc.B.x, dyn.acc.B.y));
    document.getElementById('data_ap').innerText = f(Math.hypot(dyn.acc.P.x, dyn.acc.P.y));
}

document.getElementById('clearBtn').onclick = () => { state.points = []; state.linkage = null; updateUI(); draw(); };
document.getElementById('synthesizeBtn').onclick = () => {
    loadingOverlay.classList.remove('hidden');
    setTimeout(() => {
        state.linkage = optimizeLinkage(state.points, state.maxPoints === 5);
        if (state.linkage) {
            statusMsg.textContent = "Synthesis successful!"; statusMsg.style.color = "#4caf50";
            state.trace = state.linkage.generateCurve(300);
            state.theta2 = 0; state.direction = 1;
        } else {
            statusMsg.textContent = "Failed. Try moving points."; statusMsg.style.color = "#ff5252";
        }
        loadingOverlay.classList.add('hidden');
        updateUI(); draw();
    }, 50);
};

document.getElementById('playPauseBtn').onclick = () => { state.isPlaying = !state.isPlaying; if (state.isPlaying) requestAnimationFrame(animate); };
document.getElementById('stepBtn').onclick = () => { state.isPlaying = false; state.theta2 += toRadians(state.speed) * state.direction; draw(); };
document.getElementById('speedSlider').oninput = (e) => { state.speed = Number(e.target.value); document.getElementById('speedValDisplay').innerText = state.speed; };
document.getElementById('themeToggle').onclick = () => { state.theme = state.theme === 'dark' ? 'light' : 'dark'; document.body.setAttribute('data-theme', state.theme); draw(); };

document.getElementById('exportImgBtn').onclick = () => {
    const link = document.createElement('a'); link.download = 'mechanism.png'; link.href = canvas.toDataURL('image/png'); link.click();
};
document.getElementById('exportJsonBtn').onclick = () => {
    const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(state, null, 2));
    const link = document.createElement('a'); link.download = 'mechanism_data.json'; link.href = dataStr; link.click();
};

// --- Auto / Manual Mode Toggle ---
document.getElementById('modeAutoBtn').onclick = () => {
    state.inputMode = 'auto';
    document.getElementById('modeAutoBtn').className = 'btn-primary';
    document.getElementById('modeManualBtn').className = 'btn-secondary';
    document.getElementById('autoSolverGroup').classList.remove('hidden');
    document.getElementById('manualInputGroup').classList.add('hidden');
    // Re-show point-related sections
    document.querySelector('.control-group:has(#pointList)').classList.remove('hidden');
};

document.getElementById('modeManualBtn').onclick = () => {
    state.inputMode = 'manual';
    document.getElementById('modeManualBtn').className = 'btn-primary';
    document.getElementById('modeAutoBtn').className = 'btn-secondary';
    document.getElementById('autoSolverGroup').classList.add('hidden');
    document.getElementById('manualInputGroup').classList.remove('hidden');
    // Hide point-related sections in manual mode
    document.querySelector('.control-group:has(#pointList)').classList.add('hidden');
    // Populate fields from current linkage if it exists
    if (state.linkage) {
        document.getElementById('input_a0x').value = Math.round(state.linkage.A0.x);
        document.getElementById('input_a0y').value = Math.round(state.linkage.A0.y);
        document.getElementById('input_b0x').value = Math.round(state.linkage.B0.x);
        document.getElementById('input_b0y').value = Math.round(state.linkage.B0.y);
        document.getElementById('input_a').value = Math.round(state.linkage.a);
        document.getElementById('input_b').value = Math.round(state.linkage.b);
        document.getElementById('input_c').value = Math.round(state.linkage.c);
        document.getElementById('input_rp').value = Math.round(state.linkage.rp);
        document.getElementById('input_gamma').value = Math.round(state.linkage.gamma * 180 / Math.PI);
    }
};

// --- Apply Manual Linkage ---
document.getElementById('applyManualBtn').onclick = () => {
    const a0x = Number(document.getElementById('input_a0x').value);
    const a0y = Number(document.getElementById('input_a0y').value);
    const b0x = Number(document.getElementById('input_b0x').value);
    const b0y = Number(document.getElementById('input_b0y').value);
    const a = Number(document.getElementById('input_a').value);
    const b = Number(document.getElementById('input_b').value);
    const c = Number(document.getElementById('input_c').value);
    const rp = Number(document.getElementById('input_rp').value);
    const gammaDeg = Number(document.getElementById('input_gamma').value);
    const gamma = gammaDeg * Math.PI / 180;

    const manualStatus = document.getElementById('manualStatusMsg');

    // Validate
    if (a <= 0 || b <= 0 || c <= 0) {
        manualStatus.textContent = '❌ Link lengths must be positive.'; manualStatus.style.color = '#ff5252';
        return;
    }
    const d = Math.hypot(b0x - a0x, b0y - a0y);
    if (d < 1) {
        manualStatus.textContent = '❌ Ground pivots A0 and B0 must not overlap.'; manualStatus.style.color = '#ff5252';
        return;
    }

    // Create linkage
    state.linkage = new FourBarKinematics(a0x, a0y, b0x, b0y, a, b, c, rp, gamma);

    // Check if mechanism can assemble
    let testPos = state.linkage.solve(0);
    if (!testPos) {
        manualStatus.textContent = '⚠️ Mechanism cannot assemble at θ₂=0. Trying other angles...';
        manualStatus.style.color = '#ffb74d';
        let found = false;
        for (let deg = 10; deg < 360; deg += 10) {
            if (state.linkage.solve(deg * Math.PI / 180)) { found = true; state.theta2 = deg * Math.PI / 180; break; }
        }
        if (!found) {
            manualStatus.textContent = '❌ Mechanism cannot assemble with these parameters.'; manualStatus.style.color = '#ff5252';
            state.linkage = null;
            updateUI(); draw();
            return;
        }
    } else {
        state.theta2 = 0;
    }

    state.trace = state.linkage.generateCurve(300);
    state.direction = 1;

    const grashofResult = state.linkage.checkGrashof();
    manualStatus.textContent = `✅ Applied! ${grashofResult}`; manualStatus.style.color = '#4caf50';
    
    updateUI(); draw();
};

// --- Export Video ---
document.getElementById('exportVideoBtn').onclick = () => {
    if (!state.linkage) {
        alert('No mechanism to record. Synthesize or apply one first.');
        return;
    }

    const videoProgress = document.getElementById('videoProgress');
    const exportBtn = document.getElementById('exportVideoBtn');
    exportBtn.disabled = true;
    videoProgress.classList.remove('hidden');
    videoProgress.textContent = 'Preparing recording...';
    videoProgress.style.color = '#ffb74d';

    // Save current state
    const savedTheta2 = state.theta2;
    const savedIsPlaying = state.isPlaying;
    state.isPlaying = false;

    const fps = 30;
    const totalSteps = 360; // one full revolution in steps
    const stepAngle = (2 * Math.PI) / totalSteps;
    const frameDuration = 1000 / fps;
    let currentStep = 0;

    // Use MediaRecorder on the canvas
    const stream = canvas.captureStream(0); // 0 = manual frame capture
    const chunks = [];
    const mediaRecorder = new MediaRecorder(stream, {
        mimeType: 'video/webm;codecs=vp9',
        videoBitsPerSecond: 5000000
    });

    mediaRecorder.ondataavailable = (e) => {
        if (e.data && e.data.size > 0) chunks.push(e.data);
    };

    mediaRecorder.onstop = () => {
        const blob = new Blob(chunks, { type: 'video/webm' });
        const url = URL.createObjectURL(blob);
        const link = document.createElement('a');
        link.download = 'mechanism_animation.webm';
        link.href = url;
        link.click();
        URL.revokeObjectURL(url);

        // Restore original state
        state.theta2 = savedTheta2;
        state.isPlaying = savedIsPlaying;
        exportBtn.disabled = false;
        videoProgress.textContent = '✅ Video exported!';
        videoProgress.style.color = '#4caf50';
        setTimeout(() => videoProgress.classList.add('hidden'), 3000);
        draw();
    };

    mediaRecorder.start();

    function captureFrame() {
        if (currentStep >= totalSteps) {
            mediaRecorder.stop();
            return;
        }

        state.theta2 = currentStep * stepAngle;
        draw();

        // Request frame on the captured stream
        const videoTrack = stream.getVideoTracks()[0];
        if (videoTrack && videoTrack.requestFrame) {
            videoTrack.requestFrame();
        }

        currentStep++;
        const pct = Math.round((currentStep / totalSteps) * 100);
        videoProgress.textContent = `Recording: ${pct}% (${currentStep}/${totalSteps} frames)`;

        setTimeout(captureFrame, frameDuration);
    }

    // Start capturing after a small delay to let MediaRecorder initialize
    setTimeout(captureFrame, 100);
};

// --- Rendering ---
function drawGrid() {
    ctx.strokeStyle = getComputedStyle(document.body).getPropertyValue('--grid-color').trim();
    ctx.lineWidth = 1; let step = 50;
    ctx.beginPath(); ctx.moveTo(canvas.width / 2, 0); ctx.lineTo(canvas.width / 2, canvas.height); ctx.moveTo(0, canvas.height / 2); ctx.lineTo(canvas.width, canvas.height / 2); ctx.stroke();
    ctx.globalAlpha = 0.3;
    for (let x = canvas.width/2; x < canvas.width; x += step) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke(); }
    for (let x = canvas.width/2; x > 0; x -= step) { ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, canvas.height); ctx.stroke(); }
    for (let y = canvas.height/2; y < canvas.height; y += step) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke(); }
    for (let y = canvas.height/2; y > 0; y -= step) { ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(canvas.width, y); ctx.stroke(); }
    ctx.globalAlpha = 1.0;
}

function drawPoints() {
    state.points.forEach((p, i) => {
        let sp = worldToScreen(p.x, p.y);
        ctx.fillStyle = '#ff5252'; ctx.beginPath(); ctx.arc(sp.x, sp.y, 6, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = getComputedStyle(document.body).getPropertyValue('--text-color').trim(); ctx.font = "14px Arial"; ctx.fillText(`P${i+1}`, sp.x + 10, sp.y - 10);
    });
}

function drawLinkage() {
    if (!state.linkage) return;
    if (!Number.isFinite(state.theta2)) state.theta2 = 0; 
    
    let dynamics = state.linkage.getDynamics(state.theta2, state.speed);
    
    if (dynamics) {
        state.lastValid = dynamics;
    } else {
        state.direction *= -1;
        state.theta2 += toRadians(state.speed) * state.direction * 2;
        dynamics = state.lastValid;
        if (!dynamics) return; 
    }

    updateDashboard(dynamics);

    let pos = dynamics.pos;
    let A0 = worldToScreen(state.linkage.A0.x, state.linkage.A0.y);
    let B0 = worldToScreen(state.linkage.B0.x, state.linkage.B0.y);
    let A = worldToScreen(pos.A.x, pos.A.y);
    let B = worldToScreen(pos.B.x, pos.B.y);
    let P = worldToScreen(pos.P.x, pos.P.y);

    if (state.showPath && state.trace.length > 0) {
        ctx.strokeStyle = '#4caf50'; ctx.lineWidth = 2; ctx.setLineDash([5, 5]);
        ctx.beginPath();
        for (let i = 0; i < state.trace.length; i++) {
            let tp = worldToScreen(state.trace[i].x, state.trace[i].y);
            if (i === 0) ctx.moveTo(tp.x, tp.y); else ctx.lineTo(tp.x, tp.y);
        }
        ctx.stroke(); ctx.setLineDash([]);
    }

    // Draw Instantaneous Centers (I13 & I24)
    if (state.showCenters) {
        let i13 = getIntersection(state.linkage.A0, pos.A, state.linkage.B0, pos.B);
        let i24 = getIntersection(state.linkage.A0, state.linkage.B0, pos.A, pos.B);
        
        // Dynamic colors based on current theme
        let dashColor = state.theme === 'dark' ? 'rgba(255, 255, 255, 0.5)' : 'rgba(0, 0, 0, 0.4)';
        let dotColor  = state.theme === 'dark' ? '#ffeb3b' : '#e65100'; // Yellow in dark mode, deep orange in light mode
        let textColor = state.theme === 'dark' ? '#ffffff' : '#000000'; // White in dark mode, black in light mode

        ctx.lineWidth = 1; ctx.setLineDash([4, 4]); ctx.strokeStyle = dashColor;
        
        if (i13) {
            let scrI13 = worldToScreen(i13.x, i13.y);
            ctx.beginPath(); ctx.moveTo(A0.x, A0.y); ctx.lineTo(scrI13.x, scrI13.y); ctx.moveTo(B0.x, B0.y); ctx.lineTo(scrI13.x, scrI13.y); ctx.stroke();
            ctx.fillStyle = dotColor; ctx.beginPath(); ctx.arc(scrI13.x, scrI13.y, 4, 0, Math.PI*2); ctx.fill();
            ctx.fillStyle = textColor; ctx.fillText("I13", scrI13.x+8, scrI13.y-8);
        }
        if (i24) {
            let scrI24 = worldToScreen(i24.x, i24.y);
            ctx.beginPath(); ctx.moveTo(A0.x, A0.y); ctx.lineTo(scrI24.x, scrI24.y); ctx.moveTo(A.x, A.y); ctx.lineTo(scrI24.x, scrI24.y); ctx.stroke();
            ctx.fillStyle = dotColor; ctx.beginPath(); ctx.arc(scrI24.x, scrI24.y, 4, 0, Math.PI*2); ctx.fill();
            ctx.fillStyle = textColor; ctx.fillText("I24", scrI24.x+8, scrI24.y-8);
        }
        ctx.setLineDash([]);
    }

    // Links
    ctx.lineWidth = 4; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    ctx.strokeStyle = '#9e9e9e'; ctx.beginPath(); ctx.moveTo(A0.x, A0.y); ctx.lineTo(B0.x, B0.y); ctx.stroke();
    ctx.strokeStyle = '#2196f3'; ctx.beginPath(); ctx.moveTo(A0.x, A0.y); ctx.lineTo(A.x, A.y); ctx.stroke();
    ctx.strokeStyle = '#ff9800'; ctx.beginPath(); ctx.moveTo(B0.x, B0.y); ctx.lineTo(B.x, B.y); ctx.stroke();

    ctx.fillStyle = 'rgba(156, 39, 176, 0.3)'; ctx.strokeStyle = '#9c27b0';
    ctx.beginPath(); ctx.moveTo(A.x, A.y); ctx.lineTo(B.x, B.y); ctx.lineTo(P.x, P.y); ctx.closePath();
    ctx.fill(); ctx.stroke();

    // Joints & Labels
    const joints = [{p: A0, l: 'A0'}, {p: B0, l: 'B0'}, {p: A, l: 'A'}, {p: B, l: 'B'}, {p: P, l: 'P'}];
    joints.forEach(j => {
        ctx.fillStyle = '#ffffff'; ctx.strokeStyle = '#000000'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(j.p.x, j.p.y, 5, 0, Math.PI*2); ctx.fill(); ctx.stroke();
        ctx.fillStyle = getComputedStyle(document.body).getPropertyValue('--text-color').trim();
        ctx.fillText(j.l, j.p.x + 10, j.p.y + 10);
    });

    // DRAW DYNAMIC VECTORS (Updated with magnitudes and acceleration of P)
    if (state.showVel) {
        const vScale = 0.5; 
        let magVa = Math.hypot(dynamics.vel.A.x, dynamics.vel.A.y);
        let magVb = Math.hypot(dynamics.vel.B.x, dynamics.vel.B.y);
        let magVp = Math.hypot(dynamics.vel.P.x, dynamics.vel.P.y);

        drawArrow(ctx, A.x, A.y, dynamics.vel.A.x * vScale, dynamics.vel.A.y * vScale, '#00e5ff', 'Va', magVa);
        drawArrow(ctx, B.x, B.y, dynamics.vel.B.x * vScale, dynamics.vel.B.y * vScale, '#00e5ff', 'Vb', magVb);
        drawArrow(ctx, P.x, P.y, dynamics.vel.P.x * vScale, dynamics.vel.P.y * vScale, '#00e5ff', 'Vp', magVp);
    }
    
    if (state.showAcc) {
        const aScale = 0.05; 
        let magAa = Math.hypot(dynamics.acc.A.x, dynamics.acc.A.y);
        let magAb = Math.hypot(dynamics.acc.B.x, dynamics.acc.B.y);
        let magAp = Math.hypot(dynamics.acc.P.x, dynamics.acc.P.y);

        drawArrow(ctx, A.x, A.y, dynamics.acc.A.x * aScale, dynamics.acc.A.y * aScale, '#ff1744', 'Aa', magAa);
        drawArrow(ctx, B.x, B.y, dynamics.acc.B.x * aScale, dynamics.acc.B.y * aScale, '#ff1744', 'Ab', magAb);
        drawArrow(ctx, P.x, P.y, dynamics.acc.P.x * aScale, dynamics.acc.P.y * aScale, '#ff1744', 'Ap', magAp);
    }
}

function draw() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    drawGrid(); drawPoints(); drawLinkage();
}

function animate() {
    if (state.isPlaying) {
        state.theta2 += toRadians(state.speed * 0.5) * state.direction;
        draw(); requestAnimationFrame(animate);
    }
}

updateUI(); draw();