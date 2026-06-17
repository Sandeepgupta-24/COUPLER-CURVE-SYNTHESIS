# 🔧 Coupler Curve Synthesis — 4 & 5 Point

> **ME252 — Machines and Mechanisms**  
> Interactive web-based tool for four-bar linkage coupler curve synthesis using numerical optimization.

---

## 📌 Overview

This project implements an **interactive coupler curve synthesis tool** that designs a planar four-bar linkage whose coupler point traces a curve passing through a set of user-specified precision points (4 or 5).

The tool runs entirely in the browser — no installation or backend required.

### 🎯 Key Features

| Feature | Description |
|---|---|
| **4 & 5 Point Synthesis** | Toggle between 4-point and 5-point coupler curve synthesis modes |
| **Interactive Canvas** | Click to place target points; drag to refine in real-time |
| **Numerical Optimization** | Multi-seed stochastic optimizer finds linkage parameters that best fit the target curve |
| **Full Kinematics** | Real-time computation of angular velocities (ω₃, ω₄), accelerations (α₃, α₄), and linear velocities/accelerations of all joints |
| **Grashof Condition** | Automatically classifies the mechanism as Grashof (continuous rotation) or Non-Grashof (rocker) |
| **Transmission Angle** | Live display of the transmission angle (μ) with warning when it falls outside the acceptable range |
| **Instantaneous Centers** | Visualization of I₁₃ and I₂₄ instantaneous centers of velocity |
| **Velocity & Acceleration Vectors** | Toggle overlay of velocity and acceleration vectors at joints A, B, and coupler point P |
| **Manual Mode** | Directly input link lengths (a, b, c), coupler point distance (rₚ), angle (γ), and ground pivot positions |
| **Animation** | Animate the mechanism with adjustable input speed (ω₂) |
| **Export** | Export snapshots as PNG, mechanism data as JSON, or full-cycle animation as WebM video |
| **Dark/Light Theme** | Toggle between dark and light UI themes |

---

## 🚀 Live Demo

Simply open `index.html` in any modern browser — no server needed.

> You can also deploy via **GitHub Pages** for a shareable link.

---

## 🛠️ How to Use

### Auto Mode (Point Synthesis)
1. Select **4-Point** or **5-Point** mode.
2. Click on the canvas to place target precision points.
3. Click **Synthesize Mechanism** — the optimizer will find the best-fit four-bar linkage.
4. Hit **Play** to animate, or **Step** to advance one frame at a time.
5. Drag points to dynamically re-optimize the mechanism.

### Manual Mode (Direct Input)
1. Switch to **Manual (Lengths)** input mode.
2. Enter crank length (a), coupler length (b), follower length (c), coupler point offset (rₚ), and angle (γ).
3. Set ground pivot positions A₀ and B₀.
4. Click **Apply Manual Linkage** to visualize.

---

## 📐 Theory

### Four-Bar Linkage
A four-bar linkage is the simplest closed-loop kinematic chain. It consists of:
- **Ground link (d)** — fixed frame between pivots A₀ and B₀
- **Crank (a)** — input link at A₀
- **Coupler (b)** — connecting link between A and B
- **Follower (c)** — output link at B₀

### Coupler Curve
The **coupler point P** is a point rigidly attached to the coupler link at a distance rₚ from joint A, offset by angle γ from the coupler line AB. As the crank rotates, P traces a **coupler curve** — a complex algebraic curve of degree 6.

### Synthesis Problem
Given **n precision points** (4 or 5) that the coupler curve must pass through, the synthesis problem is to find the linkage parameters (a, b, c, d, rₚ, γ, A₀, B₀) such that the resulting coupler curve passes through (or closely approximates) all specified points.

This tool solves the problem using a **multi-seed stochastic hill-climbing optimizer** that minimizes the total distance error between the generated coupler curve and the target points.

### Grashof's Criterion
For a four-bar linkage with link lengths sorted as s ≤ p ≤ q ≤ l:
- **Grashof**: s + l ≤ p + q → at least one link can fully rotate
- **Non-Grashof**: s + l > p + q → all links are restricted to oscillation

---

## 📂 Project Structure

```
├── index.html    # Main HTML — UI layout and structure
├── style.css     # Styling — dark/light themes, responsive layout
├── script.js     # Core logic — kinematics engine, optimizer, rendering
├── .gitignore
└── README.md
```

---

## 🧮 Kinematics Equations

The position analysis uses the **Freudenstein equation** approach:

```
K₁ = d/a,   K₂ = d/c,   K₃ = (a² - b² + c² + d²) / (2ac)

A = cos(θ₂) - K₁ - K₂·cos(θ₂) + K₃
B = -2·sin(θ₂)
C = K₁ - (K₂ + 1)·cos(θ₂) + K₃

θ₄ = 2·atan((-B ± √(B² - 4AC)) / 2A)
```

Velocity and acceleration analysis follows from differentiating the loop-closure equation.

---

## 👤 Author

**Sandeep Gupta**  
ME252 — Machines and Mechanisms  

---

## 📄 License

This project is for academic purposes under the ME252 course curriculum.
