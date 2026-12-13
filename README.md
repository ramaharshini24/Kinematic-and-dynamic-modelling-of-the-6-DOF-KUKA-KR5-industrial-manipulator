# KUKA KR5 Manipulator: Kinematics and Dynamics

Mathematical modelling of the KUKA KR 5, a 6-DOF articulated industrial robot, covering forward kinematics, velocity kinematics, inverse kinematics and dynamics.

## About the Robot

The KUKA (Keller und Knappich Augsburg) KR 5 is a 6-DOF articulated robot with six revolute joints (RRRRRR). It is designed for high precision, flexibility and compact workspaces, and belongs to KUKA's lightweight robot series. It is widely used for handling, assembly, packaging and arc welding.

- The **first 3 joints** determine the position of the end effector.
- The **last 3 joints** determine its orientation.

## What This Project Covers

1. DH parameter table
2. Forward kinematics
3. Velocity kinematics (Jacobian)
4. Inverse kinematics
5. Dynamic equations

## 1. DH Parameters

| Link | a (aᵢ) | d (dᵢ) | α (αᵢ) |
|---|---|---|---|
| 1 | 0 | 0 | 0° |
| 2 | 0 | d₂ | 90° |
| 3 | a₃ | 0 | 0° |
| 4 | 0 | 0 | 90° |
| 5 | 0 | d₅ | -90° |
| 6 | 0 | 0 | 90° |

## 2. Forward Kinematics

Each joint's homogeneous transformation `Aᵢ` is built from its DH parameters. Multiplying all six gives the final homogeneous matrix, which describes the end-effector position and orientation in the base frame:

```
T₀⁶ = A₁ · A₂ · A₃ · A₄ · A₅ · A₆
```

## 3. Velocity Kinematics (Jacobian)

The manipulator Jacobian relates joint velocities to end-effector linear and angular velocity:

```
[v  ω]ᵀ = J · q̇

J = [ Z₀ × (O₆ - O₀)   Z₁ × (O₆ - O₁)   ...   Z₅ × (O₆ - O₅) ]
    [ Z₀               Z₁               ...   Z₅             ]
```

where `Zᵢ` is the z-axis of frame `i` and `Oᵢ` is its origin. The top half gives the linear velocity part and the bottom half the angular velocity part.

## 4. Inverse Kinematics

The problem is split into position and orientation, using the fact that the first three joints set the position and the last three set the orientation.

**Step 1: Wrist center.** Since `d₆ = 0`, the wrist center is the end-effector origin:

```
o₀c = [ a₃·c₃·c₁₂ ,  a₃·c₃·s₁₂ ,  a₃·s₃ + d₂ ]ᵀ = [xc, yc, zc]ᵀ
```

**Step 2:** Solve for the joint variables from the wrist center position, starting with joint 3, then the remaining position joints.

**Step 3:** Solve the last three joints (wrist orientation) from the required end-effector orientation.

## 5. Dynamics

The equations of motion for the KR5 are derived in the form:

```
M(q)q̈ + C(q, q̇)q̇ + G(q) = τ
```

with the inertia matrix `M`, Coriolis and centrifugal terms `C`, gravity vector `G` and joint torques `τ`.

## Applications

Handling, assembly, packaging and arc welding.
