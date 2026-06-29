# AutoAim Geometry Visual Explanation

## The Triangle

```
                    HUB MIDDLE
                      * (4.62, 4.03)
                     /|
                    / |
                 b /  |  a
                  /   |
                 /    |
                /_____|
               *-------*
            TURRET    ROBOT
           POSITION   CENTER
                 C
```

### Triangle Components:
- **Robot Center**: Current robot position (from pose estimator)
- **Turret Position**: Robot center + turret offset
- **Hub Middle**: Target position (constant field location)

### Triangle Sides:
- **a**: Distance from Robot Center to Hub Middle
- **b**: Distance from Turret Position to Hub Middle
- **c**: Turret Offset (constant, fixed on robot)

---

## Law of Cosines Application

```
Given: a, b, c (all distances can be calculated)

LAW OF COSINES:
c² = a² + b² - 2ab·cos(θ)

Solve for θ:
θ = arccos[(a² + b² - c²) / (2ab)]
```

This gives us the angle at the Robot Center vertex.

---

## Complete Field Diagram

```
FIELD
(0,0) ─────────────────────────────┐
      │                             │
      │  ROBOT at (2, 3)            │
      │     *                       │
      │    /│\                      │
      │   / │ \  TURRET OFFSET      │
      │  /  │  \  (offset shown)    │
      │ /   │   *─TURRET            │
      │/    │    \                  │
      │     │     \                 │
      │     │      \ b              │
      │     │       \               │
      │     a        \              │
      │     │         \             │
      │     │          \            │
      │     │           \           │
      │     │            HUB        │
      │     │            * (4.62, 4.03)
      │     └────────────┘          │
      │                             │
      └─────────────────────────────┘
```

---

## Angle Calculation Example

### Scenario:
- Robot is at position (2, 3)
- Turret offset is (0.15, 0.05) from robot center
- Hub is at (4.62, 4.03)

### Step-by-Step:

**1. Calculate Positions:**
```
Robot Center = (2, 3)
Turret Pos   = (2, 3) + (0.15, 0.05) = (2.15, 3.05)
Hub Middle   = (4.62, 4.03)
```

**2. Calculate Distances:**
```
a = distance(Robot, Hub)
  = √[(4.62-2)² + (4.03-3)²]
  = √[2.62² + 1.03²]
  = √[6.8644 + 1.0609]
  = √7.9253
  ≈ 2.815 meters

b = distance(Turret, Hub)
  = √[(4.62-2.15)² + (4.03-3.05)²]
  = √[2.47² + 0.98²]
  = √[6.1009 + 0.9604]
  = √7.0613
  ≈ 2.657 meters

c = |Turret Offset|
  = √[0.15² + 0.05²]
  = √[0.0225 + 0.0025]
  = √0.025
  ≈ 0.158 meters
```

**3. Apply Law of Cosines:**
```
cos(θ) = (a² + b² - c²) / (2ab)
       = (7.9253 + 7.0613 - 0.025) / (2 × 2.815 × 2.657)
       = 14.9616 / 14.9644
       ≈ 0.9998

θ = arccos(0.9998)
  ≈ 1.1° (very small angle in this case)
```

**4. Calculate Direct Angle to Hub:**
```
Vector Robot→Hub = (4.62 - 2, 4.03 - 3) = (2.62, 1.03)
Angle = atan2(1.03, 2.62) ≈ 21.2°
```

**5. Apply Consecutive Interior Angles:**
```
Turret Target Angle = Direct Angle + Triangle Angle
                    = 21.2° + 1.1°
                    = 22.3°
```

---

## Different Robot Positions

The angle changes as the robot moves:

```
Position 1: Robot at (1, 2)
            Target Angle ≈ 40°
            
Position 2: Robot at (3, 4)  
            Target Angle ≈ -10°
            
Position 3: Robot at (5, 5)
            Target Angle ≈ 170°
```

The system automatically recalculates for any position!

---

## Edge Cases

### Case 1: Robot Very Close to Hub
```
If distance(Robot, Hub) → 0
Then calculations become unstable
→ isValidTriangle() returns false
→ Turret stops safely
```

### Case 2: Robot Directly Behind Hub
```
No line of sight
→ Angle calculation may be invalid
→ isValidTriangle() returns false
→ Turret stops safely
```

### Case 3: Turret Directly on Line to Hub
```
c = 0 (turret offset is zero)
This is a special case (shouldn't happen with real offsets)
```

---

## How to Visualize On Field

```
If you mark these points and draw the triangle:

1. Mark your robot center
2. Mark turret position (center + offset)
3. Mark hub middle
4. Draw triangle connecting all three
5. The angle at robot vertex = what our math calculates!
```

---

## Debugging With Math

If the turret angle seems wrong:

1. **Check distances on dashboard:**
   - Do they seem reasonable?
   - Robot to Hub should be 2-5 meters typically
   - Turret to Hub should be similar

2. **Verify triangle is valid:**
   - IsValidTriangle should be true
   - If false, triangle geometry is impossible

3. **Check angle sum:**
   - Direct angle + triangle angle should give reasonable result
   - Should be between -180° and 180°

4. **Compare to expected:**
   - Manually calculate using the diagrams
   - Make sure calculations match

