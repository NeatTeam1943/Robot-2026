# 📏 TURRET OFFSET MEASUREMENT GUIDE

## What You Need

- [ ] Measuring tape or ruler (at least 1 meter)
- [ ] Optional: Second person to help hold measurements
- [ ] Pen/paper to note measurements
- [ ] Calculator to convert to decimal meters

---

## Step-by-Step Measurement

### STEP 1: Identify Key Points

On your robot, locate:
1. **Robot Center** - Usually the middle of your robot
   - Center of the frame
   - Typically at robot's widest point if square
   - For swerve: center of wheel base

2. **Turret Center** - The center of rotation for the turret
   - Where the turret rotates around
   - Usually an axle or bearing

### STEP 2: Measure X Offset (Forward/Backward)

```
View from Above (ROBOT TOP VIEW):

    FRONT
      ↑
      |
  [Robot Center]---X offset---[Turret]
      |
    BACK
```

**Measurement:**
- Place measuring tape at robot center
- Extend toward FRONT
- Measure to turret center
- If turret is toward BACK, use negative value

**Record**: X = _____ meters

**Example values:**
- Forward: +0.15m, +0.20m, +0.25m
- Backward: -0.10m, -0.15m
- (Usually positive/forward for turrets)

### STEP 3: Measure Y Offset (Left/Right)

```
View from Above (ROBOT TOP VIEW):

        FRONT
          ↑
          |
LEFT---[Robot]---RIGHT
    Center   \
              \---Y offset---[Turret]
```

**Measurement:**
- Place measuring tape at robot center
- Extend toward RIGHT (positive)
- Measure to turret center
- If turret is LEFT, use negative value

**Record**: Y = _____ meters

**Example values:**
- Right: +0.05m, +0.10m
- Left: -0.05m, -0.10m
- (Usually small, often 0 or near 0)

### STEP 4: Verify Measurements

```
Check your measurements make sense:

For a typical FRC robot:
- X offset: 0 to 0.3 meters (turret in front of center)
- Y offset: -0.1 to 0.1 meters (roughly centered left/right)
- Combined offset should be less than 0.5 meters

If values seem way off, re-measure!
```

---

## Unit Conversion

**IMPORTANT: Use METERS not inches!**

### If you measured in inches, convert:

```
Inches to Meters:
Meters = Inches ÷ 39.37

Examples:
- 6 inches = 6 ÷ 39.37 = 0.1524 meters
- 4 inches = 4 ÷ 39.37 = 0.1016 meters
- 3 inches = 3 ÷ 39.37 = 0.0762 meters
```

### If you measured in centimeters, convert:

```
Centimeters to Meters:
Meters = Centimeters ÷ 100

Examples:
- 15 cm = 15 ÷ 100 = 0.15 meters
- 5 cm = 5 ÷ 100 = 0.05 meters
- 20 cm = 20 ÷ 100 = 0.20 meters
```

---

## Record Your Measurements

Fill in your values here:

```
TURRET OFFSET MEASUREMENTS
==========================

X Offset (forward/backward):
  - Raw measurement: _____ [inches/cm/meters]
  - In meters: _____ 

Y Offset (left/right):
  - Raw measurement: _____ [inches/cm/meters]
  - In meters: _____

Verification:
  - X offset seems reasonable? (0-0.3m typical) [ ] Yes [ ] No
  - Y offset seems reasonable? (-0.1 to 0.1m typical) [ ] Yes [ ] No
  - Combined reasonable? (less than 0.5m typical) [ ] Yes [ ] No
```

---

## Update Your Code

Once you have your measurements in meters:

### Find This File:
`src/main/java/frc/robot/Constants/TurretConstants.java`

### Find This Section:
```java
public static final class AutoAimConstants {
    public static final double kTurretOffsetX = 0.0;  // ← CHANGE THIS
    public static final double kTurretOffsetY = 0.0;  // ← CHANGE THIS
    public static final Translation2d kTurretOffset = new Translation2d(kTurretOffsetX, kTurretOffsetY);
}
```

### Replace with Your Values:
```java
public static final class AutoAimConstants {
    public static final double kTurretOffsetX = 0.15;  // YOUR X VALUE
    public static final double kTurretOffsetY = 0.05;  // YOUR Y VALUE
    public static final Translation2d kTurretOffset = new Translation2d(kTurretOffsetX, kTurretOffsetY);
}
```

**Example replacements:**
```java
// Example 1: Turret 15cm forward, 5cm right
public static final double kTurretOffsetX = 0.15;
public static final double kTurretOffsetY = 0.05;

// Example 2: Turret 20cm forward, centered
public static final double kTurretOffsetX = 0.20;
public static final double kTurretOffsetY = 0.0;

// Example 3: Turret 10cm forward, 3cm left
public static final double kTurretOffsetX = 0.10;
public static final double kTurretOffsetY = -0.03;
```

---

## Visual Measurement Guide

### Top-Down View of Measurement:

```
Front of Robot
      ↑
      
     [T]
      ↑ Y offset
      |
    [R]---→ X offset
     
T = Turret
R = Robot Center

Find:
- X offset = distance from R forward to T
- Y offset = distance from R to the right toward T
```

### Side View (if helpful):

```
Left Side of Robot

    [Turret wheel]
        ↑
        |
     X offset
        |
    ↓   ↓
[Robot Frame]
```

---

## Common Measurement Mistakes

❌ **WRONG**: Measuring from robot edge (not center)
✅ **RIGHT**: Measuring from robot center

❌ **WRONG**: Using inches without converting
✅ **RIGHT**: Converting to meters

❌ **WRONG**: Measuring to turret edge
✅ **RIGHT**: Measuring to turret center/axis

❌ **WRONG**: Forgetting the sign (+ or -)
✅ **RIGHT**: Positive forward/right, negative backward/left

❌ **WRONG**: Getting units confused
✅ **RIGHT**: Always use METERS in code

---

## Verification Before Deploying

Before you deploy, double-check:

1. **Both measurements are in METERS** ✓
2. **X offset is forward-positive** ✓
3. **Y offset is right-positive** ✓
4. **Values look reasonable** (< 0.5m) ✓
5. **Updated both lines in code** ✓
6. **Code still compiles** ✓

---

## If You're Uncertain

If you're not 100% sure:

1. **Option A**: Re-measure with a second person checking
2. **Option B**: Use conservative estimates (e.g., 0.15m, 0.05m)
3. **Option C**: Measure from field photos if available
4. **Option D**: Start with 0.0, test, adjust based on results

The auto-aim will still work with imperfect measurements, but accuracy may vary.

---

## What If Measurement Is Wrong?

Don't worry! It's easy to fix:

1. Robot doesn't aim correctly?
2. Just re-measure
3. Update the two constants
4. Re-deploy
5. Try again

You can iterate on accuracy through testing.

---

## Template for Recording

```
ROBOT: [Your Robot Name/Number]
DATE: [Date of Measurement]
PERSON MEASURING: [Name]

RAW MEASUREMENTS:
  X Offset: _____ [unit]
  Y Offset: _____ [unit]

CONVERTED TO METERS:
  X Offset: _____ m
  Y Offset: _____ m

VERIFICATION:
  ✓ Converted to meters
  ✓ Checked for reasonableness
  ✓ Ready to enter in code

NOTES:
_________________________________
_________________________________
```

---

## Final Checklist

Before moving on:

- [ ] Located robot center
- [ ] Located turret center
- [ ] Measured X offset
- [ ] Measured Y offset
- [ ] Converted to meters
- [ ] Verified measurements reasonable
- [ ] Updated TurretConstants.java
- [ ] Code compiles
- [ ] Ready to test

---

**Now you're ready to deploy! 🚀**

