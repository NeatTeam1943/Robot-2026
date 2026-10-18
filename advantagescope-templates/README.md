These are config templates, not complete robot assets. Copy ONE template as config.json into your AdvantageScope Robot_NeatTeam1943 folder, and add your CAD exports. Rigid: model.glb. Articulated: model.glb (fixed base), model_0.glb (climber, static), model_1.glb (turret), model_2.glb (intake). The articulated config must have 3 components, matching the 3 poses the robot code publishes (Robot/ComponentPoses). Use the built-in robot model until your CAD is ready. See SIMULATION_README.md and the updated Word guide.


## 3D view notes

- `Robot/ComponentPoses` has 3 poses, in this order: climber (model_0, moves up as it opens), turret (model_1) and intake (model_2).
- `Robot/Pose` is a 3D pose: the robot rises and tilts while it is on a bump.
- Fuel: add `Simulation/FuelPoses` as a 3D field object (a pose array, for example a Game Piece or Ghost object) to see the balls. `Simulation/FuelHeld`, `FuelInStorage`, `FuelInNeck` and `FuelScored` count the balls, and `Simulation/ShotStatus` says why a shot did or did not fire.

## Making a part spin about the right point

A part that turns (the turret, the intake arm) gets its pose from one call:

```java
SubmodelPose.rotating("Turret", zeroedPosition, pivot, Axis.Z, angleRadians);
```

Pass the part's name, its `zeroedPosition` from the config, the pivot it should turn about (robot coordinates, meters), the axis (`X`, `Y` or `Z`) and the angle. Publish the result as that part's pose.

If the part still spins about the wrong point:

1. Turn the part and change `Simulation/Submodels/<name>/PivotX/Y/Z` on the dashboard until the red cross (`SpinPointTarget`) is on the point it should turn about.
2. Copy those numbers into the part's `kPivot` in `SimulationConstants`.

To see what is happening, add these topics as 3D field Trajectory objects. They exist for every part, and `Simulation/SubmodelDebugLines` turns them off:

- `Simulation/Submodels/<name>/SpinPointNow`: a cross where AdvantageScope spins the part now. It moves while the part turns.
- `Simulation/Submodels/<name>/SpinPointTarget`: a cross at the point the part is spun about after the offset. It stays still and should be the part's real pivot.
- `Simulation/Submodels/<name>/Link`: a line between the two.
- `Simulation/Submodels/<name>/Path`: the arc the first cross follows.
