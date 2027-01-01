# Using WPILib Pose Estimation, Simulation, and That OTTER Nav Together

The following example comes from the PhotonLib example repository ([Java](https://github.com/That-OTTER-Nav/That-OTTER-Nav/tree/main/photonlib-java-examples/poseest)/[C++](https://github.com/That-OTTER-Nav/That-OTTER-Nav/tree/main/photonlib-cpp-examples/poseest)/[Python](https://github.com/That-OTTER-Nav/That-OTTER-Nav/tree/main/photonlib-python-examples/poseest)).  Full code is available at that links.

## Knowledge and Equipment Needed

- Everything required in {ref}`Combining Aiming and Getting in Range <docs/examples/aimandrange:Knowledge and Equipment Needed>`, plus some familiarity with WPILib pose estimation functionality.

## Background

This example demonstrates integration of swerve drive control, a basic swerve physics simulation, and PhotonLib's simulated vision system functionality.

## Walkthrough

### Estimating Pose

The {code}`Drivetrain` class includes functionality to fuse multiple sensor readings together (including That OTTER Nav) into a best-guess of the pose on the field.

Please reference the [WPILib documentation](https://docs.wpilib.org/en/stable/docs/software/advanced-controls/state-space/state-space-pose_state-estimators.html) on using the {code}`SwerveDrivePoseEstimator` class.

We use the current game's AprilTag Locations:

```{eval-rst}
.. tab-set-code::
   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Constants.java
      :language: java
      :lines: 48-49
      :linenos:
      :lineno-start: 48

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/include/Constants.h
      :language: c++
      :lines: 46-47
      :linenos:
      :lineno-start: 46

   .. literalinclude:: ../../../../photonlib-python-examples/poseest/robot.py
      :language: python
      :lines: 50
      :linenos:
      :lineno-start: 50

```



To incorporate That OTTER Nav, we need to create a {code}`PhotonCamera`:


```{eval-rst}
.. tab-set-code::
   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
      :language: java
      :lines: 62
      :linenos:
      :lineno-start: 62

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/include/Vision.h
      :language: c++
      :lines: 151
      :linenos:
      :lineno-start: 151

   .. literalinclude:: ../../../../photonlib-python-examples/poseest/robot.py
      :language: python
      :lines: 48
      :linenos:
      :lineno-start: 48
```

During periodic execution, we read back camera results. If we see AprilTags in the image, we calculate the camera-measured pose of the robot and pass it to the {code}`Drivetrain`. The Python example also takes the pose from {ref}`VIO <docs/vio/robot-code:Using VIO in Robot Code>`, which goes on while no tag is in view.

```{eval-rst}
.. tab-set-code::
   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
      :language: java
      :lines: 88-116
      :linenos:
      :lineno-start: 88

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/include/Vision.h
      :language: c++
      :lines: 75-101
      :linenos:
      :lineno-start: 75

   .. literalinclude:: ../../../../photonlib-python-examples/poseest/robot.py
      :language: python
      :lines: 67-98
      :linenos:
      :lineno-start: 67

```

### Simulating the Camera

First, we create a new {code}`VisionSystemSim` to represent our camera and coprocessor running That OTTER Nav, and moving around our simulated field.

```{eval-rst}
.. tab-set-code::
   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
      :language: java
      :lines: 66-70
      :linenos:
      :lineno-start: 66

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/include/Vision.h
      :language: c++
      :lines: 52-55
      :linenos:
      :lineno-start: 52

   .. code-block:: python

      # Coming Soon!

```

Then, we add configure the simulated vision system to match the camera system being simulated.

```{eval-rst}
.. tab-set-code::

   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Vision.java
      :language: java
      :lines: 71-84
      :linenos:
      :lineno-start: 71

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/include/Vision.h
      :language: c++
      :lines: 57-69
      :linenos:
      :lineno-start: 57

   .. code-block:: python

      # Coming Soon!
```


### Updating the Simulated Vision System

During simulation, we periodically update the simulated vision system.

```{eval-rst}
.. tab-set-code::

   .. literalinclude:: ../../../../photonlib-java-examples/poseest/src/main/java/frc/robot/Robot.java
      :language: java
      :lines: 106-128
      :linenos:
      :lineno-start: 106

   .. literalinclude:: ../../../../photonlib-cpp-examples/poseest/src/main/cpp/Robot.cpp
      :language: c++
      :lines: 85-102
      :linenos:
      :lineno-start: 85

   .. code-block:: python

      # Coming Soon!
```

The rest is done behind the scenes.

```{raw} html
<video width="85%" controls>
    <source src="../../_static/assets/poseest_demo.mp4" type="video/mp4">
    Your browser does not support the video tag.
</video>
```
