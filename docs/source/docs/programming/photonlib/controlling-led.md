# Controlling LEDs

You can control the vision LEDs of supported hardware via PhotonLib using the `setLED()`/`SetLEDMode()` (Java and C++ respectively) method on a `PhotonCamera` instance. The values to choose from are in the enum `VisionLEDMode` in Java, and `photon::LEDMode` in C++. These values include, `kOff`, `kOn`, `kBlink`, and `kDefault`. `kDefault` uses the default LED value from the selected pipeline.

```{eval-rst}
.. tab-set-code::
   .. code-block:: java

      // Blink the LEDs.
      camera.setLED(VisionLEDMode.kBlink);

   .. code-block:: c++

      // Blink the LEDs.
      camera.SetLEDMode(photon::LEDMode::kBlink);

   .. code-block:: python

        # Coming Soon!
```
