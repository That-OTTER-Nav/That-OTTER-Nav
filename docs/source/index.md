```{image} _static/assets/that-otter-nav.svg
:alt: That OTTER Nav
```

That OTTER Nav is free vision software for the _FIRST_ Robotics Competition. It finds AprilTags and game pieces, and it works out where the robot is on the field from two cameras, an IMU and AprilTags with {ref}`visual-inertial odometry <docs/vio/index:Visual-Inertial Odometry (VIO)>`. It runs on a coprocessor such as the Orange Pi 5.

:::{note}
That OTTER Nav is built on [PhotonVision](https://photonvision.org), and much of this documentation was written by the PhotonVision contributors. It is a separate project, not affiliated with PhotonVision. The original is documented at [docs.photonvision.org](https://docs.photonvision.org).
:::

# Content

```{eval-rst}
.. grid:: 2

    .. grid-item-card::  Quick Start
        :link: docs/quick-start/index
        :link-type: doc

        Quick start to using That OTTER Nav.

    .. grid-item-card::  Advanced Installation
        :link: docs/advanced-installation/index
        :link-type: doc

        Get started with installing That OTTER Nav on non-supported hardware.

```

```{eval-rst}
.. grid:: 2

    .. grid-item-card::  Programming Reference and PhotonLib
        :link: docs/programming/index
        :link-type: doc

        Learn more about PhotonLib, our vendor dependency which makes it easier for teams to retrieve vision data, make various calculations, and more.

    .. grid-item-card::  Integration
        :link: docs/integration/index
        :link-type: doc

        Pick how to use vision processing results to control a physical robot.

```

```{eval-rst}
.. grid:: 2

    .. grid-item-card::  Code Examples
        :link: docs/examples/index
        :link-type: doc

        View various step by step guides on how to use data from That OTTER Nav in your code, along with game-specific examples.

    .. grid-item-card::  Hardware
        :link: docs/hardware/index
        :link-type: doc

        Select appropriate hardware for high-quality and easy vision target detection.
```

```{eval-rst}
.. grid:: 2

    .. grid-item-card::  Contributing
        :link: docs/contributing/index
        :link-type: doc

        Interested in helping with That OTTER Nav? Learn more about how to contribute to our main code base, documentation, and more.
```

# Source Code

- [That OTTER Nav](https://github.com/That-OTTER-Nav/That-OTTER-Nav)
- [PhotonVision](https://github.com/PhotonVision/photonvision), the project it is built on

# Contact Us

To report a bug or a problem in this documentation, [submit an issue on our GitHub](https://github.com/That-OTTER-Nav/That-OTTER-Nav/issues). Please do not report problems with That OTTER Nav to the PhotonVision developers.

# License

That OTTER Nav is licensed under the [GNU GPL v3](https://www.gnu.org/licenses/gpl-3.0.en.html).

```{toctree}
:caption: Getting Started
:hidden: true
:maxdepth: 0

docs/description
docs/quick-start/index
docs/hardware/index
docs/advanced-installation/index
docs/camera-specific-configuration/index
```

```{toctree}
:caption: Pipeline Tuning and Calibration
:hidden: true
:maxdepth: 0

docs/pipelines/index
docs/apriltag-pipelines/index
docs/reflectiveAndShape/index
docs/objectDetection/index
docs/driver-mode/index
docs/calibration/calibration
docs/vio/index
```

```{toctree}
:caption: Programming Reference
:hidden: true
:maxdepth: 1

docs/programming/photonlib/index
docs/simulation/index
docs/integration/index
docs/examples/index
```

```{toctree}
:caption: Additional Resources
:hidden: true
:maxdepth: 1

docs/troubleshooting/index
docs/additional-resources/best-practices
docs/additional-resources/config
docs/additional-resources/nt-api
docs/benchmarks/index
docs/contributing/index
```

```{toctree}
:caption: PhotonVision's API Documentation
:hidden: true
:maxdepth: 1

 Java <https://javadocs.photonvision.org>

 C++ <https://cppdocs.photonvision.org/>
```
