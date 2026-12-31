# Installing PhotonLib

## What is PhotonLib?

PhotonLib is the C++ and Java vendor dependency that accompanies That OTTER Nav. We created this vendor dependency to make it easier for teams to retrieve vision data from their integrated vision system.

PhotonLibPy is a minimal, pure-python implementation of PhotonLib.

## Online Install - Java/C++

In WPILib VS Code, open the command palette (Ctrl+Shift+P), run **WPILib: Manage Vendor Libraries**, choose **Install new libraries (online)**, and paste this address:

```
https://that-otter-nav.github.io/that-otter-nav-maven/releases/photonlib.json
```

:::{warning}
The "PhotonLib" in WPILib's own list of vendor dependencies is the original PhotonVision's. It has no `PhotonVio`. A project can have only one of the two, so remove `vendordeps/photonlib.json` first if the original is installed.
:::

Your robot code does not change: the classes have the same names and packages. To update later, run **WPILib: Manage Vendor Libraries** and choose **Check for updates (online)**.

Refer to [The WPILib docs](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/3rd-party-libraries.html#installing-libraries) for more details on installing vendor libraries.

## Offline Install - Java/C++

Download the latest PhotonLib release from our [GitHub releases page](https://github.com/That-OTTER-Nav/That-OTTER-Nav/releases) (named in the format `photonlib-VERSION.zip`), and extract the contents to `~/wpilib/YYYY/vendordeps` (where YYYY is the year and ~ is `C:\Users\Public` on Windows). This adds PhotonLib maven artifacts to your local maven repository. PhotonLib will now also appear available in the "install vendor libraries (offline)" menu in WPILib VSCode. Refer to [the WPILib docs](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/3rd-party-libraries.html#how-does-it-work) for more details on installing vendor libraries offline.

## Install - Python

:::{note}
`photonlibpy` on PyPI is the original PhotonVision's. It reads targets from That OTTER Nav, but has no `PhotonVio`. For that, build ours from `photon-lib/py` in our repository.
:::

Add photonlibpy to `pyproject.toml`.

```toml
# Other pip packages to install
requires = [
    "photonlibpy",
]
```

See [The WPILib/RobotPy docs](https://docs.wpilib.org/en/stable/docs/software/python/pyproject_toml.html) for more information on using `pyproject.toml.`

## Install Specific Version - Java/C++

In cases where you want to test a specific version of PhotonLib, make sure you have finished the steps in Online Install - Java/C++ and then manually change the version string in the PhotonLib vendordep json file(at ``/path/to/your/project/vendordeps/photonlib.json``) to your desired version.

```{image} images/photonlib-vendordep-json.jpg
```
