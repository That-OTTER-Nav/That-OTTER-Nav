# Installing PhotonLib

## What is PhotonLib?

PhotonLib is the library your robot code uses to read targets and poses from That OTTER Nav. It comes for Java, C++ and Python.

That OTTER Nav has its own version. It is fully compatible with PhotonVision's PhotonLib and adds `PhotonVio`, which reads the pose from {ref}`VIO <docs/vio/index:Visual-Inertial Odometry (VIO)>`. Install ours, as described here, and not the original.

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

Our Python version is not on PyPI, so build it once on your computer. You need Python and Git.

1. Get the release's source, and build the package:

   ```
   git clone --branch 2026-R303 https://github.com/That-OTTER-Nav/That-OTTER-Nav.git
   cd That-OTTER-Nav/photon-lib/py
   pip install setuptools wheel
   python setup.py bdist_wheel
   ```

2. Tell `pip` to look for packages in this folder too. Run this in the same folder:

   - **Windows:** `enableUsingDevBuilds.bat`
   - **macOS and Linux:** `python3 -m pip config set global.find-links "$PWD/dist"`

   To undo it, run `pip config unset global.find-links`.
3. In your robot project's `pyproject.toml`, ask for our version by its number:

   ```toml
   requires = [
       "photonlibpy==2026.post303",
   ]
   ```

:::{warning}
Don't leave out the version. `photonlibpy` on PyPI is the original PhotonVision's, which has no `PhotonVio`. Without `==2026.post303`, `pip` takes that one, even after you have built ours.
:::

`2026.post303` is how Python writes our release number, 2026-R303. See [the RobotPy docs](https://docs.wpilib.org/en/stable/docs/software/python/pyproject_toml.html) for more about `pyproject.toml`.

## Install Specific Version - Java/C++

Use the same version of PhotonLib as on the coprocessor. To change it, install PhotonLib as above, then open `vendordeps/photonlib.json` in your robot project and replace **every** `"version"` with the one you want. They look like this:

```json
"javaDependencies": [
  {
    "groupId": "io.github.that-otter-nav",
    "artifactId": "photonlib-java",
    "version": "2026-R303"
  },
```

If `groupId` says `org.photonvision`, the project has the original PhotonLib. Delete the file and install ours.
