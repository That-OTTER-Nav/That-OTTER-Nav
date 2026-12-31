import re
import subprocess

from setuptools import find_packages, setup

# Our tags start with the year: 2026-R303, 2027.1.0-beta-1
gitDescribeResult = (
    subprocess.check_output(["git", "describe", "--tags", "--match=20*", "--always"])
    .decode("utf-8")
    .strip()
)

# On a tag, the tag is the version. pip reads 2026-R303 as 2026.post303.
# Commits since a tag (2026-R303-3-gf922466) go behind a plus sign, as PEP 440 wants.
m = re.fullmatch(r"(20.+?)(?:-([0-9]+)-g([0-9a-f]+))?", gitDescribeResult)
if m and not re.fullmatch(r"[0-9a-f]{7,40}", gitDescribeResult):
    versionString = m.group(1)
    if m.group(2):
        versionString += f"+{m.group(2)}.g{m.group(3)}"
else:
    print("Warning, no version tag found")
    versionString = f"0.0.0+g{gitDescribeResult}"

print(f"Building version {versionString}")

# Put the version info into a python file for runtime access
with open("photonlibpy/version.py", "w", encoding="utf-8") as fp:
    fp.write(f'PHOTONLIB_VERSION="{versionString}"\n')
    fp.write(f'PHOTONVISION_VERSION="{gitDescribeResult}"\n')


descriptionStr = f"Pure-python implementation of PhotonLib for interfacing with PhotonVision on coprocessors. Implemented with PhotonVision version {gitDescribeResult} ."

setup(
    name="photonlibpy",
    packages=find_packages(),
    package_data={"photonlibpy": ["py.typed"]},
    version=versionString,
    install_requires=[
        "numpy~=2.3",
        "wpilib>=2026.2.1,<2027",
        "robotpy-wpimath>=2026.2.1,<2027",
        "robotpy-apriltag>=2026.2.1,<2027",
        "robotpy-cscore>=2026.2.1,<2027",
        "pyntcore>=2026.2.1,<2027",
        "opencv-python;platform_machine!='roborio'",
    ],
    description=descriptionStr,
    url="https://github.com/That-OTTER-Nav/That-OTTER-Nav",
    author="Photonvision Development Team",
    long_description="A Pure-python implementation of PhotonLib",
    long_description_content_type="text/markdown",
    classifiers=[
        "License :: OSI Approved :: MIT License",
    ],
)
