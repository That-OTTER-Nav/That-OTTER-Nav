# 2D AprilTag Tuning / Tracking

## Tracking AprilTags

Before you get started tracking AprilTags, ensure that you have followed the previous sections on installation, wiring and networking. Next, open the Web UI, go to the top right card, and switch to the "AprilTag" or "ArUco" type. You should see a screen similar to the one below.

```{image} images/apriltag.png
:align: center
:alt: The dashboard with an AprilTag pipeline and two tags found
```

You are now able to detect and track AprilTags in 2D (yaw, pitch, roll, etc.). In order to get 3D data from your AprilTags, please see {ref}`here. <docs/apriltag-pipelines/3D-tracking:3D Tracking>`

## Tuning AprilTags

AprilTag pipelines come with reasonable defaults to get you up and running with tracking. However, in order to optimize your performance and accuracy, you should tune your AprilTag pipeline using the settings below. Note that the settings below are different between the AprilTag and ArUco detectors but the concepts are the same.

```{image} images/apriltag-tune.png
:align: center
:alt: The AprilTag tab with the settings of the AprilTag library
:width: 500
```

### Target Family

Target families are defined by two numbers (before and after the h). The first number is the number of bits the tag is able to encode (which means more tags are available in the respective family) and the second is the hamming distance. Hamming distance describes the ability for error correction while identifying tag ids. A high hamming distance generally means that it will be easier for a tag to be identified even if there are errors. However, as hamming distance increases, the number of available tags decreases.

The 2026 FRC game uses 36h11 tags, which can be found [here](https://github.com/AprilRobotics/apriltag-imgs/tree/2bc821edb4eb7b408d13c6a590d326d8a9ec98f3/tag36h11).

### Detector

This chooses the code that finds the tags. **NAPA** ([source](https://github.com/zwatx/NAPA)) is the default: on an Orange Pi 5 it takes about 1 ms for a 1280x780 image on one core, where the **AprilTag library**, the detector PhotonVision uses, takes about 60 ms, and it finds smaller tags. It has no decimate, blur, threads or refine edges settings, so those are only shown for the AprilTag library. The other settings mean the same for both. NAPA always looks for tags down to 16 pixels wide. Its own "fine search" is not used and is not a setting, because it found fewer tags than that.

### Decimate

Decimation (also known as down-sampling) is the process of reducing the sampling frequency of a signal (in our case, the image). Increasing decimate will lead to an increased detection rate while decreasing detection distance. We recommend keeping this at the default value.

### Blur

This controls the sigma of Gaussian blur for tag detection. In clearer terms, increasing blur will make the image blurrier, decreasing it will make it closer to the original image. We strongly recommend that you keep blur to a minimum (0) unless you have an extremely noisy image.

### Threads

Threads refers to the threads within your coprocessor's CPU. The theoretical maximum is device dependent, but we recommend that users stick to one less than the amount of CPU threads that your coprocessor has. Increasing threads will increase performance at the cost of increased CPU load, temperature increase, etc. It may take some experimentation to find the most optimal value for your system.

### Refine Edges

The edges of each polygon are adjusted to "snap to" high color differences surrounding it. It is recommended to use this in tandem with decimate as it can increase the quality of the initial estimate.

### Pose Iterations

Pose iterations represents the amount of iterations done in order for the AprilTag algorithm to converge on its pose solution(s). A smaller number between 0-100 is recommended. A smaller amount of iterations cause a more noisy set of poses when looking at the tag straight on, while higher values much more consistently stick to a (potentially wrong) pair of poses. WPILib contains many useful filter classes in order to account for a noisy tag reading.

### Max Error Bits

Max error bits, also known as hamming distance, is the number of positions at which corresponding pieces of data / tag are different. Put more generally, this is the number of bits (think of these as squares in the tag) that need to be changed / corrected in the tag to correctly detect it. A higher value means that more tags will be detected while a lower value cuts out tags that could be "questionable" in terms of detection.

We recommend a value of 0 for the 16h5 and at most 3 for the 36h11 family.

### Decision Margin Cutoff

The decision margin cutoff is how much “margin” the detector has left before it rejects a tag; increasing this rejects poorer tags. We recommend you keep this value around 30.

## What We Measured: Detectors

On an Orange Pi 5 (2026-12-30), on 1280x780 images from three simulated matches:

| | AprilTag library, PhotonVision's defaults | NAPA (default) |
|---|---:|---:|
| Time per image, one fast core | 60 ms | 1.0 ms |
| Time per image, one small core | 198 ms | 2.8 ms |
| Tag views found, of 661 that any setting found | 62 % | 83 % |
| Wrong tags | 0 | 0 |
| Two 60 FPS cameras with VIO running | 20 FPS each | 59 FPS each |
| Delay of the tag results | 65 ms | 10 ms |
| Cores in use, of 8 | 7.5 | 3.6 |

Keep NAPA unless it misses tags on your robot. On a public recording with real tags (PennCOSYVIO), it found more tags, placed them more exactly and was much faster:

| Detector | Tags found | Error in the length of a tag's edge | Time per image, one desktop core |
|---|---:|---:|---:|
| **NAPA** (default) | 75 % | 4.9 mm | 0.20 ms |
| **AprilTag library**, PhotonVision's defaults | 60 % | 6.8 mm | 10.69 ms |
| The same, **Decimate** at 2 | 38 % | 6.4 mm | 3.01 ms |
| The same, no **Decision Margin Cutoff** | 68 % | 6.8 mm | 10.69 ms |

- NAPA is not better everywhere. On recordings with tags drawn into the images it found 10 % fewer tags than the AprilTag library, with 32 % smaller corner errors.
- Decimate at 2 made the AprilTag library 3.6 times as fast, but lost over a third of the tags.
- The cutoff was 35. Without it no tag was reported that was not there, but that may differ with a pattern in view that looks like a tag.
- "Found" is out of the tags that at least one detector found. The times compare the detectors, not coprocessors. We did not test ArUco.

[How this was measured](https://github.com/That-OTTER-Nav/That-OTTER-Nav/blob/main/devTools/bench/BENCHMARKS.md#apriltag-detection-photonvision-and-napa)
