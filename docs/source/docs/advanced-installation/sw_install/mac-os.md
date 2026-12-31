# Mac OS Installation

:::{warning}
Due to current [cscore](https://github.com/wpilibsuite/allwpilib/tree/main/cscore) restrictions, the OTTER Nav server backend may have issues running macOS.
:::

:::{note}
You do not need to install That OTTER Nav on a Mac in order to access the webdashboard (assuming you are using an external coprocessor like a Raspberry Pi).
:::

VERY Limited macOS support is available.

## Installing Java

That OTTER Nav requires a JDK installed and on the system path. JDK 17 is needed (different versions will not work). You may already have this if you have installed WPILib 2026+. If not, [download and install it from here](https://adoptium.net/temurin/releases?version=17).

:::{warning}
Using a JDK other than JDK17 will cause issues when running That OTTER Nav and is not supported.
:::

## Downloading the Latest Stable Release of That OTTER Nav

Go to the [GitHub releases page](https://github.com/That-OTTER-Nav/That-OTTER-Nav/releases) and download the relevant .jar file for your coprocessor.

:::{note}
If you have an M Series Mac, download the macarm64.jar file.

If you have an Intel based Mac, download the macx64.jar file.
:::

:::{warning}
Be careful to pick the latest stable release. "Draft" or "Pre-Release" versions are not stable and often have bugs.
:::

## Running That OTTER Nav

To run That OTTER Nav, open a terminal window of your choice and run the following command:

```
$ java -jar /path/to/that-otter-nav-xxx.jar
```

:::{warning}
Due to current [cscore](https://github.com/wpilibsuite/allwpilib/tree/main/cscore) restrictions, the OTTER Nav using test mode is all that is known to work currently.
:::

## Accessing the OTTER Nav Interface

Once the Java backend is up and running, you can access the main vision interface by navigating to `localhost:5800` inside your browser.

:::{warning}
Due to current [cscore](https://github.com/wpilibsuite/allwpilib/tree/main/cscore) restrictions, it is unlikely any streams will open from real webcams.
:::
