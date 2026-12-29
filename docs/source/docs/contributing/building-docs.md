# Building the PhotonVision Documentation

To build the PhotonVision documentation, you will require [Git](https://git-scm.com) and [Python 3.6 or greater](https://www.python.org).

## Cloning the Documentation Repository

Documentation lives within the main PhotonVision repository within the `docs` sub-folder. If you are planning on contributing, it is recommended to create a fork of the [photonvision-vio repository](https://github.com/DCNemesis/photonvision-vio). To clone this fork, run the following command in a terminal window:

`git clone https://github.com/[your username]/photonvision-vio`

## Installing Python Dependencies

You must install a set of Python dependencies in order to build the documentation. To do so, you can run the following command in the docs sub-folder:

`~/photonvision/docs$ python -m pip install -r requirements.txt`

## Building the Documentation

In order to build the documentation, you can run the following command in the docs sub-folder. This will automatically build docs every time a file changes, and serves them locally at `localhost:8000` by default.

`~/photonvision/docs$ sphinx-autobuild --open-browser source source/_build/html`

## Opening the Documentation

The built documentation is located at `docs/build/html/index.html` relative to the root project directory, or can be accessed via the local web server if using sphinx-autobuild.

## Publishing

This version of the documentation is not published anywhere yet, and pull requests do not get a preview. Build it locally instead. `.readthedocs.yaml` holds the settings for [Read the Docs](https://about.readthedocs.com), the service that hosts the original documentation at `docs.photonvision.org`.

## Style Guide

PhotonVision follows the frc-docs style guide which can be found [here](https://docs.wpilib.org/en/stable/docs/contributing/style-guide.html). In order to run the linter locally (which builds on doc8 and checks for compliance with the style guide), follow the instructions [on GitHub](https://github.com/wpilibsuite/ohnoyoudidnt).
