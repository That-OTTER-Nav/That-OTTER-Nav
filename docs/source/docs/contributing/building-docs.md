# Building the OTTER Nav Documentation

To build the OTTER Nav documentation, you will require [Git](https://git-scm.com) and [Python 3.6 or greater](https://www.python.org).

## Cloning the Documentation Repository

Documentation lives within the main That OTTER Nav repository within the `docs` sub-folder. If you are planning on contributing, it is recommended to create a fork of the [That OTTER Nav repository](https://github.com/That-OTTER-Nav/That-OTTER-Nav). To clone this fork, run the following command in a terminal window:

`git clone https://github.com/[your username]/That-OTTER-Nav`

## Installing Python Dependencies

You must install a set of Python dependencies in order to build the documentation. To do so, you can run the following command in the docs sub-folder:

`~/That-OTTER-Nav/docs$ python -m pip install -r requirements.txt`

## Building the Documentation

In order to build the documentation, you can run the following command in the docs sub-folder. This will automatically build docs every time a file changes, and serves them locally at `localhost:8000` by default.

`~/That-OTTER-Nav/docs$ sphinx-autobuild --open-browser source source/_build/html`

## Opening the Documentation

The built documentation is located at `docs/source/_build/html/index.html` relative to the root project directory, or can be accessed via the local web server if using sphinx-autobuild.

## Publishing

[Read the Docs](https://about.readthedocs.com) builds and hosts the documentation, with the settings in `.readthedocs.yaml`. {ref}`Releasing <docs/contributing/developer-docs/releasing:Publishing and Releasing>` says how to connect it.

## Style Guide

That OTTER Nav follows the frc-docs style guide which can be found [here](https://docs.wpilib.org/en/stable/docs/contributing/style-guide.html). In order to run the linter locally (which builds on doc8 and checks for compliance with the style guide), follow the instructions [on GitHub](https://github.com/wpilibsuite/ohnoyoudidnt).
