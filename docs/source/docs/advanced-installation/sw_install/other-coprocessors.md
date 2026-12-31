# Other Debian-Based Co-Processor Installation

:::{warning}
Working with unsupported coprocessors requires some level of "know how" of your system. The install script has only been tested on Debian/Raspberry Pi OS Buster and Ubuntu Bionic. If any issues arise with your specific OS, please open an issue on our [issues page](https://github.com/That-OTTER-Nav/That-OTTER-Nav/issues).
:::

## Installing That OTTER Nav

That OTTER Nav has no install script of its own yet. On other Debian-based systems (with `apt`), use PhotonVision's to install Java and the service that starts the program with the device, then replace the program with ours:

```bash
$ wget https://raw.githubusercontent.com/PhotonVision/photonvision/main/scripts/install.sh
$ chmod +x install.sh
$ sudo ./install.sh
```

Then follow {ref}`Updating <docs/advanced-installation/sw_install/other-coprocessors:Updating That OTTER Nav>` below with the jar file from our [releases page](https://github.com/That-OTTER-Nav/That-OTTER-Nav/releases). The device keeps its own hostname and login.

:::{note}
The device needs an Internet connection for this. If you get That OTTER Nav working on another coprocessor, tell us how in an [issue](https://github.com/That-OTTER-Nav/That-OTTER-Nav/issues).
:::

For installation on any other co-processors, we recommend reading the {ref}`advanced command line documentation <docs/advanced-installation/sw_install/advanced-cmd:Advanced Command Line Usage>`.

## Updating That OTTER Nav

That OTTER Nav can be updated by downloading the latest jar file, copying it onto the processor, and restarting the service.

For example, from another computer, run the following commands. Substitute the correct username for "\[user\]" (our images use "otter")

```bash
$ scp [jar name].jar [user]@thatotternav.local:~/
$ ssh [user]@thatotternav.local
$ sudo mv [jar name].jar /opt/photonvision/photonvision.jar
$ sudo systemctl restart photonvision.service
```
