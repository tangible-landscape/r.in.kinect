# r.in.kinect
GRASS tool for importing data from a depth camera into a GRASS raster or vector map.

This branch (`xbox-one`) supports the Kinect for Xbox One (Kinect v2) depth camera.
Other branches support the Microsoft Azure Kinect DK (`k4a`) and the Orbbec Femto Bolt (`femto-bolt`).

Run `r.in.kinect --help` for usage and options.
It is the scanning backend of the [Tangible Landscape](https://tangible-landscape.github.io/) project.

## Dependencies
 * [libfreenect2](https://github.com/OpenKinect/libfreenect2)
 * [PCL 1.15 and higher](http://pointclouds.org)
 * [OpenCV](https://opencv.org)
 * [GRASS 8.5 and higher](https://grass.osgeo.org) (cmake-based build)

## Installation
Supported platforms include Ubuntu Linux. Running r.in.kinect on any other platforms is possible but not tested.

For Ubuntu 24.04, you can use the [install shell script](https://github.com/tangible-landscape/tangible-landscape-install/blob/master/install_Ubuntu-24.04_xbox-one.sh)
to install all dependencies and r.in.kinect. It will also install the [GRASS Tangible Landscape plugin](https://github.com/tangible-landscape/grass-tangible-landscape).

Otherwise, install the dependencies following their official installation guides, then build and install r.in.kinect with `g.extension`:

    git clone --single-branch --branch xbox-one https://github.com/tangible-landscape/r.in.kinect.git
    sudo freenect2_DIR=$HOME/freenect2/lib/cmake/freenect2 \
        grass --tmp-project XY --exec \
        g.extension -s extension=r.in.kinect url=$(pwd)/r.in.kinect

`freenect2_DIR` must point to the directory containing `freenect2Config.cmake`
in your libfreenect2 installation (not needed if installed under `/usr/local`). PCL, OpenCV and GRASS
libraries are located automatically through their cmake config files. The `-s`
flag installs system-wide (under `$GISBASE`); drop it to install for the current
user only (and remove `sudo`).

To use r.in.kinect interactively for tangible modeling, also install the
[GRASS Tangible Landscape plugin](https://github.com/tangible-landscape/grass-tangible-landscape).
