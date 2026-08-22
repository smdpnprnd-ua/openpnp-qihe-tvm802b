![OpenPNP Logo](https://raw.githubusercontent.com/openpnp/openpnp-logo/develop/logo_small.png)

# OpenPnP

Open Source SMT Pick and Place Hardware and Software

## Introduction

OpenPnP is a project to create the plans, prototype and software for a completely Open Source SMT
pick and place machine that anyone can afford. I believe that with the ubiquity of cheap, precise
motion control hardware, some ingenuity and plenty of Open Source software it should be possible
to build and own a fully functional SMT pick and place machine for under $1000.

## Project Status

OpenPnP is stable and in wide use. It is still under heavy development and new features are added continuously. See the [Downloads](http://openpnp.org/downloads) page to get started.

If you would like to keep up with our progress you can
[Watch this project on GitHub](http://github.com/openpnp/openpnp), check out
[our Twitter](http://twitter.com/openpnp), [join the discussion group](http://groups.google.com/group/openpnp),
or come chat with us on [Discord](https://discord.gg/EmsrFVx).

## Contributing

![Build Status](https://github.com/openpnp/openpnp/workflows/Build%20and%20Deploy%20OpenPnP/badge.svg)
[![Help Wanted](https://img.shields.io/github/issues-raw/openpnp/openpnp/help-wanted.svg?label=help-wanted&colorB=5319e7)](https://github.com/openpnp/openpnp/labels/help-wanted)
[![Bugs](https://img.shields.io/github/issues-raw/openpnp/openpnp/bug.svg?label=bugs&colorB=D9472F)](https://github.com/openpnp/openpnp/labels/bug)
[![Feature Requests](https://img.shields.io/github/issues-raw/openpnp/openpnp/feature-request.svg?label=feature-requests&colorB=bfd4f2)](https://github.com/openpnp/openpnp/labels/feature-request)
[![Enhancements](https://img.shields.io/github/issues-raw/openpnp/openpnp/enhancement.svg?label=enhancements&colorB=0052cc)](https://github.com/openpnp/openpnp/labels/enhancement)


Before starting work on a pull request, please read: https://github.com/openpnp/openpnp/wiki/Developers-Guide#contributing

Summary of guidelines:

* One pull request per issue.
* Describe the change.
* Follow the coding style.
* Include tests and documentation.
* Think of the big picture.

## Thanks

Many thanks to ej-technologies for providing a complimentary license of install4j. install4j
creates high quality, professional installers for Java applications.

More information at http://www.ej-technologies.com/products/install4j/overview.html.
# OpenPnP — Qihe TVM802B Standard

This repository contains a customized OpenPnP build for the standard
Qihe TVM802B pick-and-place machine.

The `v1.0.0` release includes the configured Windows package, runtime
dependencies, machine configuration, desktop-shortcut creator, English and
Ukrainian documentation, and a source snapshot.

TVM802-specific improvements include:

- safe feeder recovery with operator confirmation and three additional tries;
- Safe Z and Park/Home movement before feeder recovery;
- automatic board-surface Z calculation from Base Holder Z and PCB thickness;
- editable per-machine Base Holder Z (`-12.5 mm` in the supplied profile);
- Ukrainian interface terminology for feeders, cameras, axes, drivers,
  nozzle tips, and vision;
- Qihe TVM802B branding in the application title and About dialog.

Download the ready-to-run Windows package from the GitHub Releases page.
Java 21 (64-bit) is required.

## TVM802B Visual Home fiducial

The TVM802B profile uses a fixed black circular fiducial, approximately
`1.25 mm` in diameter, for repeatable X/Y coordinates after mechanical homing.
The fiducial must be attached to a fixed metal part of the machine, remain
visible to the moving camera, and be taught separately on every machine.

![Qihe TVM802B Visual Home fiducial](docs/qihe-tvm802b/visual-home-fiducial.jpg)

The coordinates stored in the supplied configuration belong to the tested
machine and must not be copied to another TVM802B without verification.

This project remains licensed under the GNU General Public License v3.0 and
retains the original OpenPnP attribution.

---
