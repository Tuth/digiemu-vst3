# digiemu-vst3

An **unofficial** VST3 instrument (Windows, 64-bit) that runs the Elektron
Digitone mk1 and Digitakt mk1 firmware inside a DAW. It is a native C++ port
of [digiemu](https://github.com/elekloader/digiemu) by elekloader: the real
firmware on an emulated ColdFire CPU, with the device's own screen, keys and
encoders.

Not affiliated with Elektron. **It contains no Elektron firmware and no factory
samples - you bring your own.**

## Install

1. Copy the `digiemu.vst3` folder into `C:\Program Files\Common Files\VST3`
   (or any folder your DAW scans). It is one binary; nothing else is needed.
2. Get the firmware (`.syx`) from Elektron's website: Digitone OS 1.44 or
   Digitakt OS 1.53.
3. Either set the firmware up once in the standalone digiemu, or put the `.syx`
   in a folder of its own, named after the device
   (`...\firmware\dt1-1.53\Digitakt_OS1.53.syx`; `dn1-...` for the Digitone).
4. Load the plugin, click **FIRMWARE** and pick that folder. With only a `.syx`
   the plugin does the firmware's own first boot, once (a minute or two).

The Digitakt is a sampler: with an empty +Drive it is silent until you give it
samples (**Load samples**).

**Back up any +Drive image you care about: the plugin writes it in place, as a
real SD card.**

For a bug report, set the environment variable `DIGIEMU_LOG=1`: the plugin then
writes `%TEMP%\digiemu-plugin.log`. Otherwise it writes no log.

## Build

Visual Studio 2022, CMake, Git Bash:

    git clone --recursive <this repository>
    bash tools/build_unicorn.sh --static
    bash tools/build_capstone.sh
    bash vst3/build_release.sh

`engine/` is the emulator, `patches/` the changes to Unicorn (its CPU core),
`vst3/` the plugin's build.

## Licence

GPL-2.0, as digiemu and Unicorn/QEMU are; see [LICENSE](LICENSE) and
[THIRD-PARTY.md](THIRD-PARTY.md).
