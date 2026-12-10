# Upstream Unicorn patches (vendored)

These seven patches are copied unchanged from the digiemu project
(https://github.com/elekloader/digiemu, `patches/`, commit `6f2d619`),
licensed GPL-2.0 (see `LICENSE` in this folder). They are kept here so
`tools/build_unicorn.sh` can build the plugin's `unicorn.dll` from this
repository alone; the script verifies each file against the SHA-256 the
upstream's own installer (`tools/install-patched-unicorn.ps1`) pins.

Order (each applies on top of the ones before it):

1. unicorn-2.1.4-m68k-hook-ccr-sync.patch
2. unicorn-2.1.4-m68k-emac-mac-load.patch
3. unicorn-2.1.4-m68k-emac-modes.patch
4. unicorn-2.1.4-m68k-fast-mem.patch
5. unicorn-2.1.4-m68k-digikit-accel.patch
6. unicorn-2.1.4-m68k-digikit-speed.patch
7. unicorn-2.1.4-tcg-aarch64-addsub2.patch

This project's own patch, `../unicorn-2.1.4-m68k-digikit-dsp.patch`, goes on
top of all seven.
