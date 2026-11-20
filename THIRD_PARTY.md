# Third-party components and provenance

This file records dependencies and reference material. It is not a substitute
for legal review or the original license texts.

## MAVLink generated C headers

- Location: `lib/mavlink/`
- Upstream: <https://github.com/mavlink/c_library_v2>
- Recorded revision: `ee5827fcb834bf9e149dc2317fd444e4d1ef9d2e`
- Protocol/dialect: MAVLink 2, `common`
- Revision record: `lib/mavlink/UPSTREAM_REVISION.txt`

These are generated upstream headers. Review and preserve the applicable
MAVLink/mavgen licensing terms before a public release.

## C-DAC VEGA / ARIES material

The local `arduino/` board package and `vega-sdk-master/` reference snapshot
are intentionally ignored and must not be pushed. Developers install the VEGA
board package/toolchain independently.

Some retained low-level startup, linker, configuration, and legacy driver code
originated from or was validated against C-DAC VEGA material. Individual files
contain their original notices. The SDK snapshot states MIT while some older
driver files contain GPLv3 notices. Resolve the top-level licensing policy and
remove or isolate unused legacy files before a public release.

## PX4

PX4 architecture and GPS driver methodology were consulted as design
references. PX4 source is not linked into this firmware and no PX4 repository
snapshot is included. Relevant concepts include device IDs, bounded scheduled
work, typed publish/subscribe data, validation, calibration association, and
u-blox recovery/configuration methodology.

## Python tools

Pinned direct dependencies are listed in `tools/requirements.txt`:

- pymavlink 2.4.50
- pyserial 3.5

Create a local virtual environment; do not commit it.
