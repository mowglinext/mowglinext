FROM golang:1.25 AS build-go

RUN useradd --create-home --uid 1000 builder
COPY --chown=builder:builder . /app
WORKDIR /app
USER builder
ARG BUILD_REVISION
ARG BUILD_VERSION
ARG BUILD_TIME
RUN CGO_ENABLED=0 go build -ldflags "-s -w -X github.com/mowglinext/mowglinext/pkg/buildinfo.Revision=${BUILD_REVISION} -X github.com/mowglinext/mowglinext/pkg/buildinfo.Version=${BUILD_VERSION} -X github.com/mowglinext/mowglinext/pkg/buildinfo.BuiltAt=${BUILD_TIME}" -o mowglinext

FROM node:22 AS build-web
COPY --chown=node:node ./web /web
WORKDIR /web
USER node
ARG BUILD_REVISION
ARG BUILD_VERSION
ARG BUILD_TIME
RUN yarn && VITE_BUILD_REVISION="$BUILD_REVISION" VITE_BUILD_VERSION="$BUILD_VERSION" VITE_BUILD_TIME="$BUILD_TIME" yarn build \
 && find dist/assets -type f \( -name '*.js' -o -name '*.css' -o -name '*.json' -o -name '*.svg' -o -name '*.wasm' \) \
      -size +1024c -exec gzip -9 -k {} +

# ─── Build OpenOCD in its own stage so build tools and source stay out of runtime ─
FROM ubuntu:22.04 AS build-openocd
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates git build-essential autoconf automake pkg-config \
      texinfo libtool libjim-dev libftdi-dev libusb-1.0-0-dev \
 && rm -rf /var/lib/apt/lists/*
# openocd recursively pulls its libjaylink submodule from gitlab.zapb.de, which
# is frequently unreachable (504 / timeouts) and hard-fails the image build.
# Redirect that submodule to a GitHub mirror (verified to carry the pinned
# commit) and retry the clone a few times for transient blips.
# PINNED, and it must stay pinned. `--branch rpi-common --depth=1` tracked a
# MOVING branch, so the OpenOCD in the image was whatever that branch happened
# to be on build day. Two robots installed weeks apart got materially different
# flashing behaviour with no commit in this repo to explain it — which is
# exactly how users hit "Debug adapter doesn't support 'swd' transport" while
# the maintainer could not reproduce it.
#
# This binary is what BOTH flash paths in gui/pkg/providers/firmware.go run
# (bare `openocd`, resolved on PATH), so its ST-Link support decides whether a
# user can flash at all.
ARG OPENOCD_REF=acff23ffd100479d6481a1155123774b79a990b9
WORKDIR /build
RUN git config --global url."https://github.com/syntacore/libjaylink.git".insteadOf "https://gitlab.zapb.de/libjaylink/libjaylink.git" \
 && for i in 1 2 3; do \
      rm -rf openocd && \
      git clone --branch rpi-common https://github.com/raspberrypi/openocd.git && \
      git -C openocd checkout --detach "$OPENOCD_REF" && \
      git -C openocd submodule update --init --recursive && break || \
      { echo "openocd clone attempt $i failed, retrying..."; sleep 10; }; \
    done \
 && cd openocd \
 && ./bootstrap with-submodules \
 && ./configure --enable-ftdi --enable-sysfsgpio --enable-bcm2835gpio \
 && make -j"$(nproc)" \
 && make install \
 && strip /usr/local/bin/openocd \
 && cd /build && rm -rf openocd

# ─── Build PlatformIO CLI venv in its own stage (no python3-pip/venv in runtime) ─
# Only the PlatformIO CLI venv (~13 MB compressed) is baked into the image;
# platform/toolchain/framework packages (~340 MB compressed / >1 GB unpacked)
# are downloaded on demand on the first custom/expert firmware build into the
# persistent host-mounted `/runtime_config/.platformio` cache. Prebuilt flashes
# never need PlatformIO packages, and the custom path already required internet
# access (for `git.PlainClone` plus missing framework/scons packages).
FROM ubuntu:22.04 AS build-pio
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates python3 python3-venv python3-pip \
 && rm -rf /var/lib/apt/lists/* \
 && python3 -m venv /opt/platformio/penv \
 && /opt/platformio/penv/bin/pip install --no-cache-dir --upgrade pip \
 && /opt/platformio/penv/bin/pip install --no-cache-dir platformio

# ─── Minimal runtime image ───────────────────────────────────────────────────────
FROM ubuntu:22.04
ENV DEBIAN_FRONTEND=noninteractive
# Runtime-only packages:
# - ca-certificates: HTTPS for Go (GitHub/NTRIP/weather/notify), curl, wget, PlatformIO
# - curl: Docker Compose healthcheck (/api/health/live)
# - git: firmware/stm32/ros_usbnode/git_build_id.py version stamping during custom builds
# - libftdi1, libjim0.79, libusb-1.0-0: shared libraries linked by /usr/local/bin/openocd
# - python3, python3-distutils: runtime for /opt/platformio/penv and SCons
# - unzip, wget: Vermut firmware download/extract path (firmware.go:flashVermut)
# - util-linux: nsenter for host reboot/shutdown and GNSS stack restart
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates \
      curl \
      git \
      libftdi1 \
      libjim0.79 \
      libusb-1.0-0 \
      python3 \
      python3-distutils \
      unzip \
      util-linux \
      wget \
 && rm -rf /var/lib/apt/lists/*

COPY --from=build-openocd /usr/local/bin/openocd /usr/local/bin/openocd
COPY --from=build-openocd /usr/local/share/openocd /usr/local/share/openocd

# Fail the BUILD, not the user's robot. Running this in the FINAL stage verifies
# both ST-Link SWD support AND that all runtime shared libs/scripts are present.
# Accepts `swd` (dapdirect) OR `hla_swd` on purpose: we deliberately let openocd
# negotiate the transport rather than forcing one, because dapdirect SWD needs
# recent dongle firmware on an ST-Link V2 while a V3 always has it. Requiring
# `swd` here would re-impose exactly the V2 incompatibility this setup exists to
# avoid.
#
# `transport list` only prints the driver's capabilities and never initialises
# the adapter, so this is safe with no hardware attached.
RUN transports="$(openocd -f interface/stlink.cfg -c 'transport list' -c shutdown 2>&1)"; \
    echo "$transports"; \
    echo "$transports" | grep -qE '^[[:space:]]*(hla_)?swd$' || { \
      echo "FATAL: this openocd's ST-Link driver offers no SWD transport."; \
      echo "Neither 'swd' nor 'hla_swd' was advertised, so no ST-Link V2 or V3"; \
      echo "could flash the board. Pick a different OPENOCD_REF."; \
      exit 1; }

COPY --from=build-pio /opt/platformio/penv /opt/platformio/penv
RUN printf '%s\n' \
      '#!/bin/sh' \
      'set -e' \
      'if [ -n "${PLATFORMIO_CORE_DIR:-}" ]; then' \
      '    PIO_CACHE_DIR="$PLATFORMIO_CORE_DIR"' \
      'elif [ -d /runtime_config ] && [ -w /runtime_config ]; then' \
      '    PIO_CACHE_DIR="/runtime_config/.platformio"' \
      'else' \
      '    PIO_CACHE_DIR="/var/cache/platformio"' \
      'fi' \
      'mkdir -p "$PIO_CACHE_DIR"' \
      '# Keep ~/.platformio pointing at the active core dir so firmware pre-build hooks' \
      '# like patch_usb.py (which hardcode ~/.platformio/packages/...) patch the exact' \
      '# framework directory PlatformIO compiles against.' \
      'HOME_DIR="${HOME:-/root}"' \
      'if [ -d "$HOME_DIR" ] && [ -w "$HOME_DIR" ] && [ "$HOME_DIR/.platformio" != "$PIO_CACHE_DIR" ]; then' \
      '    if [ ! -e "$HOME_DIR/.platformio" ] || [ -L "$HOME_DIR/.platformio" ]; then' \
      '        rm -f "$HOME_DIR/.platformio"' \
      '        ln -s "$PIO_CACHE_DIR" "$HOME_DIR/.platformio"' \
      '    fi' \
      'fi' \
      'export PLATFORMIO_CORE_DIR="$PIO_CACHE_DIR"' \
      'exec /opt/platformio/penv/bin/platformio "$@"' \
    > /usr/local/bin/platformio \
 && chmod 0755 /usr/local/bin/platformio \
 && ln -s /usr/local/bin/platformio /usr/local/bin/pio \
 && if [ -x /opt/platformio/penv/bin/piodebuggdb ]; then \
      ln -s /opt/platformio/penv/bin/piodebuggdb /usr/local/bin/piodebuggdb; \
    fi \
 && PLATFORMIO_CORE_DIR=/tmp/pio-smoke platformio --version \
 && rm -rf /tmp/pio-smoke /root/.platformio

LABEL garden.mowgli.maintenance-api="1" garden.mowgli.updater-ui="1"
COPY --from=build-web /web/dist /app/web
COPY --from=build-go /app/mowglinext /app/mowglinext
COPY asserts /app/asserts
ENV WEB_DIR=/app/web
ENV DB_PATH=/app/db
WORKDIR /app
CMD ["/app/mowglinext"]
