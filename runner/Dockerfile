# Headless LinuxCNC 2.10 uspace simulator container for CI and local testing.
# Builds LinuxCNC uspace (non-realtime POSIX simulation) and copies configs/HAL/runner.

FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
    autoconf automake build-essential ca-certificates git libboost-python-dev \
    libglib2.0-dev libgtk-3-dev libreadline-dev libtirpc-dev libudev-dev \
    libusb-1.0-0-dev meson pkg-config python3 python3-dev python3-tk \
    tcl8.6-dev tk8.6-dev libtk-img \
    && rm -rf /var/lib/apt/lists/*

ARG LCNC_REV=f6d2c4efbe7be7a5d8fd3aef4f9cd42fc2ee022f
WORKDIR /opt
RUN git clone --depth 1 https://github.com/LinuxCNC/linuxcnc.git lcnc-src \
    && cd lcnc-src \
    && git fetch --depth 1 origin "${LCNC_REV}" \
    && git checkout "${LCNC_REV}" \
    && cd src \
    && ./autogen.sh \
    && ./configure --with-realtime=uspace --disable-build-documentation-translation --without-libmodbus \
    && make -j"$(nproc)" \
    && mv /opt/lcnc-src /opt/lcnc

ENV LINUXCNC_DIR=/opt/lcnc
WORKDIR /workspace
COPY . /workspace

CMD ["python3", "runner/validate_configs.py", "--linuxcnc-dir", "/opt/lcnc"]
