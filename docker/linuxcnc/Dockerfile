# Controller container: LinuxCNC 2.9.4 (uspace) from Debian 13 "trixie" + the stdlib gateway.
FROM debian:trixie

ARG DEBIAN_FRONTEND=noninteractive
ARG CNC_UID=1000
ARG CNC_GID=1000

RUN apt-get update && apt-get install -y --no-install-recommends \
        linuxcnc-uspace \
        python3 \
        python3-yaml \
        procps \
        iproute2 \
        curl \
        ca-certificates \
        git \
        xauth \
    && rm -rf /var/lib/apt/lists/*

# LinuxCNC runs as a regular user. The repository's linuxcnc/ directory is mounted at /home/cnc/cnc_demo.
RUN groupadd --gid ${CNC_GID} cnc \
    && useradd --uid ${CNC_UID} --gid ${CNC_GID} --create-home --shell /bin/bash cnc

USER cnc
WORKDIR /home/cnc
CMD ["sleep", "infinity"]
