# Simulation stack for the project: Ubuntu 24.04, gcc 13, Python 3.13 (venv),
# OMNeT++ 5.6.2, SUMO 1.9.2, ComFASE (Veins 5.2 / Plexe 3.0a2) + NTN extension.
#
# Build:  docker build -t awn-ntn .
# Run:    docker run --rm -v "$PWD/results:/work/src/results" awn-ntn python3 run_campaign.py smoke
# (libx11-6 … libgl1: the pip build of SUMO links against them even when run headless.)
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends software-properties-common gpg-agent ca-certificates \
 && add-apt-repository -y ppa:deadsnakes/ppa \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
        build-essential flex bison perl libxml2-dev zlib1g-dev git curl patch \
        python3.13 python3.13-venv \
        libx11-6 libxext6 libxrender1 libgl1 \
 && rm -rf /var/lib/apt/lists/*

# All Python packages (requirements.txt) go into this venv.
RUN python3.13 -m venv /opt/venv
ENV VIRTUAL_ENV=/opt/venv \
    PATH=/opt/venv/bin:$PATH \
    SIM_ROOT=/opt/sim \
    MPLCONFIGDIR=/tmp/matplotlib

WORKDIR /work/src

# One layer per setup.sh stage, slowest-changing first. Editing a file only
# rebuilds from the layer that copies it:
#   plexe_ntn/, patches/   -> Plexe rebuild (~minutes), OMNeT++/Veins/plexe_ref kept
#   requirements.txt       -> pip install only
#   sim/, leo/             -> experiment directory (and TLE trace) only
#   run_campaign.py, analysis/, README.md -> nothing but a file copy
COPY setup.sh ./
RUN ./setup.sh stack
# unmodified ComFASE Plexe, for compare_comfase.py
RUN ./setup.sh reference

COPY plexe_ntn ./plexe_ntn
COPY patches ./patches
RUN ./setup.sh plexe

COPY requirements.txt ./
RUN ./setup.sh python

COPY sim ./sim
COPY leo/gen_leo_trace.py ./leo/
RUN ./setup.sh experiment \
 && chmod -R a+rwX "$SIM_ROOT/ComFASE/plexe/examples/ntn_failover"

# real Starlink orbits: uses the newest snapshot in leo/tle/ if the repo has
# one, otherwise downloads one from CelesTrak (leo/fetch_tle.sh)
COPY leo ./leo
RUN ./setup.sh tle

# fonts for sumo-gui (view.sh); headless runs do not need them
RUN apt-get update \
 && apt-get install -y --no-install-recommends fontconfig fonts-dejavu-core \
 && rm -rf /var/lib/apt/lists/*

COPY run_campaign.py compare_comfase.py animate.py view.py profiles.py README.md ./
COPY analysis ./analysis
# results/ and figures/ are not in git: mount them from the host at run time.
RUN mkdir -p results figures && chmod a+rwx results figures

# Load scripts/env.sh (SUMO_HOME, PATH, LD_LIBRARY_PATH) before every command.
ENTRYPOINT ["bash", "-c", "source /work/src/scripts/env.sh && exec \"$@\"", "--"]
CMD ["python3", "run_campaign.py", "smoke"]
