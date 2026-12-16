#!/usr/bin/env bash
# =============================================================================
# setup.sh -- build the full simulation stack from scratch.
#
#   OMNeT++ 5.6.2  +  SUMO 1.9.2  +  ComFASE (Veins 5.2 / Plexe 3.0a2, pinned)
#   +  this project's NTN extension (NtnLinkManager + BaseProtocol patch)
#
# Tested on Ubuntu 24.04 (gcc 13, Python 3.13), 2 cores: ~25 min.
#
# Usage:   SIM_ROOT=/opt/sim ./setup.sh            # all stages
#          SIM_ROOT=/opt/sim ./setup.sh python     # only the named stage(s)
# Then:    source scripts/env.sh   (written by this script)
#
# Stages, in order (the Dockerfile runs each in its own layer, so changing
# requirements.txt or the scripts does not rebuild OMNeT++/Veins/Plexe):
#   system      apt packages
#   stack       OMNeT++, ComFASE injector, Veins          (slow, no project files)
#   reference   unmodified ComFASE Plexe (plexe_ref)      (optional, not in the default run)
#   plexe       Plexe + this project's NTN extension      (plexe_ntn/, patches/)
#   python      pip install -r requirements.txt
#   experiment  experiment directory, LEO trace, scripts/env.sh  (sim/, leo/)
#   tle         real Starlink TLEs from CelesTrak -> leo/leo_trace_real.csv
#               (leo/fetch_tle.sh; a failed download only warns)
# =============================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SIM_ROOT="${SIM_ROOT:-/opt/sim}"
COMFASE_COMMIT=d450671a37bf39e03f60cd8bba90966e17679caf
OPP=omnetpp-5.6.2
JOBS="${JOBS:-$(nproc)}"

STAGES="${*:-system stack plexe python experiment tle}"
for st in $STAGES; do
    case "$st" in system|stack|reference|plexe|python|experiment|tle) ;;
        *) echo "unknown stage: $st" >&2; exit 2 ;; esac
done
want() { [[ " $STAGES " == *" $1 "* ]]; }

mkdir -p "$SIM_ROOT"
cd "$SIM_ROOT"
export PATH="$SIM_ROOT/$OPP/bin:$PATH"

# ---------------------------------------------------------------- system -----
if want system && command -v apt-get >/dev/null; then
    SUDO=sudo; [ "$(id -u)" -eq 0 ] && SUDO=""      # e.g. inside the Docker image
    $SUDO apt-get update -qq
    $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y -qq \
        build-essential flex bison perl python3 python3-pip libxml2-dev zlib1g-dev git curl patch
fi

# ---------------------------------------------------------------- stack ------
if want stack; then
if [ ! -x "$SIM_ROOT/$OPP/bin/opp_run" ]; then
    curl -sSL "https://github.com/omnetpp/omnetpp/releases/download/$OPP/$OPP-src-linux.tgz" | tar xz
    cd "$OPP"
    # headless build: no Qt/Tk GUI, no OpenSceneGraph
    sed -i 's/^WITH_QTENV=yes/WITH_QTENV=no/; s/^WITH_TKENV=yes/WITH_TKENV=no/;
            s/^WITH_OSG=yes/WITH_OSG=no/; s/^WITH_OSGEARTH=yes/WITH_OSGEARTH=no/;
            s/^PREFER_CLANG=yes/PREFER_CLANG=no/' configure.user
    export PATH="$SIM_ROOT/$OPP/bin:$PATH"
    ./configure CXXFLAGS="-std=c++14"
    make -j"$JOBS" MODE=release
    cd "$SIM_ROOT"
fi

if [ ! -d ComFASE ]; then
    git clone -q https://github.com/das-rise/ComFASE.git
fi
cd ComFASE
git checkout -q "$COMFASE_COMMIT"

# ComFASE hard-codes its authors' install path in #include lines: make them relative
grep -rl "/opt/sim/Dev-3/comfase/src/" veins plexe comfase | xargs -r sed -i 's#/opt/sim/Dev-3/comfase/src/##'
grep -q 'comfase/src' veins/src/makefrag || echo 'CFLAGS += -I../../comfase/src' >> veins/src/makefrag

# 1) ComFASE injector (shared library)
( cd comfase/src && opp_makemake -f --deep --make-so -o comfase )
make -C comfase MODE=release -j"$JOBS"

# 2) Veins (ComFASE's copy, with the attack hooks)
( cd veins && ./configure )
make -C veins MODE=release -j"$JOBS"
cd "$SIM_ROOT"
fi

# Plexe's configure script is Python 2: port it to Python 3 (run inside a Plexe dir)
port_plexe_configure() {
python3 - <<'EOF'
import re
s = open('configure').read()
s = s.replace('#!/usr/bin/env python2', '#!/usr/bin/env python3')
s = re.sub(r"print '([^'\n]*)'( % \w+)?", lambda m: "print('%s'%s)" % (m.group(1), m.group(2) or ''), s)
s = s.replace("check_output(['env', fname]).strip()", "check_output(['env', fname]).strip().decode()")
open('configure', 'w').write(s)
EOF
}

# ---------------------------------------------------------------- reference --
# An unmodified copy of ComFASE's Plexe (plexe_ref, next to plexe), built
# without this project's NTN patch, to run ComFASE's own platooning_comfase
# example as a reference (compare_comfase.py). Only the build fixes above
# (relative includes, Python-3 configure) are applied.
if want reference; then
cd "$SIM_ROOT/ComFASE"
if [ ! -d plexe_ref ]; then
    git archive "$COMFASE_COMMIT" plexe | tar -x --transform 's#^plexe#plexe_ref#'
fi
grep -rl "/opt/sim/Dev-3/comfase/src/" plexe_ref | xargs -r sed -i 's#/opt/sim/Dev-3/comfase/src/##'
cd plexe_ref
port_plexe_configure
./configure --with-veins=../veins
grep -q 'comfase/src' src/makefrag || echo 'CFLAGS += -I../../comfase/src' >> src/makefrag
make MODE=release -j"$JOBS"
# the example includes comfase/injectorVeins/injectorV.ini, which the repo keeps elsewhere
REF=examples/platooning_comfase
mkdir -p "$REF/comfase/injectorVeins" "$REF/results"
cp ../comfase/src/comfase/injectorVeins/injectorV.ini "$REF/comfase/injectorVeins/"
cd "$SIM_ROOT"
fi

# ---------------------------------------------------------------- plexe ------
# Plexe: Python-3 configure + NTN extension
if want plexe; then
cd "$SIM_ROOT/ComFASE/plexe"
port_plexe_configure
cp -r "$HERE/plexe_ntn/ntn" src/plexe/
if ! grep -q NtnLinkManager src/plexe/protocols/BaseProtocol.h; then
    ( cd .. && patch -p1 < "$HERE/patches/plexe_baseprotocol_ntn.patch" )
fi
./configure --with-veins=../veins
grep -q 'comfase/src' src/makefrag || echo 'CFLAGS += -I../../comfase/src' >> src/makefrag
make MODE=release -j"$JOBS"
cd "$SIM_ROOT"
fi

# ---------------------------------------------------------------- python -----
if want python; then
    python3 -m pip install --break-system-packages -q -r "$HERE/requirements.txt" \
        || python3 -m pip install -q -r "$HERE/requirements.txt"
fi

# ---------------------------------------------------------------- experiment -
if want experiment; then
cd "$SIM_ROOT/ComFASE/plexe"
EXP=examples/ntn_failover
mkdir -p "$EXP/results" "$EXP/comfase/injectorVeins"
cp -r examples/platooning_comfase/sumocfg examples/platooning_comfase/config.xml "$EXP/"
cp ../comfase/src/comfase/injectorVeins/injectorV.ini "$EXP/comfase/injectorVeins/"
cp "$HERE/sim/Highway.ned" "$HERE/sim/omnetpp.ini" "$EXP/"
if [ ! -f "$HERE/leo/leo_trace.csv" ]; then
    python3 "$HERE/leo/gen_leo_trace.py" --out "$HERE/leo/leo_trace.csv"
fi
cp "$HERE/leo/leo_trace.csv" "$EXP/"

mkdir -p "$HERE/scripts"
cat > "$HERE/scripts/env.sh" <<EOF
# source this file before running run_campaign.py
export SIM_ROOT=$SIM_ROOT
export SUMO_HOME=\$(python3 -c "import sumo,os;print(os.path.dirname(sumo.__file__))")
export PATH=$SIM_ROOT/$OPP/bin:\$SUMO_HOME/bin:\$PATH
export LD_LIBRARY_PATH=$SIM_ROOT/ComFASE/comfase/src:$SIM_ROOT/ComFASE/veins/src:$SIM_ROOT/ComFASE/plexe/src:\${LD_LIBRARY_PATH:-}
EOF
fi
# ---------------------------------------------------------------- tle --------
# Real Starlink orbits: TLE snapshot (kept in leo/tle/) -> leo/leo_trace_real.csv,
# used with `run_campaign.py --leo-trace leo/leo_trace_real.csv`
if want tle; then
    "$HERE/leo/fetch_tle.sh"
fi

echo "Done ($STAGES). Next:  source $HERE/scripts/env.sh && python3 $HERE/run_campaign.py smoke"
