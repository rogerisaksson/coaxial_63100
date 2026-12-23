# GitHub's runner of the host's gate (.github/workflows/gate.yml, its host job) as an image here, built and run by
# host/tools/dev/linux.py (run_tests.py --linux), which passes gate.yml's own choices as the arguments below:
# its Ubuntu release, its apt packages, its Python; and its processor's architecture as actions/python-versions
# names it (x64; arm64 for an arm64 image, linux.py --arch). Built of this file, host/requirements.txt,
# host/pyproject.toml and what lays MuJoCo's library (host/tools/setup/physics.py, studio.py, fetched.py) alone.
ARG RELEASE=latest
FROM ubuntu:${RELEASE}
ARG PYTHON
ARG ARCH=x64
ARG APT=""
ARG USER=runner
ARG UID=1001
ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8 RUNNER_TOOL_CACHE=/opt/hostedtoolcache
SHELL ["/bin/bash", "-euo", "pipefail", "-c"]

# The runner's image installs the archive's amd64v3 builds (its job's log: *_amd64v3.deb) - here on a processor
# of x86-64-v3, as glibc's loader tells it, else the baseline's. Then what its image brings that the gate uses -
# a compiler, git, python3 and the libraries the Pythons below link, xvfb (its readme's packages) and the GL
# libraries it brings: PyOpenGL's EGL platform loads libGL, and importing mujoco crashed without it -, and
# gate.yml's packages as .github/apt.sh installs them.
RUN if /lib64/ld-linux-x86-64.so.2 --help | grep -q 'x86-64-v3 (supported'; then \
      echo 'APT::Architecture-Variants "amd64v3";' > /etc/apt/apt.conf.d/99enable-amd64v3; fi; \
    apt-get update -qq; \
    apt-get dist-upgrade -y -qq; \
    apt-get install -y -qq --no-install-recommends build-essential ca-certificates curl git python3 sudo xvfb \
      xz-utils; \
    if [ -n "${APT}" ]; then apt-get install -y -qq ${APT}; fi; \
    rm -rf /var/lib/apt/lists/*

# The runner's user: its id, sudo without a password, the tool cache and the workspace its own.
RUN useradd --create-home --uid "${UID}" --shell /bin/bash "${USER}"; \
    echo "${USER} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/${USER}"; \
    mkdir -p "${RUNNER_TOOL_CACHE}" "/home/${USER}/work"; \
    chown -R "${USER}:" "${RUNNER_TOOL_CACHE}" "/home/${USER}/work"
USER ${USER}

# The Python setup-python takes there: actions/python-versions' build of this release, the newest of the minor,
# installed into the tool cache by its own setup.sh, run by bash as setup-python runs it.
RUN . /etc/os-release; \
    url=$(curl -fsSL --retry 5 https://raw.githubusercontent.com/actions/python-versions/main/versions-manifest.json \
      | python3 -c 'import json, sys; m, v, a = sys.argv[1:]; print(next(f["download_url"] for r in json.load(sys.stdin) if r["stable"] and r["version"].startswith(m + ".") for f in r["files"] if (f["platform"], f.get("platform_version"), f["arch"]) == ("linux", v, a)))' \
        "${PYTHON}" "${VERSION_ID}" "${ARCH}"); \
    mkdir /tmp/python; \
    curl -fsSL --retry 5 "${url}" | tar -xz -C /tmp/python; \
    (cd /tmp/python && bash ./setup.sh > /dev/null); \
    rm -rf /tmp/python

# Its environment as the inputs action (.github/actions/inputs) makes it: a virtual environment of the
# requirements and what the package's build asks, each at the version gate.yml's lock pins (host/constraints.txt,
# tools/dev/pinned.py) as the desk's and CI's are; the package itself is installed at each run.
COPY --chown=${USER} requirements.txt constraints.txt pyproject.toml /tmp/inputs/
RUN python=$(ls -d "${RUNNER_TOOL_CACHE}/Python/${PYTHON}".*/"${ARCH}"/bin/python3 | sort -V | tail -1); \
    "${python}" -m venv "/home/${USER}/.ci-venv"; \
    build=$("/home/${USER}/.ci-venv/bin/python" -c "import sys, tomllib; print(' '.join(tomllib.load(open(sys.argv[1], 'rb'))['build-system']['requires']))" /tmp/inputs/pyproject.toml); \
    "/home/${USER}/.ci-venv/bin/python" -m pip install -q --retries 10 --timeout 60 -r /tmp/inputs/requirements.txt \
      -c /tmp/inputs/constraints.txt ${build}

# MuJoCo's library with nothing contracted, as the inputs action lays it on a runner (host/tools/setup/physics.py):
# counted in the wheel's file, and built of the pinned source where it fuses products into sums on a system of
# physics.REPLACED - none yet: an arm64 image's 13 020 stay the wheel's -, by CMake as GitHub's runner brings it. The
# build is kept by its key in the engine's own cache, one image's build at it at a time, as a runner keeps it in the
# Actions cache: another line of physics.py builds no other library. The three files stand alone under a bare
# package of their names.
RUN sudo apt-get update -qq; \
    sudo apt-get install -y -qq --no-install-recommends cmake ninja-build; \
    sudo rm -rf /var/lib/apt/lists/*
COPY --chown=${USER} physics.py studio.py fetched.py /tmp/inputs/tools/setup/
RUN --mount=type=cache,target=/home/${USER}/.local/share/mujoco,uid=${UID},gid=${UID},sharing=locked \
    touch /tmp/inputs/tools/__init__.py /tmp/inputs/tools/setup/__init__.py; \
    cd /tmp/inputs; \
    "/home/${USER}/.ci-venv/bin/python" -u -c 'from tools.setup import physics; raise SystemExit(physics.uncontracted())'
ENV PATH=/home/${USER}/.ci-venv/bin:${PATH} VIRTUAL_ENV=/home/${USER}/.ci-venv CI=true
WORKDIR /home/${USER}
