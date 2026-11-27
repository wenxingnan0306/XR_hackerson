FROM python:3.12-slim-bookworm

# Mirror overrides. The defaults point at public China mirrors because Docker Hub
# and deb.debian.org are unreliable/slow from mainland networks; override with
#   docker build --build-arg APT_MIRROR=http://deb.debian.org \
#                --build-arg PIP_INDEX_URL=https://pypi.org/simple .
ARG APT_MIRROR=https://mirrors.huaweicloud.com
ARG PIP_INDEX_URL=https://mirrors.ustc.edu.cn/pypi/simple
# Fallback index: the USTC/TUNA PyPI mirrors do not carry openai-codex(-cli-bin).
ARG PIP_EXTRA_INDEX_URL=https://pypi.org/simple

ENV DEBIAN_FRONTEND=noninteractive \
    MUJOCO_GL=egl \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PYTHONDONTWRITEBYTECODE=1

# Point apt at the mirror (bookworm uses deb822 sources; older layouts use sources.list).
RUN set -eux; \
    if [ -f /etc/apt/sources.list.d/debian.sources ]; then \
        sed -i \
            -e "s|http://deb.debian.org/debian-security|${APT_MIRROR}/debian-security|g" \
            -e "s|http://deb.debian.org/debian|${APT_MIRROR}/debian|g" \
            /etc/apt/sources.list.d/debian.sources; \
    fi; \
    if [ -f /etc/apt/sources.list ]; then \
        sed -i \
            -e "s|http://deb.debian.org/debian-security|${APT_MIRROR}/debian-security|g" \
            -e "s|http://deb.debian.org/debian|${APT_MIRROR}/debian|g" \
            /etc/apt/sources.list; \
    fi

RUN apt-get -o Acquire::Retries=10 -o Acquire::http::Timeout=60 update \
    && apt-get -o Acquire::Retries=10 -o Acquire::http::Timeout=60 install -y --no-install-recommends \
        libgl1 libegl1 libegl-mesa0 libgles2 libosmesa6 libglib2.0-0 \
        libsm6 libxext6 libxrender1 libgbm1 libstdc++6 \
        build-essential git ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /workspace

# Install the Python environment before copying the project so edits under
# 02_projects/ do not invalidate the (slow) dependency layer.
COPY workspace/requirements.txt /workspace/requirements.txt
COPY workspace/01_sources/repos/Open-RUA__uni-robot-agent /workspace/01_sources/repos/Open-RUA__uni-robot-agent

RUN python3 -m venv /workspace/.work/quanta-sim-env \
    && /workspace/.work/quanta-sim-env/bin/pip install --upgrade pip setuptools wheel \
        --index-url "${PIP_INDEX_URL}" --extra-index-url "${PIP_EXTRA_INDEX_URL}" \
        --retries 10 --timeout 120 \
    && /workspace/.work/quanta-sim-env/bin/pip install -r /workspace/requirements.txt \
        --index-url "${PIP_INDEX_URL}" --extra-index-url "${PIP_EXTRA_INDEX_URL}" \
        --retries 10 --timeout 120 \
    && /workspace/.work/quanta-sim-env/bin/pip install -e /workspace/01_sources/repos/Open-RUA__uni-robot-agent

COPY workspace/ /workspace/

# Put the venv first on PATH for login shells too: `bash -lc`, `docker exec -l`
# and CI wrappers otherwise restore the image default PATH and lose the venv.
RUN printf 'export PATH=/workspace/.work/quanta-sim-env/bin:$PATH\n' > /etc/profile.d/quanta-sim.sh \
    && chmod 0644 /etc/profile.d/quanta-sim.sh

RUN /workspace/.work/quanta-sim-env/bin/python -B /workspace/02_projects/quanta_sim/install_native.py \
    && chown -R 1000:1000 /workspace/.work

ENV PATH=/workspace/.work/quanta-sim-env/bin:$PATH
EXPOSE 8890 8891 8770 8771 8772
CMD ["bash"]
