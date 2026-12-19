# DR-CBF (IROS 2026): nominal CBF vs distributionally robust CBF for a UR3 arm
# avoiding randomly moving spherical obstacles, in PyBullet (headless, CPU only).
#
# Build:   docker build -t osrr/robotic-manipulators__dr-cbf:demo .
#
# Run the headless demo (paired trials of both methods, prints [demo] RESULT: PASS|FAIL):
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/robotic-manipulators__dr-cbf:demo
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_TRIALS=100 -e DEMO_SIGMAS=0.01,0.05,0.1 \
#              osrr/robotic-manipulators__dr-cbf:demo
#          (DEMO_TRIALS: trials per method and noise level; DEMO_SIGMAS: vision noise levels;
#           DEMO_OUT: folder for the per-trial CSV, default a fresh temporary folder;
#           DEMO_REALTIME=1 keeps the authors' time.sleep(dt) per step)
#
# The authors' own scripts (GUI single trial needs X11; the multiple-trial scripts loop
# forever after printing their results, so stop them with Ctrl-C or `timeout`):
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/robotic-manipulators__dr-cbf:demo \
#              timeout 3600 python3 /opt/drcbf/src/DR_CBF_multiple_trials.py
#
# The code loads "../../UR3/urdf/UR3.urdf" relative to the working directory, so the
# working directory is /opt/drcbf/src/src (two levels below the repository root).

FROM python:3.13-slim

ENV PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    MPLBACKEND=Agg \
    PYTHONUNBUFFERED=1 \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends build-essential curl \
    && rm -rf /var/lib/apt/lists/*

RUN pip install numpy==2.1.3 scipy==1.15.3 matplotlib==3.10.0 setuptools

# PyBullet 3.2.7 (the version the README names) has no CPython 3.13 wheel: build the sdist,
# with its parallel compile limited to 3 jobs, and without build isolation so that it sees
# NumPy and enables PYBULLET_USE_NUMPY (camera.py needs getCameraImage to return arrays);
# GCC 14 turns an old PyArray_DATA pointer-type warning into an error, so demote it.
RUN curl -fsSL -o /tmp/pybullet.tar.gz \
        https://files.pythonhosted.org/packages/source/p/pybullet/pybullet-3.2.7.tar.gz \
    && mkdir /tmp/pybullet && tar xzf /tmp/pybullet.tar.gz -C /tmp/pybullet --strip-components=1 \
    && sed -i 's/N = 2 \* multiprocessing.cpu_count()/N = 3/' /tmp/pybullet/setup.py \
    && CFLAGS="-Wno-error=incompatible-pointer-types" pip install --no-build-isolation /tmp/pybullet \
    && rm -rf /tmp/pybullet /tmp/pybullet.tar.gz

COPY . /opt/drcbf

RUN useradd -m -u 1000 demo
USER demo
ENV PYTHONPATH=/opt/drcbf/src
WORKDIR /opt/drcbf/src/src

CMD ["python3", "/opt/drcbf/docker/run_demo.py"]
