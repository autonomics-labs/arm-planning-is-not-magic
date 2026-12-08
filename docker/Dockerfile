FROM ubuntu:22.04

# Avoid interactive prompts during package installation
ENV DEBIAN_FRONTEND=noninteractive

# Install system dependencies
RUN apt-get update && apt-get install -y \
    python3 \
    python3-pip \
    python3-dev \
    python3-venv \
    python3-tk \
    mesa-utils \
    build-essential \
    cmake \
    pkg-config \
    libompl-dev \
    libeigen3-dev \
    git \
    && rm -rf /var/lib/apt/lists/*

# Set Python 3 as default
RUN update-alternatives --install /usr/bin/python python /usr/bin/python3 1 && \
    update-alternatives --install /usr/bin/pip pip /usr/bin/pip3 1

# Create workspace directory
WORKDIR /workspace

# Copy only what the dependency layers below use, so editing pyproject.toml (a version
# bump, a new extra) doesn't rebuild them. The whole project is copied further down.
COPY requirements.txt ./

# Install Python dependencies
RUN pip install --no-cache-dir --upgrade pip setuptools wheel && \
    pip install --no-cache-dir -r requirements.txt

# Install OMPL Python bindings
# Try to import from system package first, fallback to pip
RUN python3 -c "import ompl" 2>/dev/null || pip install --no-cache-dir ompl || echo "Warning: OMPL Python bindings not available"

# Pin numpy<2 on purpose: this image (Python 3.10) is CI's numpy 1.x coverage, while the
# pip test matrix in .github/workflows/ci.yml gets numpy 2.x. Both are supported: this image is where
# pyproject.toml's numpy lower bound (1.26.4, the last 1.x) comes from.
RUN pip install --no-cache-dir "numpy<2"

# Install the Meshcat browser visualizer (demos 00, 03 and 05_planners_meshcat)
RUN pip install --no-cache-dir meshcat

# Test tools, so CI can run pytest in the image without installing anything at runtime
COPY .github/requirements-test.txt ./requirements-test.txt
RUN pip install --no-cache-dir pytest pytest-timeout "hypothesis>=6.100" -r requirements-test.txt

# Copy project files
COPY . /workspace/arm-planning-is-not-magic/

# Set working directory to project root
WORKDIR /workspace/arm-planning-is-not-magic

# Install the package in editable mode
RUN pip install --no-cache-dir -e .

# Set Python path
ENV PYTHONPATH=/workspace/arm-planning-is-not-magic:${PYTHONPATH}
ENV MPLBACKEND=TkAgg

# Default command
CMD ["/bin/bash"]
