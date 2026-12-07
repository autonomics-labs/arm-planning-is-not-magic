# Docker Setup for Arm Planning

This directory contains Docker configuration files for containerizing the arm-planning-is-not-magic development environment.

On Linux and macOS you usually don't need Docker: `pip install -e ".[all]"` installs everything, OMPL included
(see [docs/00_setup.md](../docs/00_setup.md)). Use Docker on Windows without WSL2, or if you want an isolated environment.
The [Makefile](Makefile) wraps the commands below: `make build`, `make up`, `make shell`, `make down`, `make clean`.

## Quick Start

### Build the Docker image

```bash
cd docker
docker compose build
```

Or using Docker directly:

```bash
docker build -t arm-planning-is-not-magic:latest -f Dockerfile ..
```

### Run the container

Using Docker Compose (recommended):

```bash
docker compose up -d
docker compose exec arm-planning bash
```

Or using Docker directly:

```bash
docker run -it --rm \
  -v $(pwd)/..:/workspace/arm-planning-is-not-magic \
  -w /workspace/arm-planning-is-not-magic \
  arm-planning-is-not-magic:latest \
  bash
```

### Run demos

Once inside the container:

```bash
# Run a demo
python3 demos/01_plan_and_time.py

# Run planner comparison
python3 demos/03_compare_planners.py --parameterizer toppra

# Run collision demo
python3 demos/04_collision_demo.py
```

## Development Workflow

The Docker Compose setup mounts the project directory, so changes to Python files are immediately available in the container. However, if you install new Python packages, you'll need to rebuild the image or install them inside the container.

### Installing additional packages

Inside the container:

```bash
pip install <package-name>
```

Or add to `requirements.txt` and rebuild:

```bash
docker compose build
```

## Image Details

- **Base Image**: Ubuntu 22.04
- **Python**: 3.10+
- **System Packages**: OMPL (libompl-dev), Eigen3, build tools
- **Python Packages**: numpy, scipy, toppra, ruckig, matplotlib, ompl (pip wheel), meshcat, yourdfpy, pybullet, pytest

## Troubleshooting

### OMPL not found

The image installs OMPL's Python bindings from the `ompl` pip wheel (x86_64 and aarch64 Linux). Check with
`python3 -c "import ompl"` inside the container. If that fails, rebuild without cache: `make rebuild`.

### GUI/Display issues

For demos that use matplotlib with GUI backends, you may need to:

1. Use `matplotlib.use('Agg')` for non-interactive plotting
2. Set up X11 forwarding (see commented section in docker-compose.yml)
3. Use `--headless` mode if available

### Permission issues

If you encounter permission issues with mounted volumes:

```bash
docker compose down
sudo chown -R $USER:$USER ..
docker compose up -d
```
