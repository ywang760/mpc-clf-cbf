# Connectivity Maintenance and Recovery for Multi-Robot Motion Planning

This is the codebase for IROS 2026 paper *Connectivity Maintenance and Recovery for Multi-Robot Motion Planning*.

## Getting started

Clone the repository and its submodules:

```bash
git clone --recurse-submodules https://github.com/ywang760/mpc-clf-cbf.git
cd mpc-clf-cbf
```

The code requires Eigen3, Boost, GiNaC, and IBM ILOG CPLEX Optimization Studio. You can either install these dependencies natively or use the provided Docker environment.

### Docker

The Docker setup builds a local image. Before building, obtain the CPLEX installer from IBM and follow the [Docker guide](.docker/README.md).

```bash
docker compose -f .docker/docker-compose.yml up --build -d
```

The repository is mounted at `/usr/src/mpc-clf-cbf` in the container.

## Run an example

The maintained build and run instructions, including the provided two-robot and obstacle examples, are in [workspace/experiments/README.md](workspace/experiments/README.md).

Run those commands from the `workspace/` directory, either on the host with the required dependencies installed or inside the Docker container.
