# Docker Usage

## Building the container

A `.docker` directory is included in the root of the repository. This directory contains the `Dockerfile` and any other necessary files for building the container. The `Dockerfile` specifies the base image and the dependencies required to run the code.

To use CPLEX, obtain the installer directly from IBM before building the image.

### Including IBM ILOG CPLEX Optimization Studio

To build the image with CPLEX support:

1. Obtain CPLEX directly from IBM.
2. Create `.docker/cplex` and place the Linux installer in that directory.
3. Build the image from the repository root:

```bash
docker compose -f .docker/docker-compose.yml build
```

For example:

```
.docker
├── cplex
│   ├── cplex_studioXXXX.linux-x86-64.bin
│   └── cplex.installer.properties
```

The installer is ignored by Git and is removed from the final container filesystem after installation.

## Running the container

After building, start the local development container from the repository root:

```bash
docker compose -f .docker/docker-compose.yml up -d
```

The repository is mounted at `/usr/src/mpc-clf-cbf`. Follow the [experiment guide](../workspace/experiments/README.md) from inside the container to build and run an example.
