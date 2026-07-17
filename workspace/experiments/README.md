# Experiments

From `workspace/`, configure and build the simulation:

```bash
cmake -S lib/mpc_cbf -B build/mpc-cbf -DCMAKE_BUILD_TYPE=Release
cmake --build build/mpc-cbf --target mpc_cbf_examples_MPCCBFFormationControl_example
```

Run the small two-robot example:

```bash
mkdir -p output/example_2r
LIBRARY_PATHS="$(find "$PWD/build/mpc-cbf" -type d -printf '%p:')"
LD_LIBRARY_PATH="${LIBRARY_PATHS}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
./build/mpc-cbf/mpc_cbf_examples_MPCCBFFormationControl_example \
  --config_file experiments/config/example_2r.json \
  --write_filename output/example_2r/states.json \
  --sim_runtime 60
```

To run the larger obstacle scenario, use
`experiments/config/example_10r_obstacles.json` and an output directory such
as `output/example_10r`.

Each run writes `states.json` plus `metrics.json` and `lambda2_series.json` in
the same output directory.
