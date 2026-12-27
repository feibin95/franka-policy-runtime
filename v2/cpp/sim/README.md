# Native LIBERO simulation

`vla_sim` links MuJoCo 3.3.2 and macOS CGL. `VLA_NATIVE_ASSETS` selects the directory containing `black-bowl.mjb`, `integration.bin`, `initial_joint.txt`, and `gripper_current_action.txt`; its default is `../../artifacts/native-assets` relative to this directory. The captured integration state is after the reference's ten warmup actions; the initial controller joint and gripper histories are saved separately. Runtime does not use Python.

The one-time reference capture and parity replay live under `tests/parity`. To copy an existing capture into the runtime asset directory:

```sh
python cpp/tools/prepare_assets.py artifacts/native-parity artifacts/native-assets
```

Standalone build from `v2`:

```sh
cmake -S cpp/sim -B build/sim -DVLA_SITE_PACKAGES="$HOME/Documents/Codex/expert-rl-cpu-walkthrough/.venv/lib/python3.12/site-packages"
cmake --build build/sim
```

`step` applies one 20 Hz action with 25 MuJoCo substeps and returns the LIBERO bowl-on-plate success predicate. `steps()` excludes warmup; `sim_time()` includes it.
