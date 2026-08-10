# Agent Notes

This is a CMake C++ project. A debug build tree already exists at `cmake-build-debug`.

## Build

```bash
cd cmake-build-debug
cmake --build . --target DamiaoMotorTest -j4
```

Or build everything:

```bash
cd cmake-build-debug
cmake --build . -j4
```

## DamiaoMotorTest validation

Start the simulator (already available at `cmake-build-debug/tools/DamiaoSimulator`):

```bash
./cmake-build-debug/tools/DamiaoSimulator -ids 1 -local 8886 -remote 8887
```

Run the motor test in `direct` mode:

```bash
./cmake-build-debug/tools/DamiaoMotorTest direct --ids 1 --allow-motion --script tools/damiao_test_scripts/basic.txt --limits 12.5,50,18
```

Run in `stack` mode:

```bash
./cmake-build-debug/tools/DamiaoMotorTest stack --ids 1 --allow-motion --script tools/damiao_test_scripts/basic.txt --limits 12.5,50,18
```

The `--limits p,v,t` option sets the MIT encoder/decoder limits and is especially important when targeting `DamiaoSimulator`, which defaults to `tMax = 18.0`.

## Safety

- `enable`, `mit`, `posvel`, `vel`, and `posforce` require `--allow-motion`.
- `write` requires `--allow-write`.
- A warning is printed when `--allow-motion`/`--allow-write` is combined with a non-loopback `--remote-ip`.

## Regression scripts

Sample scripts are under `tools/damiao_test_scripts/`:

- `basic.txt` – `enable`, `status`, `mit`, `get`, `disable`, `report`.
- `direct_advanced.txt` – direct-mode `posvel`, `vel`, `posforce`.
- `advanced.txt` – stack-mode `posvel`, `vel`, `posforce`, and parameter `write`.
