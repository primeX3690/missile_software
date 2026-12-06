# rocket_X-main

This repository contains a C++ simulation core, a Rust GNC library exposed
through an FFI, and Python dashboard and Gym-related code. The repository also
contains `research_core`, a separate C++ environmental research module.

## Project layout

- `src/`, `include/`, `drivers_c/` — C++ application, headers, and C driver
  modules.
- `gnc_rust/` — Rust library and GNC code.
- `dashboard.py` — Streamlit telemetry dashboard.
- `ai_brain/` — Python Gym environment and training entry point.
- `data/` — simulation and aerodynamic data files.
- `research_core/` — standalone C++ environmental research library and tests.
- `scripts/` — build helper scripts.

## Dependencies

- Python 3 and the packages in `requirements.txt` (Streamlit, Plotly, pandas).
- Rust toolchain with Cargo for the Rust crate.
- CMake 3.20+, a C++17 compiler, and Eigen3 for the root C++/Rust executable.
- CMake 3.20+ and a C++17 compiler for the standalone `research_core` module.

## Run the dashboard

From the repository root in PowerShell:

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
python -m streamlit run dashboard.py
```

The current dashboard implementation listens for local UDP telemetry on
`127.0.0.1:8080`; it is not an offline log-playback dashboard.

## Build and test the standalone research core

From the repository root in PowerShell:

```powershell
cmake -S .\research_core -B .\research_core\build -DCMAKE_BUILD_TYPE=Release
cmake --build .\research_core\build --config Release --parallel 2
ctest --test-dir .\research_core\build -C Release --output-on-failure
```

The root C++/Rust executable has separate build requirements and platform
assumptions in the root `CMakeLists.txt`.
