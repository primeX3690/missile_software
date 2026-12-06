# Aerospace Environmental Research Core

This is an isolated C++17 research module for atmospheric properties and reproducible wind disturbances. It is deliberately independent of the original GNC, target-guidance, fin, PWM, and actuator code.

## Requirements

- CMake 3.20+
- C++17 compiler (MSVC, GCC, or Clang)

No Python, Eigen, Rust, or network access is required.

## Windows PowerShell

From the extracted project root:

```powershell
.\scripts\build_research_core.ps1
```

Or manually:

```powershell
cmake -S .\research_core -B .\research_core\build -DCMAKE_BUILD_TYPE=Release
cmake --build .\research_core\build --config Release --parallel 2
ctest --test-dir .\research_core\build -C Release --output-on-failure
```

The original root build is not a supported validation target in this package. See `docs/ENGINEERING_AUDIT_AND_SCOPE.md` for the source audit and limitations.
