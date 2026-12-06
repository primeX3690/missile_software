$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
$Build = Join-Path $Root "research_core/build"

cmake -S (Join-Path $Root "research_core") -B $Build -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { throw "CMake configure failed" }

cmake --build $Build --config Release --parallel 2
if ($LASTEXITCODE -ne 0) { throw "Build failed" }

ctest --test-dir $Build -C Release --output-on-failure
if ($LASTEXITCODE -ne 0) { throw "Tests failed" }
