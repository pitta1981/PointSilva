# Build the same release locally and on GitHub Actions (Windows x64).
param(
    [ValidateSet('all', 'dependencies', 'build', 'package')]
    [string]$Phase = 'all'
)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
function Invoke-Checked {
    param([string]$Program, [string[]]$Arguments)
    & $Program @Arguments
    if ($LASTEXITCODE -ne 0) { throw "$Program failed with exit code $LASTEXITCODE" }
}
$buildType = if ($env:BUILD_TYPE) { $env:BUILD_TYPE } else { 'Release' }
$qtVersion = if ($env:QT_VERSION) { $env:QT_VERSION } else { '6.10.2' }
$vtkVersion = if ($env:VTK_VERSION) { $env:VTK_VERSION } else { '9.6.0' }
$jobs = if ($env:BUILD_JOBS) { $env:BUILD_JOBS } else { '3' }
if ([System.Runtime.InteropServices.RuntimeInformation]::OSArchitecture.ToString() -ne 'X64') {
    throw 'Only Windows x64 is supported.'
}
$env:OOC_PDAL_PREFIX = "$PSScriptRoot/.deps/vcpkg/installed/release"
$env:ONNXRUNTIME_ROOT = "$PSScriptRoot/.deps/onnxruntime-win-x64-1.23.2"
if (!$env:VCPKG_BINARY_SOURCES) { $env:VCPKG_BINARY_SOURCES = "clear;files,$PSScriptRoot/.cache/vcpkg,readwrite" }
if ($env:QT_ROOT_DIR) {
    if (!(Test-Path "$env:QT_ROOT_DIR/lib/cmake/Qt6/Qt6Config.cmake")) {
        throw 'Qt6Config.cmake not found under QT_ROOT_DIR.'
    }
}
if ($Phase -in @('all', 'dependencies')) {
    Invoke-Checked -Program git -Arguments @('submodule', 'update', '--init', '--recursive')
    New-Item -ItemType Directory -Force .deps/triplets, .cache/vcpkg | Out-Null
    if (!(Test-Path .deps/vcpkg/.git)) {
        if (Test-Path .deps/vcpkg) { throw '.deps/vcpkg exists but is not a Git checkout.' }
        Invoke-Checked -Program git -Arguments @('clone', '--branch', '2025.10.17', '--depth', '1', 'https://github.com/microsoft/vcpkg.git', '.deps/vcpkg')
    }
    $head = & git -C .deps/vcpkg rev-parse HEAD
    if ($LASTEXITCODE -ne 0) { throw 'Cannot read vcpkg HEAD.' }
    $expected = & git -C .deps/vcpkg rev-parse '2025.10.17^{commit}'
    if ($LASTEXITCODE -ne 0 -or $head -ne $expected) { throw 'Expected vcpkg 2025.10.17 in .deps/vcpkg.' }
    Invoke-Checked -Program git -Arguments @('-C', '.deps/vcpkg', 'fetch', '--depth', '1', 'origin', 'c6ce9a33bfc559512901ccf71bcfdc947ae34f63')
    Invoke-Checked -Program git -Arguments @('-C', '.deps/vcpkg', 'checkout', 'FETCH_HEAD', '--', 'ports/json-schema-validator')
    # Reapply idempotently: newer clang-tidy cannot parse H3 4.3.0's configuration.
    $port = '.deps/vcpkg/ports/h3/portfile.cmake'
    $content = Get-Content -Raw $port
    if (!$content.Contains('-DENABLE_LINTING=OFF')) {
        $content = $content.Replace('-DBUILD_TESTING=OFF', '-DBUILD_TESTING=OFF -DENABLE_LINTING=OFF')
        Set-Content -Path $port -Value $content -Encoding ASCII -NoNewline
    }
    @'
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE dynamic)
set(VCPKG_LIBRARY_LINKAGE dynamic)
set(VCPKG_BUILD_TYPE release)
'@ | Set-Content .deps/triplets/release.cmake -Encoding ASCII
    Invoke-Checked -Program ./.deps/vcpkg/bootstrap-vcpkg.bat -Arguments @('-disableMetrics')
    Invoke-Checked -Program ./.deps/vcpkg/vcpkg.exe -Arguments @('install', 'pdal[core]:release', "--overlay-triplets=$PSScriptRoot/.deps/triplets", '--disable-metrics')
    $archive = '.deps/onnxruntime-win-x64-1.23.2.zip'
    if (!(Test-Path $archive)) {
        Invoke-Checked -Program curl.exe -Arguments @('--fail', '--location', '--retry', '3', 'https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-win-x64-1.23.2.zip', '-o', "$archive.part")
        Move-Item "$archive.part" $archive
    }
    if ((Get-FileHash $archive -Algorithm SHA256).Hash -ne '0b38df9af21834e41e73d602d90db5cb06dbd1ca618948b8f1d66d607ac9f3cd') {
        throw "Checksum mismatch: $archive"
    }
    Invoke-Checked -Program cmake -Arguments @('-E', 'chdir', '.deps', 'cmake', '-E', 'tar', 'xf', 'onnxruntime-win-x64-1.23.2.zip')
}
if ($Phase -in @('all', 'build')) {
    Invoke-Checked -Program cargo -Arguments @('--version')
    $qtArgs = @()
    if ($env:QT_ROOT_DIR) { $qtArgs += "-DQt6_DIR=$env:QT_ROOT_DIR/lib/cmake/Qt6" }
    Invoke-Checked -Program cmake -Arguments (@('-S', '.', '-B', 'build-release', "-DCMAKE_BUILD_TYPE=$buildType", "-DOOC_DEPS_JOBS=$jobs", '-DOOC_PACKAGE=ON', '-DOOC_FETCH_DEPENDENCIES=ON', "-DOOC_QT_VERSION=$qtVersion", "-DOOC_VTK_VERSION=$vtkVersion",
        "-DCMAKE_PREFIX_PATH=$env:OOC_PDAL_PREFIX;$env:QT_ROOT_DIR;$PSScriptRoot/build-release/_deps/install/qt-$qtVersion;$PSScriptRoot/build-release/_deps/install/vtk-$vtkVersion") + $qtArgs)
    Invoke-Checked -Program cmake -Arguments @('--build', 'build-release', '--config', $buildType, '--parallel', $jobs)
}
if ($Phase -in @('all', 'package')) {
    $config = 'build-release/CPackConfig.cmake'
    if (!(Test-Path $config)) { $config = 'build-release/app/CPackConfig.cmake' }
    Invoke-Checked -Program cpack -Arguments @('--config', $config, '-C', $buildType, '-B', 'dist')
}
