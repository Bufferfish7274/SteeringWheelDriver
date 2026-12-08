$ErrorActionPreference = "Stop"

$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot "..\..\..")).Path
$appPath = Join-Path $projectRoot "App"
$libPath = Join-Path $projectRoot "Lib"
$stubPath = Join-Path $PSScriptRoot "stubs"
$source = Join-Path $PSScriptRoot "test_app.cpp"
$sources = @(
    (Join-Path $appPath "WheelApp.cpp")
    (Join-Path $appPath "WheelAppApi.cpp")
    (Join-Path $appPath "ProductionController.cpp")
    (Join-Path $appPath "Telemetry.cpp")
    (Join-Path $appPath "StatusLeds.cpp")
    (Join-Path $libPath "GM6020.cpp")
    (Join-Path $libPath "VESC.cpp")
    (Join-Path $libPath "MasterCan.cpp")
    (Join-Path $libPath "Pid.cpp")
    (Join-Path $libPath "BspCan.cpp")
    (Join-Path $libPath "AngleOpt.cpp")
)

function Invoke-AppTest(
    [int]$DebugBuild,
    [int]$ProductionUseRamp)
{
    $exe = Join-Path $env:TEMP `
        "app_$($DebugBuild)_$($ProductionUseRamp)_host_test.exe"
    $testSources = @($sources)
    if ($DebugBuild -ne 0) {
        $testSources += Join-Path $appPath "WheelDebug.cpp"
        $testSources += Join-Path $appPath "DebugController.cpp"
    }
    if (($DebugBuild -ne 0) -or ($ProductionUseRamp -ne 0)) {
        $testSources += Join-Path $libPath "SetpointRamp.cpp"
    }

    & g++ `
        -std=c++17 `
        -Wall `
        -Wextra `
        -Werror `
        -fno-exceptions `
        -fno-rtti `
        "-DWHEEL_BUILD_DEBUG=$DebugBuild" `
        "-DWHEEL_PRODUCTION_USE_RAMP=$ProductionUseRamp" `
        -I $stubPath `
        -I $appPath `
        -I $libPath `
        $source `
        $testSources `
        -lm `
        -o $exe

    if ($LASTEXITCODE -ne 0) {
        $script:appTestExitCode = $LASTEXITCODE
        return
    }

    try {
        & $exe
        $script:appTestExitCode = $LASTEXITCODE
    }
    finally {
        Remove-Item -LiteralPath $exe -Force -ErrorAction SilentlyContinue
    }
}

$script:appTestExitCode = 1
$cases = @(
    @(1, 1),
    @(1, 0),
    @(0, 1),
    @(0, 0)
)

foreach ($case in $cases) {
    Invoke-AppTest $case[0] $case[1]
    if ($script:appTestExitCode -ne 0) {
        break
    }
}

exit $script:appTestExitCode
