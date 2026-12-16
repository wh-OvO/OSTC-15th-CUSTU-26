param(
    [ValidateSet("WIT_UART", "SPI2_ICM42688")]
    [string]$Backend = "WIT_UART"
)

# Host-only integration test runner for Windows + Visual Studio Build Tools +
# Swift clang-cl. Sources are mirrored to an ASCII-only %TEMP% path because
# clang-cl on Windows cannot re-open source files below non-ASCII directories.
# Everything temporary is removed in finally{}.

$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$base = Join-Path $env:TEMP "chess_app_it_build"
$src = Join-Path $base "src"
$wd = Join-Path $base ("obj_" + $Backend)

function Find-VcVars64 {
    if ($env:VCVARS64_BAT -and (Test-Path $env:VCVARS64_BAT)) { return $env:VCVARS64_BAT }
    $vswhere = Join-Path ${env:ProgramFiles(x86)} "Microsoft Visual Studio\Installer\vswhere.exe"
    if (Test-Path $vswhere) {
        $install = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
        if ($install) {
            $bat = Join-Path $install.Trim() "VC\Auxiliary\Build\vcvars64.bat"
            if (Test-Path $bat) { return $bat }
        }
    }
    $candidates = @(
        "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat",
        "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat",
        "C:\Program Files\Microsoft Visual Studio\2022\Professional\VC\Auxiliary\Build\vcvars64.bat",
        "C:\Program Files\Microsoft Visual Studio\2022\Enterprise\VC\Auxiliary\Build\vcvars64.bat"
    )
    foreach ($c in $candidates) { if (Test-Path $c) { return $c } }
    throw "vcvars64.bat not found; install Visual Studio Build Tools or set VCVARS64_BAT."
}

try {
    $clangCl = (Get-Command clang-cl.exe -ErrorAction SilentlyContinue).Source
    if (-not $clangCl) { throw "clang-cl.exe not found on PATH." }
    $vcvars = Find-VcVars64

    if (Test-Path $base) { Remove-Item -Recurse -Force $base }
    New-Item -ItemType Directory -Force -Path $src, $wd | Out-Null
    foreach ($d in "Protocol", "Control", "BSP", "App", "Core") {
        Copy-Item -Recurse (Join-Path $root $d) (Join-Path $src $d)
    }

    $envLines = & cmd.exe /d /c "`"$vcvars`" >nul && set"
    foreach ($line in $envLines) {
        $i = $line.IndexOf("=")
        if ($i -gt 0) { Set-Item -Path ("Env:" + $line.Substring(0, $i)) -Value $line.Substring($i + 1) }
    }

    $sources = @()
    $sources += Get-ChildItem (Join-Path $src "Protocol") -Filter *.c | ForEach-Object { $_.FullName }
    $sources += @(
        "Control\kinematics\mecanum_kinematics.c",
        "Control\pid\pid_controller.c",
        "Control\pid\cascade_chassis_ctrl.c",
        "Control\estimator\attitude_mahony.c"
    ) | ForEach-Object { Join-Path $src $_ }
    # Instrumented HAL double replaces BSP/bsp_hal_stub.c at the HAL boundary.
    $sources += Get-ChildItem (Join-Path $src "BSP") -Recurse -Filter *.c |
        Where-Object { $_.Name -ne "bsp_hal_stub.c" } | ForEach-Object { $_.FullName }
    $sources += Get-ChildItem (Join-Path $src "App") -Filter *.c | ForEach-Object { $_.FullName }
    $sources += @("App\tests\hal_fake.c", "App\tests\test_app_integration.c") |
        ForEach-Object { Join-Path $src $_ }

    if ($Backend -eq "WIT_UART") {
        $defs = @("/DAPP_IMU_BACKEND=WIT_UART", "/DBSP_IMU_BACKEND_WIT_UART=1", "/DBSP_IMU_BACKEND_SPI2_ICM42688=0")
    } else {
        $defs = @("/DAPP_IMU_BACKEND=SPI2_ICM42688", "/DBSP_IMU_BACKEND_WIT_UART=0", "/DBSP_IMU_BACKEND_SPI2_ICM42688=1")
    }

    $clangArgs = @("/nologo", "/TC", "/std:c11", "/W4", "/WX", "/O2", "/Zi", "/D_CRT_SECURE_NO_WARNINGS") +
        $defs +
        @("/DAPP_MECANUM_LAYOUT=TOP_X", "/DCTRL_MECANUM_LAYOUT=0", "/DAPP_ENABLE_VOFA_STREAM=1",
          "/DAPP_ENABLE_I2C_RECOVERY_CHECK=1", "/DAPP_ENABLE_UART1_BACKUP=1",
          "/I$src\App", "/I$src\Protocol", "/I$src\Control", "/I$src\BSP", "/I$src\App\tests") +
        $sources + @("/Fe:test_app_integration.exe")

    Push-Location $wd
    try {
        & $clangCl @clangArgs
        $compileCode = $LASTEXITCODE
        if ($compileCode -ne 0) { throw "clang-cl compile failed with exit code $compileCode" }
        & .\test_app_integration.exe
        $runCode = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    if ($runCode -ne 0) { throw "test_app_integration.exe failed with exit code $runCode" }
} finally {
    if (Test-Path $base) { Remove-Item -Recurse -Force $base -ErrorAction SilentlyContinue }
}
