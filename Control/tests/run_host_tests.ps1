# Host-only runner for Control/tests/test_control.c.
# Uses the same Swift clang-cl + VS Build Tools contract as App host tests.
# Sources are mirrored to an ASCII-only temp directory; cleanup is unconditional.
$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$base = Join-Path $env:TEMP "chess_control_ut_build"
$src = Join-Path $base "src"
$wd = Join-Path $base "obj"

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
    foreach ($d in "Control", "Protocol") {
        Copy-Item -Recurse (Join-Path $root $d) (Join-Path $src $d)
    }

    $envLines = & cmd.exe /d /c "`"$vcvars`" >nul && set"
    foreach ($line in $envLines) {
        $i = $line.IndexOf("=")
        if ($i -gt 0) { Set-Item -Path ("Env:" + $line.Substring(0, $i)) -Value $line.Substring($i + 1) }
    }

    $sources = @(
        "Control\kinematics\mecanum_kinematics.c",
        "Control\pid\pid_controller.c",
        "Control\pid\cascade_chassis_ctrl.c",
        "Control\estimator\attitude_mahony.c",
        "Control\tests\test_control.c"
    ) | ForEach-Object { Join-Path $src $_ }

    $clangArgs = @("/nologo", "/TC", "/std:c11", "/W4", "/WX", "/O2", "/D_CRT_SECURE_NO_WARNINGS",
        "/DCTRL_MECANUM_LAYOUT=0",
        "/I$src\Control", "/I$src\Protocol") +
        $sources + @("/Fe:test_control.exe")

    Push-Location $wd
    try {
        & $clangCl @clangArgs
        $compileCode = $LASTEXITCODE
        if ($compileCode -ne 0) { throw "clang-cl compile failed with exit code $compileCode" }
        & .\test_control.exe
        $runCode = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    if ($runCode -ne 0) { throw "test_control.exe failed with exit code $runCode" }
} finally {
    if (Test-Path $base) { Remove-Item -Recurse -Force $base -ErrorAction SilentlyContinue }
}
