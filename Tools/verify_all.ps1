param(
    [string]$LogDir = (Join-Path $env:TEMP ("chess_verify_" + (Get-Date -Format "yyyyMMdd-HHmmss"))),
    [switch]$SkipFirmware,
    [switch]$SkipStubs,
    [switch]$SkipTuning
)

# One-command regression gate for the chess robot firmware.
# Runs the real STM32F407 firmware build, host integration tests, Control
# unit tests, protocol/mock checks, and the offline wheel-tuning prototype.
# Logs go to -LogDir (default: a fresh directory under %TEMP%); generated
# files under the repository are limited to normal ignored build outputs.

$ErrorActionPreference = "Stop"
$root = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path
Set-Location -LiteralPath $root
New-Item -ItemType Directory -Force -Path $LogDir | Out-Null
$script:Failures = 0
$script:Summary = @()

function Invoke-GateStep {
    param(
        [Parameter(Mandatory = $true)][string]$Name,
        [Parameter(Mandatory = $true)][scriptblock]$Action
    )
    $log = Join-Path $LogDir ($Name + ".log")
    Write-Host ""
    Write-Host ("=== " + $Name + " ===") -ForegroundColor Cyan
    $global:LASTEXITCODE = 0
    $output = & $Action 2>&1
    $code = $global:LASTEXITCODE
    if ($null -eq $code) { $code = 0 }
    $output | Tee-Object -FilePath $log | ForEach-Object { Write-Host $_ }
    $status = if ($code -eq 0) { "PASS" } else { "FAIL" }
    if ($code -ne 0) { $script:Failures++ }
    $script:Summary += [pscustomobject]@{
        Step = $Name
        ExitCode = $code
        Status = $status
        Log = $log
    }
}

if (-not $SkipFirmware) {
    Invoke-GateStep "01_firmware_build" { cmake --build --preset arm-cubemx-debug }
}
Invoke-GateStep "02_control_host_tests" {
    pwsh -NoProfile -File (Join-Path $root "Control\tests\run_host_tests.ps1")
}
Invoke-GateStep "03_app_integration_wit" {
    pwsh -NoProfile -File (Join-Path $root "App\tests\run_host_integration.ps1") -Backend WIT_UART
}
Invoke-GateStep "04_app_integration_spi2" {
    pwsh -NoProfile -File (Join-Path $root "App\tests\run_host_integration.ps1") -Backend SPI2_ICM42688
}
Invoke-GateStep "05_protocol_python_tests" {
    python -B (Join-Path $root "Tools\test_protocol.py")
}
Invoke-GateStep "06_mock_loopback" {
    python -B (Join-Path $root "Tools\mock_host_tester.py") --mode loopback
}
if (-not $SkipStubs) {
    Invoke-GateStep "07_arm_stub_wit_configure" { cmake --preset arm-stub-debug }
    Invoke-GateStep "08_arm_stub_wit_build" { cmake --build --preset arm-stub-debug }
    Invoke-GateStep "09_arm_stub_spi2_configure" { cmake --preset arm-stub-spi2 }
    Invoke-GateStep "10_arm_stub_spi2_build" { cmake --build --preset arm-stub-spi2 }
}
if ((-not $SkipTuning) -and (Test-Path -LiteralPath (Join-Path $root "Tools\tuning\tests"))) {
    Invoke-GateStep "11_tuning_unit_tests" {
        python -B -m unittest discover -s (Join-Path $root "Tools\tuning\tests") -v
    }
}

Write-Host ""
Write-Host "================ REGRESSION SUMMARY ================" -ForegroundColor Cyan
$script:Summary | Format-Table -AutoSize | Out-Host
Write-Host ("Logs: " + $LogDir)
if ($script:Failures -ne 0) {
    Write-Host ("FAILED steps: " + $script:Failures) -ForegroundColor Red
    exit 1
}
Write-Host "ALL GATES PASSED" -ForegroundColor Green
exit 0
