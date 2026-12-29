param(
    [string]$BuildDirectory = ""
)

$ErrorActionPreference = "Stop"
$projectRoot = Split-Path -Parent $PSScriptRoot
if ([string]::IsNullOrWhiteSpace($BuildDirectory))
{
    $BuildDirectory = Join-Path $projectRoot (".refactor-2026-11-11/native-" + [guid]::NewGuid().ToString("N"))
}
$buildDirectory = [System.IO.Path]::GetFullPath($BuildDirectory)
$vsDevCmd = Get-ChildItem "C:\Program Files\Microsoft Visual Studio" -Recurse -Filter "VsDevCmd.bat" -ErrorAction SilentlyContinue | Select-Object -First 1
if ($null -eq $vsDevCmd)
{
    throw "Visual Studio C++ build tools were not found."
}
$script:failedSuites = 0
$script:udsDefinitions = @("UDS_SYS=UDS_SYS_CUSTOM", "UDS_CUSTOM_MILLIS=1",
    "UDS_TP_ISOTP_C", "UDS_AUTOSELECT_TP=0", "UDS_SERVER_SEND_BUF_SIZE=4095",
    "UDS_SERVER_RECV_BUF_SIZE=4095")
$script:udsObject = Join-Path $buildDirectory "iso14229.obj"
New-Item -ItemType Directory -Force -Path $buildDirectory | Out-Null
$vendorCompile = @(
    "call `"$($vsDevCmd.FullName)`" -arch=amd64 -host_arch=amd64 >nul",
    "&& cl.exe /nologo /TC /std:c11 /W4 /c")
$vendorCompile += $script:udsDefinitions | ForEach-Object { "/D$_" }
$vendorCompile += "`"$projectRoot\third_party\iso14229\iso14229.c`""
$vendorCompile += "/Fo:`"$script:udsObject`""
& cmd.exe /d /s /c ($vendorCompile -join " ")
if ($LASTEXITCODE -ne 0) { throw "Pinned upstream iso14229 C11 compilation failed." }

function Invoke-NativeSuite([string]$Name, [string[]]$StubPaths, [string[]]$Sources, [string[]]$Definitions = @(), [bool]$TreatWarningsAsErrors = $true)
{
    $usesUds = ($Sources | Where-Object { $_ -match '\\app\\app\.cpp$|uds_(review_native|native)\.cpp$' }).Count -gt 0
    if ($usesUds)
    {
        $Definitions += $script:udsDefinitions
        $Sources += "$projectRoot\src\app\uds_diagnostic_server.cpp"
        $Sources += "$projectRoot\src\app\nvm_store.cpp"
        $Sources += "$PSScriptRoot\nvm_flash_model.cpp"
        $Sources += $script:udsObject
    }
    $suiteDirectory = Join-Path $buildDirectory $Name
    New-Item -ItemType Directory -Force -Path $suiteDirectory | Out-Null
    $executable = Join-Path $suiteDirectory ($Name + ".exe")
    $command = @(
        "cd /d `"$suiteDirectory`"",
        "&& call `"$($vsDevCmd.FullName)`" -arch=amd64 -host_arch=amd64 >nul",
        "&& cl.exe /nologo /std:c++17 /EHsc /W4"
    )
    if ($TreatWarningsAsErrors) { $command += "/WX" }
    $command += $StubPaths | ForEach-Object { "/I`"$_`"" }
    $command += "/I`"$projectRoot\include`""
    $command += "/external:I`"$projectRoot\third_party\iso14229`" /external:W0"
    $command += $Definitions | ForEach-Object { "/D$_" }
    $command += $Sources | ForEach-Object { "`"$_`"" }
    $command += "/Fe:`"$executable`""
    & cmd.exe /d /s /c ($command -join " ")
    $compileExit = $LASTEXITCODE
    if ($compileExit -ne 0)
    {
        $script:failedSuites++
        Write-Host "$Name COMPILE FAILED (exit $compileExit)"
        return
    }
    & $executable
    $suiteExit = $LASTEXITCODE
    if ($suiteExit -ne 0)
    {
        $script:failedSuites++
        Write-Host "$Name FAILED (exit $suiteExit); inspect assertions."
    }
    else
    {
        Write-Host "$Name PASSED (exit 0)"
    }
}

Invoke-NativeSuite "logic_native" "$PSScriptRoot\stubs" @(
    "$PSScriptRoot\logic_native.cpp",
    "$projectRoot\src\app\can_commands.cpp"
)
Invoke-NativeSuite "safety_native" "$PSScriptRoot\hardware_stubs" @(
    "$PSScriptRoot\safety_native.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\esc_output.cpp"
)
Invoke-NativeSuite "relay_app_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\relay_app_native.cpp",
    "$projectRoot\src\app\app.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\app\can_commands.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\can_manager.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\drivers\esc_output.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
)
Invoke-NativeSuite "relay_disabled_app_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\relay_app_native.cpp",
    "$projectRoot\src\app\app.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\app\can_commands.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\can_manager.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\drivers\esc_output.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
) @("DCM120_ESC_RELAY_ENABLED=0")
Invoke-NativeSuite "main_native" "$PSScriptRoot\main_stubs" @("$PSScriptRoot\main_native.cpp")
Invoke-NativeSuite "app_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\app_native.cpp",
    "$projectRoot\src\app\app.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\app\can_commands.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\can_manager.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\drivers\esc_output.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
)
Invoke-NativeSuite "relay_review_native" "$PSScriptRoot\hardware_stubs" @(
    "$PSScriptRoot\relay_review_native.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
)
Invoke-NativeSuite "command_transport_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\command_transport_native.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\drivers\can_manager.cpp"
)
Invoke-NativeSuite "command_transport_review_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\command_transport_review_native.cpp",
    "$projectRoot\src\app\app.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\app\can_commands.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\can_manager.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\drivers\esc_output.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
)
Invoke-NativeSuite "command_transport_driver_review_native" "$PSScriptRoot\vendor_stubs" @(
    "$PSScriptRoot\command_transport_review_native.cpp"
) @("DCM_REVIEW_ACTUAL_DRIVER") $false
Invoke-NativeSuite "nvm_store_native" @() @(
    "$PSScriptRoot\nvm_store_native.cpp",
    "$PSScriptRoot\nvm_flash_model.cpp",
    "$projectRoot\src\app\nvm_store.cpp")
Invoke-NativeSuite "uds_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\uds_native.cpp",
    "$projectRoot\src\drivers\can_manager.cpp"
)
Invoke-NativeSuite "uds_review_native" @("$PSScriptRoot\app_stubs", "$PSScriptRoot\hardware_stubs") @(
    "$PSScriptRoot\uds_review_native.cpp",
    "$projectRoot\src\app\app.cpp",
    "$projectRoot\src\app\command_message_transport.cpp",
    "$projectRoot\src\app\can_commands.cpp",
    "$projectRoot\src\app\drive_controller.cpp",
    "$projectRoot\src\drivers\can_manager.cpp",
    "$projectRoot\src\drivers\pwm_input.cpp",
    "$projectRoot\src\drivers\esc_output.cpp",
    "$projectRoot\src\drivers\esc_power_button_relay.cpp"
)
Write-Host "Native test artifacts: $buildDirectory"
Write-Host "Failed suites: $script:failedSuites (all suites executed; no failures suppressed)."
if ($script:failedSuites -ne 0) { exit 1 }
exit 0
