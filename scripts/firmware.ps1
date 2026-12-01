param(
    [ValidateSet("Build", "CleanBuild", "Upload")]
    [string]$Action = "Build",
    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$BuildType = "Debug",
    [string]$BuildDirectory = "build/firmware",
    [ValidateRange(1, 50000)]
    [int]$Speed = 5000,
    [ValidatePattern('^[A-Za-z0-9._:-]+$')]
    [string]$ProbeSerial,
    [switch]$SkipBuild,
    [switch]$DryRun,
    [switch]$Help
)

$ErrorActionPreference = "Stop"
$projectRoot = Split-Path -Parent $PSScriptRoot
$originalPath = $env:Path

function Assert-File([string]$Path, [string]$Description)
{
    if (-not (Test-Path -LiteralPath $Path -PathType Leaf))
    {
        throw "$Description was not found: $Path"
    }
}

function Invoke-Tool([string]$Executable, [string[]]$ToolArguments)
{
    $displayArguments = $ToolArguments | ForEach-Object { '"' + $_ + '"' }
    Write-Host (('"' + $Executable + '" ') + ($displayArguments -join ' '))
    if (-not $DryRun)
    {
        & $Executable @ToolArguments
        if ($LASTEXITCODE -ne 0)
        {
            # Preserve the native failure code through PowerShell and the .cmd wrapper.
            exit $LASTEXITCODE
        }
    }
}

try
{
    if ($Help)
    {
        Write-Host @'
DCM120 console tools (Windows PowerShell 5.1 or later)

  build.cmd  [-BuildType Debug|Release|RelWithDebInfo|MinSizeRel]
             [-BuildDirectory path] [-DryRun]
  clean-build.cmd [-BuildType Debug|Release|RelWithDebInfo|MinSizeRel]
                  [-BuildDirectory path] [-DryRun]
  upload.cmd [-BuildType Debug|Release|RelWithDebInfo|MinSizeRel]
             [-BuildDirectory path] [-SkipBuild] [-Speed kHz]
             [-ProbeSerial serial] [-DryRun]

Build configures Pico 2 / RP2350 ARM firmware and builds the DCM120 target.
Clean-build configures, cleans generated build outputs, then rebuilds the target.
It retains the CMake cache and configuration.
Upload builds first, then programs DCM120.elf through a CMSIS-DAP Pico Probe,
verifies flash and resets the board to run it. -SkipBuild uses an existing ELF.
-DryRun prints commands without executing CMake, Ninja or OpenOCD.
The default build directory is build/firmware; relative paths start at DCM120.
Tools come from the installed Raspberry Pi Pico extension's %USERPROFILE%\.pico-sdk.
Use -Help with any command to show this text. All failures return nonzero.
'@
        exit 0
    }

    if ($Action -ne "Upload" -and $SkipBuild)
    {
        throw "-SkipBuild is only supported by upload.cmd."
    }
    if ([string]::IsNullOrWhiteSpace($BuildDirectory))
    {
        throw "BuildDirectory must not be empty."
    }
    if (-not [System.IO.Path]::IsPathRooted($BuildDirectory))
    {
        $BuildDirectory = Join-Path $projectRoot $BuildDirectory
    }
    $BuildDirectory = [System.IO.Path]::GetFullPath($BuildDirectory)
    $elfPath = Join-Path $BuildDirectory "DCM120.elf"
    $picoRoot = Join-Path $env:USERPROFILE ".pico-sdk"

    # Match the maintained .vscode settings and CMakeLists.txt version selections.
    $cmake = Join-Path $picoRoot "cmake/v4.3.4/bin/cmake.exe"
    $ninja = Join-Path $picoRoot "ninja/v1.13.2/ninja.exe"
    $sdk = Join-Path $picoRoot "sdk/2.3.0"
    $toolchain = Join-Path $picoRoot "toolchain/15_2_Rel1"
    $python = Join-Path $picoRoot "python/3.13.7/python.exe"
    $openocd = Join-Path $picoRoot "openocd/0.12.0+dev/openocd.exe"
    $openocdScripts = Join-Path $picoRoot "openocd/0.12.0+dev/scripts"

    # Check upload dependencies before spending time building.
    if ($Action -eq "Upload")
    {
        Assert-File $openocd "Raspberry Pi OpenOCD"
        Assert-File (Join-Path $openocdScripts "interface/cmsis-dap.cfg") "CMSIS-DAP configuration"
        Assert-File (Join-Path $openocdScripts "target/rp2350.cfg") "RP2350 target configuration"
        if ($SkipBuild)
        {
            Assert-File $elfPath "Firmware ELF (run build.cmd first)"
        }
    }

    if (-not $SkipBuild)
    {
        Assert-File $cmake "CMake"
        Assert-File $ninja "Ninja"
        Assert-File (Join-Path $sdk "pico_sdk_init.cmake") "Pico SDK 2.3.0"
        Assert-File (Join-Path $toolchain "bin/arm-none-eabi-gcc.exe") "ARM GCC toolchain"
        Assert-File $python "Pico Python"
        $env:Path = (Join-Path $toolchain "bin") + ";" + (Split-Path -Parent $ninja) + ";" + (Split-Path -Parent $python) + ";" + $originalPath
        Invoke-Tool $cmake @(
            "-S", $projectRoot, "-B", $BuildDirectory, "-G", "Ninja",
            "-DCMAKE_BUILD_TYPE=$BuildType", "-DCMAKE_MAKE_PROGRAM=$ninja",
            "-DPICO_BOARD=pico2", "-DPICO_PLATFORM=rp2350-arm-s",
            "-DPICO_SDK_PATH=$sdk", "-DPICO_TOOLCHAIN_PATH=$toolchain",
            "-DPython3_EXECUTABLE=$python"
        )
        $buildArguments = @("--build", $BuildDirectory, "--target", "DCM120", "--parallel")
        if ($Action -eq "CleanBuild")
        {
            $buildArguments += "--clean-first"
        }
        Invoke-Tool $cmake $buildArguments
    }

    if ($Action -eq "Upload")
    {
        if (-not $DryRun)
        {
            Assert-File $elfPath "Firmware ELF"
        }
        # Tcl braces keep spaces, dollar signs and brackets in the ELF path literal.
        $tclElfPath = $elfPath.Replace('\', '/').Replace('{', '\{').Replace('}', '\}')
        $openocdArguments = @("-s", $openocdScripts, "-f", "interface/cmsis-dap.cfg", "-f", "target/rp2350.cfg")
        if (-not [string]::IsNullOrWhiteSpace($ProbeSerial))
        {
            $openocdArguments += @("-c", "adapter serial {$ProbeSerial}")
        }
        $openocdArguments += @("-c", "adapter speed $Speed; program {$tclElfPath} verify reset exit")
        Invoke-Tool $openocd $openocdArguments
    }

    if ($DryRun)
    {
        Write-Host "Dry run complete; no tools executed and no board accessed."
    }
    elseif ($Action -eq "Upload")
    {
        Write-Host "Upload complete: flash verified and board reset."
    }
    else
    {
        Write-Host "Build complete: $elfPath"
        Write-Host "UF2: $(Join-Path $BuildDirectory 'DCM120.uf2')"
    }
    exit 0
}
catch
{
    [Console]::Error.WriteLine("DCM120: " + $_.Exception.Message)
    exit 1
}
finally
{
    $env:Path = $originalPath
}
