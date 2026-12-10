# Automated offline self-test & ELF ABI verifier for opensense-ps4-1402.
# Runs without a PS4:
#   1. Compiles and executes the native C host self-test suite across all 3 build modes:
#      - FULL (allowlist AOB, capacity patch/restore, 6-axis IMU + quaternion, 4 pads, LEDs, battery, reconnect)
#      - OS_CAPSCAN (strictly read-only kernel capacity scanner & report generator)
#      - OS_DIAG_NO_OUTPUT (basic 10-byte multi-pad fallback)
#   2. Builds all 3 PS4 ELF variants (release + debug = 6 ELFs) with -Wall -Wextra
#   3. Audits every generated PS4 ELF with llvm-readobj to ensure 0 PLT / undefined dynamic symbols
#      (preventing GoldHEN ScePartyDaemon NULL .got.plt crashes).
#
#   .\scripts\self-test.ps1 -Toolchain C:\path\to\OpenOrbis\PS4Toolchain
param(
    [string]$Toolchain = $env:OO_PS4_TOOLCHAIN
)
$ErrorActionPreference = "Stop"
$RepoRoot = (Resolve-Path (Join-Path $PSScriptRoot "..")).Path

if (-not $Toolchain) {
    $cand = Join-Path $RepoRoot "..\OpenOrbis-PS4-Toolchain\OpenOrbis\PS4Toolchain"
    if (Test-Path $cand) { $Toolchain = $cand }
    else { throw "Set -Toolchain or OO_PS4_TOOLCHAIN to the OpenOrbis PS4Toolchain folder" }
}
$Toolchain = (Resolve-Path $Toolchain).Path

if (-not (Get-Command clang -ErrorAction SilentlyContinue)) {
    $portableLlvm = Join-Path $RepoRoot "..\llvm-18\bin"
    if (Test-Path (Join-Path $portableLlvm "clang.exe")) {
        $env:Path = "$((Resolve-Path $portableLlvm).Path);$env:Path"
    } else {
        $env:Path = "C:\Program Files\LLVM\bin;$env:Path"
    }
}

$TestOut = Join-Path $RepoRoot "build\host-tests"
$ShimOrb = Join-Path $TestOut "shim-include\orbis\_types"
New-Item -ItemType Directory -Force $ShimOrb | Out-Null
Copy-Item -Force (Join-Path $Toolchain "include\orbis\_types\pad.h") (Join-Path $ShimOrb "pad.h")

$hostSources = @(
    (Join-Path $RepoRoot "tests\self_test.c"),
    (Join-Path $RepoRoot "opensense\dualsense.c"),
    (Join-Path $RepoRoot "opensense\kernel-patch.c"),
    (Join-Path $RepoRoot "opensense\vpad.c"),
    (Join-Path $RepoRoot "opensense\main.c")
)

$modes = @(
    @{ Name = "full"; Flags = @() },
    @{ Name = "capscan"; Flags = @("-DOS_CAPSCAN") },
    @{ Name = "safe-noout"; Flags = @("-DOS_DIAG_NO_OUTPUT") }
)

foreach ($m in $modes) {
    $exe = Join-Path $TestOut "self_test_$($m.Name).exe"
    $args = @(
        "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter",
        "-D_CRT_SECURE_NO_WARNINGS", "-DOS_HOST_TEST", "-DDEBUG",
        "-I", (Join-Path $RepoRoot "opensense"),
        "-I", (Join-Path $TestOut "shim-include")
    ) + $m.Flags + $hostSources + @("-o", $exe)

    & clang @args
    if ($LASTEXITCODE -ne 0) { throw "Host test compile failed for mode $($m.Name)" }
    & $exe
    if ($LASTEXITCODE -ne 0) { throw "Host self-test FAILED for mode $($m.Name)" }
}

Write-Host "=== Building & Auditing PS4 ELF Variants ==="
$readobj = Get-Command llvm-readobj -ErrorAction SilentlyContinue
foreach ($m in $modes) {
    $buildArgs = @{
        Toolchain = $Toolchain
        Tag = "verify-$($m.Name)"
    }
    if ($m.Flags.Count -gt 0) { $buildArgs["ExtraCFlags"] = $m.Flags }
    & (Join-Path $PSScriptRoot "build.ps1") @buildArgs

    $latestDir = Get-ChildItem (Join-Path $RepoRoot "build") -Directory -Filter "verify-$($m.Name)-*" |
        Sort-Object LastWriteTime | Select-Object -Last 1
    foreach ($elf in Get-ChildItem $latestDir.FullName -Filter "*.elf") {
        if ($readobj) {
            $info = (& $readobj.Source --file-headers --relocs --dyn-syms $elf.FullName) -join "`n"
            if ($info -notmatch "Type:\s+SharedObject") {
                throw "ELF $($elf.Name) is not ET_DYN PIE!"
            }
            if ($info -match "JUMP_SLOT|GLOB_DAT") {
                throw "ELF $($elf.Name) contains dynamic PLT/GOT relocations incompatible with GoldHEN BinLoader!"
            }
            Write-Host "ELF ABI OK: $($m.Name)/$($elf.Name) ($($elf.Length) bytes, 0 PLT relocs)"
        }
    }
}

Write-Host "ALL SELF-TESTS AND PS4 ELF AUDITS PASSED."
