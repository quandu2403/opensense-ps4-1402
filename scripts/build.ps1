# Build opensense.elf (release) and opensense-debug.elf (-DDEBUG) on Windows
# without make, using the same commands as opensense/Makefile.
# Each build goes to its own folder build\<Tag>-<time>\ so older builds are kept.
#
#   .\scripts\build.ps1 -Toolchain C:\path\to\OpenOrbis-PS4-Toolchain -Tag stable -ExtraCFlags "-DOS_DIAG_NO_OUTPUT"
#
# Needs LLVM (clang + ld.lld). If they are not on PATH, C:\Program Files\LLVM\bin is tried.
param(
    [string]$Tag = "build",
    [string]$Src = (Join-Path $PSScriptRoot "..\opensense"),
    [string]$Toolchain = $env:OO_PS4_TOOLCHAIN,
    [string]$OutRoot = (Join-Path $PSScriptRoot "..\build"),
    [string[]]$ExtraCFlags = @()
)
$ErrorActionPreference = "Stop"
if (-not $Toolchain) { throw "Set -Toolchain or OO_PS4_TOOLCHAIN to the OpenOrbis PS4 Toolchain folder" }
$Src = (Resolve-Path $Src).Path
$Toolchain = (Resolve-Path $Toolchain).Path
$ExtraCFlags = @($ExtraCFlags | ForEach-Object { $_ -split '\s+' } | Where-Object { $_ -ne '' })

if (-not (Get-Command clang -ErrorAction SilentlyContinue)) {
    $portableLlvm = Join-Path $PSScriptRoot "..\..\llvm-18\bin"
    if (Test-Path (Join-Path $portableLlvm "clang.exe")) {
        $env:Path = "$((Resolve-Path $portableLlvm).Path);$env:Path"
    } else {
        $env:Path = "C:\Program Files\LLVM\bin;$env:Path"
    }
}

$tc = $Toolchain -replace '\\', '/'
$cflags = @(
    "--target=x86_64-pc-freebsd12-elf", "-fPIC", "-mno-red-zone", "-funwind-tables",
    "-fno-delete-null-pointer-checks", "-c", "-O2", "-mtune=btver2", "-Wall",
    "-isysroot", $tc, "-isystem", "$tc/include",
    "-I.", "-D__PS4__", "-D__ORBIS__"
) + $ExtraCFlags
$ldflags = @("-m", "elf_x86_64", "-pie", "--script", "$tc/link.x", "--eh-frame-hdr", "-L$tc/lib")
$libs = @("-lc", "-lkernel")

$units = [ordered]@{
    "main.o" = "main.c"; "vpad.o" = "vpad.c"; "syscalls.o" = "syscalls.c";
    "kernel-patch.o" = "kernel-patch.c"; "ddebug.o" = "ddebug.c"; "dualsense.o" = "dualsense.c";
    "syscalls_asm.o" = "syscalls.S"; "kernel-patch_asm.o" = "kernel-patch.S"
}

$out = Join-Path $OutRoot "$Tag-$(Get-Date -Format 'yyyyMMdd-HHmmss')"
New-Item -ItemType Directory -Force $out | Out-Null
$out = (Resolve-Path $out).Path

function Invoke-Variant([string]$name, [string[]]$extra) {
    $obj = Join-Path $out "obj-$name"
    New-Item -ItemType Directory -Force $obj | Out-Null
    Push-Location $Src
    try {
        $objs = @()
        foreach ($o in $units.Keys) {
            $dst = Join-Path $obj $o
            & clang @cflags @extra -o $dst $units[$o]
            if ($LASTEXITCODE -ne 0) { throw "clang failed on $($units[$o]) ($name)" }
            $objs += $dst
        }
        $elf = Join-Path $out $(if ($name -eq "release") { "opensense.elf" } else { "opensense-debug.elf" })
        & ld.lld @ldflags -o $elf @objs @libs
        if ($LASTEXITCODE -ne 0) { throw "ld.lld failed ($name)" }
        Write-Host "OK $name -> $elf ($((Get-Item $elf).Length) bytes)"
    } finally { Pop-Location }
}

Invoke-Variant "release" @()
Invoke-Variant "debug" @("-DDEBUG")

$sums = @(Get-ChildItem $out -Filter *.elf | ForEach-Object {
    "{0}  {1}" -f (Get-FileHash $_.FullName -Algorithm SHA256).Hash, $_.Name
})
[IO.File]::WriteAllLines((Join-Path $out "SHA256SUMS.txt"), $sums, (New-Object System.Text.UTF8Encoding($false)))
Write-Host "Output: $out"
