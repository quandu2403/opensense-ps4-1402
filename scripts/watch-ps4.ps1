# Optional LAN watcher for Stage 4 auto-load after PS4 reboot/jailbreak.
# GoldHEN's plugins.ini only loads Orbis .prx/.sprx plugins, not BinLoader PIE .elf payloads.
# Run this explicitly on a PC on the same LAN: whenever PS4 port 9090 comes online after
# jailbreak, it sends the chosen ELF once and waits until the next reboot cycle.
#
#   .\scripts\watch-ps4.ps1 -Ip <PS4 IP> -File .\test\opensense.elf
param(
    [Parameter(Mandatory)][string]$Ip,
    [Parameter(Mandatory)][string]$File,
    [int]$Port = 9090,
    [int]$AlivePort = 2121,
    [int]$PollSeconds = 5
)
$ErrorActionPreference = "Stop"
$ElfPath = (Resolve-Path $File).Path
$SendScript = Join-Path $PSScriptRoot "send-payload.ps1"

function Test-TcpOpen([string]$TargetIp, [int]$TargetPort, [int]$TimeoutMs = 1200) {
    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $iar = $client.BeginConnect($TargetIp, $TargetPort, $null, $null)
        if (-not $iar.AsyncWaitHandle.WaitOne($TimeoutMs, $false)) { return $false }
        $client.EndConnect($iar)
        return $true
    } catch {
        return $false
    } finally {
        $client.Close()
    }
}

Write-Host "Watching ${Ip}:${Port} to send $ElfPath once per boot (Ctrl+C to stop)..."
$sentForCurrentBoot = $false
$offlineStreak = 0

while ($true) {
    # Probe GoldHEN's FTP port for liveness: an empty connect to the payload
    # port makes GoldHEN log "Error handling payload" every poll.
    $up = Test-TcpOpen -TargetIp $Ip -TargetPort $AlivePort
    if ($up) {
        $offlineStreak = 0
        if (-not $sentForCurrentBoot) {
            Start-Sleep -Seconds 3
            try {
                & $SendScript -Ip $Ip -Port $Port -File $ElfPath
                $sentForCurrentBoot = $true
                Write-Host "[$(Get-Date -Format 'HH:mm:ss')] Payload sent. Waiting for next PS4 reboot..."
            } catch {
                Write-Host "[$(Get-Date -Format 'HH:mm:ss')] Send failed: $($_.Exception.Message); retrying"
            }
        }
    } else {
        $offlineStreak++
        if ($sentForCurrentBoot -and $offlineStreak -ge 3) {
            $sentForCurrentBoot = $false
            Write-Host "[$(Get-Date -Format 'HH:mm:ss')] PS4 went offline; armed for next boot."
        }
    }
    Start-Sleep -Seconds $PollSeconds
}
