# Record the GoldHEN kernel log (klog server, port 3232) to a file for $Seconds seconds.
# The log can contain your console's user IDs and controller Bluetooth address: don't publish it.
#
#   .\scripts\capture-klog.ps1 -Ip <PS4 IP> -Seconds 120
param(
    [Parameter(Mandatory)][string]$Ip,
    [int]$Seconds = 180,
    [string]$OutDir = (Join-Path $PSScriptRoot "..\logs")
)
New-Item -ItemType Directory -Force $OutDir | Out-Null
$f = Join-Path $OutDir "klog-$(Get-Date -Format yyyyMMdd-HHmmss).txt"
$c = New-Object System.Net.Sockets.TcpClient
$fs = $null
try {
    $c.Connect($Ip, 3232)
    $s = $c.GetStream(); $s.ReadTimeout = 1000
    $buf = New-Object byte[] 65536
    $fs = [IO.File]::Open($f, 'Create', 'Write', 'Read')
    $end = (Get-Date).AddSeconds($Seconds)
    while ((Get-Date) -lt $end) {
        try { $n = $s.Read($buf, 0, $buf.Length); if ($n -le 0) { break }; $fs.Write($buf, 0, $n); $fs.Flush() } catch { }
    }
} finally {
    if ($fs) { $fs.Close() }
    $c.Close()
}
"saved $f"
Select-String -Path $f -Pattern '(?i)opensense|stats 5s|bt |vpad' | ForEach-Object { $_.Line.Trim() } | Select-Object -Last 60
