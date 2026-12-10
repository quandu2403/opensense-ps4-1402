# Send an ELF to the GoldHEN payload loader (BinLoader, port 9090). Runs in RAM only.
# GoldHEN itself saves a temp copy in /user/temp/ before launching it.
#
#   .\scripts\send-payload.ps1 -Ip <PS4 IP> -File .\opensense.elf
param(
    [Parameter(Mandatory)][string]$Ip,
    [Parameter(Mandatory)][string]$File,
    [int]$Port = 9090
)
$bytes = [IO.File]::ReadAllBytes((Resolve-Path $File).Path)
$c = New-Object System.Net.Sockets.TcpClient
try {
    $c.Connect($Ip, $Port)
    $s = $c.GetStream()
    $s.Write($bytes, 0, $bytes.Length)
    $s.Flush()
    $c.Client.Shutdown([System.Net.Sockets.SocketShutdown]::Send)
    Start-Sleep -Milliseconds 500
} finally {
    $c.Close()
}
"sent $($bytes.Length) bytes to ${Ip}:$Port"
