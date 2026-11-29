param(
    [string]$Port = 'COM7',
    [ValidateRange(1,30)][int]$Seconds = 6,
    [Parameter(Mandatory=$true)][string]$Output
)
# Receive only: never flash/reset, toggle DTR/RTS, or write UART data.
$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port,115200,[System.IO.Ports.Parity]::None,8,[System.IO.Ports.StopBits]::One)
$serial.Handshake = [System.IO.Ports.Handshake]::None
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadBufferSize = 16384
$text = [System.Text.StringBuilder]::new()
try {
    $serial.Open()
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    while ($watch.Elapsed.TotalSeconds -lt $Seconds) {
        [void]$text.Append($serial.ReadExisting())
        Start-Sleep -Milliseconds 20
    }
    [void]$text.Append($serial.ReadExisting())
} finally {
    if ($serial.IsOpen) { $serial.Close() }
    $serial.Dispose()
}
[System.IO.File]::WriteAllText($Output,$text.ToString(),[System.Text.UTF8Encoding]::new($false))
Write-Output "Received $($text.Length) characters; no UART commands sent. Log: $Output"
