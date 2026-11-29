param(
    [ValidatePattern('^COM[1-9][0-9]*$')][string]$Port = 'COM7',
    [string]$OutputDirectory = (Join-Path $PSScriptRoot '../Logs/Serial'),
    [switch]$Stop,
    [ValidateRange(0,2147483647)][int]$Seconds = 0,
    # Offline replay exercises the same file-writing loop without opening UART.
    [string]$InputFile,
    [ValidateRange(1,4096)][int]$ReplayChunkBytes = 4096,
    [ValidateRange(0,1000)][int]$ReplayDelayMs = 20
)

# Receive-only companion for SC2 text. MC02_Test/tools/serial_logger.py was
# consulted for continuous capture; no legacy parsers/configuration are used.
# Raw bytes are never decoded/reformatted, so partial lines and bad bytes survive.
$ErrorActionPreference = 'Stop'
$Port = $Port.ToUpperInvariant()
$directory = [System.IO.Path]::GetFullPath($OutputDirectory)
[void][System.IO.Directory]::CreateDirectory($directory)
$stopPath = Join-Path $directory "stop_$Port.signal"
$latestPath = Join-Path $directory 'latest.json'
$utf8 = [System.Text.UTF8Encoding]::new($false)

if ($Stop) {
    [System.IO.File]::WriteAllText($stopPath, 'stop', $utf8)
    Write-Host "已请求停止 $Port 记录。已有日志会保留。"
    exit 0
}

$mutex = [System.Threading.Mutex]::new($false, "Local\SelfCtrlSerialLogger_$Port")
$ownsMutex = $false
try { $ownsMutex = $mutex.WaitOne(0) }
catch [System.Threading.AbandonedMutexException] { $ownsMutex = $true }
if (-not $ownsMutex) {
    $mutex.Dispose()
    Write-Host "已有 $Port 记录工具运行，请勿重复启动。最新索引：$latestPath"
    exit 2
}

$serial = $null
$source = $null
$raw = $null
$exitCode = 0
$statusWarning = $false
$status = [ordered]@{
    schema_version = 1
    state = 'starting'
    pid = $PID
    port = $Port
    baud = 115200
    receive_only = $true
    source = $(if ($InputFile) { 'offline_replay' } else { 'serial' })
    raw_log = $null
    started_utc = [DateTimeOffset]::UtcNow.ToString('o')
    updated_utc = $null
    last_receive_utc = $null
    bytes_received = [long]0
    last_error = $null
    stop_signal = $stopPath
}

function Publish-Status {
    $status.updated_utc = [DateTimeOffset]::UtcNow.ToString('o')
    $temporary = Join-Path $directory ".latest_$PID.tmp"
    try {
        [System.IO.File]::WriteAllText($temporary, ($status | ConvertTo-Json), $utf8)
        if ([System.IO.File]::Exists($latestPath)) {
            # PowerShell 5.1 otherwise converts a null string argument to "".
            [System.IO.File]::Replace($temporary, $latestPath, [NullString]::Value)
        } else {
            [System.IO.File]::Move($temporary, $latestPath)
        }
    } catch {
        # A reader holding latest.json must not interrupt raw capture.
        if (-not $script:statusWarning) {
            Write-Warning "最新索引暂时无法更新；原始日志仍继续写入：$($_.Exception.Message)"
            $script:statusWarning = $true
        }
        if ([System.IO.File]::Exists($temporary)) { [System.IO.File]::Delete($temporary) }
    }
}

try {
    if ([System.IO.File]::Exists($stopPath)) { [System.IO.File]::Delete($stopPath) }
    $china = [System.TimeZoneInfo]::FindSystemTimeZoneById('China Standard Time')
    $stamp = [System.TimeZoneInfo]::ConvertTimeFromUtc([DateTime]::UtcNow, $china).ToString('yyyyMMdd_HHmmss_fff')
    $rawPath = Join-Path $directory "serial_${stamp}_${PID}.log"
    $raw = [System.IO.FileStream]::new($rawPath, [System.IO.FileMode]::CreateNew,
        [System.IO.FileAccess]::Write, [System.IO.FileShare]::ReadWrite)
    $status.raw_log = $rawPath
    Publish-Status
    if ($InputFile) {
        $source = [System.IO.File]::OpenRead([System.IO.Path]::GetFullPath($InputFile))
    } else {
        $serial = [System.IO.Ports.SerialPort]::new()
        $serial.PortName = $Port
        $serial.BaudRate = 115200
        $serial.DataBits = 8
        $serial.Parity = [System.IO.Ports.Parity]::None
        $serial.StopBits = [System.IO.Ports.StopBits]::One
        $serial.Handshake = [System.IO.Ports.Handshake]::None
        $serial.DtrEnable = $false
        $serial.RtsEnable = $false
        $serial.ReadBufferSize = 65536
        $serial.ReadTimeout = 200
        $serial.Open()
    }
    $status.state = 'recording'
    Publish-Status
    Write-Host "正在记录 $Port，115200 / 8N1；只接收，不发送命令。"
    Write-Host "原始日志：$rawPath"
    Write-Host "收到的数据持续写入，不必等记录结束才能读取。"
    Write-Host "可按 Q 停止，或双击 Tools\stop_serial_log.cmd。"
    Write-Host "记录期间请在 VOFA 中断开同一串口。"
    $watch = [System.Diagnostics.Stopwatch]::StartNew()
    $lastStatus = [long]0
    $buffer = [byte[]]::new(4096)
    while ($true) {
        if ([System.IO.File]::Exists($stopPath)) { break }
        if ($Seconds -gt 0 -and $watch.Elapsed.TotalSeconds -ge $Seconds) { break }
        try {
            if ([Console]::KeyAvailable -and [Console]::ReadKey($true).Key -eq [ConsoleKey]::Q) { break }
        } catch [System.InvalidOperationException] { } # Hidden/headless capture has no keyboard.
        $count = 0
        if ($null -ne $source) {
            $count = $source.Read($buffer, 0, $ReplayChunkBytes)
            if ($count -eq 0) { $status.state = 'completed'; break }
        } else {
            $available = $serial.BytesToRead
            if ($available -gt 0) { $count = $serial.Read($buffer, 0, [Math]::Min($buffer.Length, $available)) }
        }
        if ($count -gt 0) {
            $raw.Write($buffer, 0, $count)
            $raw.Flush() # Readers see each received block immediately; no whole-run memory buffer.
            $status.bytes_received += $count
            $status.last_receive_utc = [DateTimeOffset]::UtcNow.ToString('o')
        }
        if ($watch.ElapsedMilliseconds - $lastStatus -ge 1000) {
            Publish-Status
            Write-Host ("已记录 {0:N0} 字节，{1:N0} 秒" -f $status.bytes_received, $watch.Elapsed.TotalSeconds)
            $lastStatus = $watch.ElapsedMilliseconds
        }
        if ($null -ne $source) {
            if ($ReplayDelayMs -gt 0) { Start-Sleep -Milliseconds $ReplayDelayMs }
        } else { Start-Sleep -Milliseconds 20 }
    }
} catch {
    $exitCode = 1
    $status.state = 'error'
    $status.last_error = $_.Exception.Message
    Write-Host "记录已结束，原因：$($status.last_error)" -ForegroundColor Red
    Write-Host "若提示串口被占用，请先在 VOFA 中断开 $Port。已记录内容仍保留。"
} finally {
    if ($null -ne $raw) { $raw.Dispose() }
    if ($null -ne $source) { $source.Dispose() }
    if ($null -ne $serial) { $serial.Dispose() }
    if ($status.state -eq 'recording' -or $status.state -eq 'starting') { $status.state = 'stopped' }
    Publish-Status
    if ([System.IO.File]::Exists($stopPath)) { [System.IO.File]::Delete($stopPath) }
    $mutex.ReleaseMutex()
    $mutex.Dispose()
}
Write-Host "记录结束：$($status.bytes_received) 字节。日志：$($status.raw_log)"
exit $exitCode
