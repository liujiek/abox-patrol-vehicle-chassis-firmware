<#
.SYNOPSIS
    只读查看 A02 串口返回的 T02 相对坐标、距离和角度。
.DESCRIPTION
    双击同目录的 Start_FollowMe.cmd 启动窗口。检测到唯一的 CH340/341 时自动打开，
    也可以手动选串口。使用 FM Tool 前先断开本窗口。默认 921600、8N1。
    X/Y/Z 保留基站的坐标轴和符号。方位角和俯仰角表示标签相对基站的方向。
    仅有独立测距时显示直线距离。数据中断超过 StaleMs 后清空读数。
.EXAMPLE
    powershell.exe -NoProfile -STA -ExecutionPolicy RemoteSigned -File .\FollowMe\FollowMeMonitor.ps1 -Port COM7
.EXAMPLE
    powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File .\FollowMe\FollowMeMonitor.ps1 -Port COM7 -ProbeSeconds 5
#>
[CmdletBinding()]
param(
    [ValidatePattern('^COM[0-9]+$')][string]$Port,
    [ValidateRange(1200, 3000000)][int]$BaudRate = 921600,
    [ValidateRange(100, 5000)][int]$StaleMs = 500,
    [ValidateRange(0, 3600)][int]$ProbeSeconds = 0
)

$ErrorActionPreference = 'Stop'
$script:link = $null
$script:fields = 'X', 'Y', 'Z', 'Distance', 'Azimuth', 'Elevation'

function Get-AdapterPort {
    # Only choose automatically when one CH340/341 is present. Never scan by opening ports.
    $options = @(
        Get-CimInstance -ClassName Win32_PnPEntity -Filter "PNPClass = 'Ports'" -ErrorAction SilentlyContinue |
            ForEach-Object {
                if ($_.Name -match 'CH34[01].*\((COM\d+)\)' -and $_.Status -eq 'OK') { $Matches[1] }
            }
    )
    if ($options.Count -eq 1) { $options[0] }
}

function Open-Receiver([string]$Name) {
    $serial = [IO.Ports.SerialPort]::new($Name, $BaudRate, 'None', 8, 'One')
    try {
        $serial.Handshake = 'None'
        $serial.DtrEnable = $false
        $serial.RtsEnable = $false
        $serial.ReadTimeout = 35
        $serial.ReadBufferSize = 65536
        $decoder = [FollowMeDecoder]::new()
        $serial.Open()
        $script:link = @{
            Serial = $serial
            Decoder = $decoder
            Buffer = [byte[]]::new(16384)
            Clock = [Diagnostics.Stopwatch]::StartNew()
            RateStart = 0L
            RatePairs = 0L
            Rate = '--'
        }
    } catch {
        $serial.Dispose()
        throw
    }
}

function Close-Receiver {
    if ($null -ne $script:link) {
        $serial = $script:link.Serial
        $script:link = $null
        try { $serial.Dispose() } catch { Write-Warning $_.Exception.Message }
    }
}

function Read-Receiver {
    if (!$link.Serial.IsOpen) { throw '串口已断开' }
    # Keep each UI tick bounded even if there is a large backlog.
    $n = [Math]::Min($link.Serial.BytesToRead, $link.Buffer.Length)
    if ($n -gt 0) {
        try { $n = $link.Serial.Read($link.Buffer, 0, $n) }
        catch [TimeoutException] { return }
        $link.Decoder.Feed($link.Buffer, $n, $link.Clock.ElapsedMilliseconds)
    }
}

function Get-Reading {
    $d = $link.Decoder
    $now = $link.Clock.ElapsedMilliseconds
    $elapsed = $now - $link.RateStart
    if ($elapsed -ge 1000) {
        $link.Rate = '{0:F1}' -f (1000.0 * ($d.Pairs - $link.RatePairs) / $elapsed)
        $link.RatePairs = $d.Pairs
        $link.RateStart = $now
    }

    $cutoff = [Math]::Max(0L, $now - $StaleMs)
    $latest = [Math]::Max([Math]::Max($d.LastPositionMs, $d.LastAngleMs), $d.LastRangeMs)
    # Allow one message to arrive slightly ahead of its mate. If only ranging
    # continues, stop showing the old direction even before the general timeout.
    $recent = [Math]::Max($cutoff, $latest - 80)
    $pos = $d.LastPositionMs -ge $recent
    $angle = $d.LastAngleMs -ge $recent
    $range = $d.LastRangeMs -ge $recent
    $out = @{ Mode = 'waiting' }
    if ($pos -and $angle -and $d.LastPairMs -ge $recent) {
        $out.Mode = 'paired'
        foreach ($key in $fields) { $out[$key] = $d.$key }
    } elseif ($pos -or $angle -or $range) {
        if ($pos) {
            $out.Mode = 'position'
            $out.X = $d.RawX
            $out.Y = $d.RawY
            $out.Z = $d.RawZ
        }
        if ($angle) {
            $out.Mode = if ($out.Mode -eq 'position') { 'unpaired' } else { 'angle' }
            $out.Azimuth = $d.RawAzimuth
            $out.Elevation = $d.RawElevation
            $out.Distance = $d.RawDistance
        } elseif ($range) {
            if ($out.Mode -eq 'waiting') { $out.Mode = 'range' }
            $out.Distance = $d.Range
        }
    } elseif ($d.LastFrameMs -lt 0 -or ($now - $d.LastFrameMs) -gt 3500) {
        $out.Mode = 'noFrame'
    } elseif ($latest -ge 0) {
        $out.Mode = 'stale'
    }
    $out
}

function Format-Reading($Value, [string]$Key) {
    if ($null -eq $Value) { return '--' }
    if ($Key -eq 'Distance') { return $Value.ToString('0.0000') }
    if ($Key -in 'Azimuth', 'Elevation') { return $Value.ToString('+0.00;-0.00;0.00') }
    $Value.ToString('+0.0000;-0.0000;0.0000')
}

function Start-Probe {
    $name = if ($Port) { $Port } else { Get-AdapterPort }
    if (!$name) { throw 'Select the A02 serial port with -Port COM7 (example).' }
    Open-Receiver $name
    Write-Output "$name  $BaudRate  8N1  RX only  |  XYZ and distance in m, angles in deg"
    $next = 200
    do {
        Start-Sleep -Milliseconds 20
        Read-Receiver
        $reading = Get-Reading
        if ($link.Clock.ElapsedMilliseconds -ge $next) {
            $values = foreach ($key in $fields) { "$key=$(Format-Reading $reading[$key] $key)" }
            Write-Output ("{0:HH:mm:ss.fff}  {1}  {2}  Pairs={3} Hz" -f (Get-Date), $reading.Mode, ($values -join '  '), $link.Rate)
            $next += 200
        }
    } while ($link.Clock.ElapsedMilliseconds -lt 1000 * $ProbeSeconds)
    $d = $link.Decoder
    Write-Output "Frames=$($d.Frames)  Pairs=$($d.Pairs)  CRC=$($d.CrcErrors)  Format=$($d.FormatErrors)"
}

function Set-Status([string]$Message, [string]$Color = '#7A90A2') {
    if ($ui.Status.Text -eq $Message) { return }
    $ui.Status.Text = $Message
    $ui.Status.ToolTip = $Message
    $ui.Light.Fill = $Color
}

function Show-Values([hashtable]$Reading) {
    foreach ($key in $fields) {
        $row = $cards[$key]
        $value = $Reading[$key]
        $formatted = Format-Reading $value $key
        if ($row.Value -eq $formatted) { continue }
        $row.Value = $formatted
        if ($null -eq $value) { $row.Detail = '暂无数据' }
        elseif ($key -eq 'Azimuth') { $row.Detail = '水平方向' }
        elseif ($key -eq 'Elevation') { $row.Detail = '垂直方向' }
        elseif ($key -eq 'Distance') { $row.Detail = '{0:0.00} cm' -f (100 * $value) }
        else { $row.Detail = '{0:+0.00;-0.00;0.00} cm' -f (100 * $value) }
    }
}

function Update-Readings {
    $r = Get-Reading
    Show-Values $r
    $d = $link.Decoder
    $ui.Counters.Text = "有效帧 $($d.Frames)    配对 $($d.Pairs) 组    CRC 错误 $($d.CrcErrors)    格式错误 $($d.FormatErrors)"
    $ui.Rate.Text = "定位  $($link.Rate) Hz"
    $warning = '#C57B13'
    switch ($r.Mode) {
        'paired'   { Set-Status '定位中   ·   坐标与角度已配对' '#008669' }
        'position' { Set-Status '收到坐标，等待角度数据' $warning }
        'angle'    { Set-Status '收到距离和角度，等待坐标数据' $warning }
        'unpaired' { Set-Status '坐标与角度未同步，当前分项显示各自最新读数' $warning }
        'range'    { Set-Status '仅收到测距，请检查遮挡或适当拉开两个模块的间距' $warning }
        'waiting'  { Set-Status 'A02 已连接，等待 T02 上电或配对' $warning }
        'stale'    { Set-Status '定位数据已中断，等待 T02 恢复信号' $warning }
        'noFrame'  {
            if ($link.Clock.ElapsedMilliseconds -lt 3500) { Set-Status '串口已打开，等待 A02 数据' }
            else { Set-Status '未收到有效数据，请检查串口、波特率和 A02 接线' $warning }
        }
    }
}

function Reset-View {
    $timer.Stop()
    Close-Receiver
    $ui.Ports.IsEnabled = $ui.Refresh.IsEnabled = $true
    $ui.Connect.Content = '连接'
    $window.Title = 'Follow-Me   |   T02 实时定位'
    $ui.Rate.Text = '定位  -- Hz'
    $ui.Counters.Text = ''
    Show-Values @{}
    Set-Status '已断开，选择 A02 串口后点击连接'
}

function Connect-View {
    $name = $ui.Ports.SelectedItem
    if (!$name) { Set-Status '请选择 A02 所连接的串口' '#C57B13'; return }
    try {
        Open-Receiver $name
        $window.Title = "Follow-Me   |   T02 实时定位   ·   $name"
        $ui.Connect.Content = '断开'
        $ui.Ports.IsEnabled = $ui.Refresh.IsEnabled = $false
        Update-Readings
        $timer.Start()
    } catch {
        $message = $_.Exception.GetBaseException().Message
        Reset-View
        Set-Status "$name 打开失败，请确认 FM Tool 等程序已释放串口。$message" '#C13E37'
    }
}

function Update-PortList {
    $previous = $ui.Ports.SelectedItem
    $names = [IO.Ports.SerialPort]::GetPortNames() | Sort-Object -Unique
    $ui.Ports.Items.Clear()
    foreach ($name in $names) { [void]$ui.Ports.Items.Add($name) }
    $preferred = if ($Port) { $Port.ToUpperInvariant() } else { Get-AdapterPort }
    if ($preferred -and $names -contains $preferred) {
        $ui.Ports.SelectedItem = $preferred
    } elseif ($previous -and $names -contains $previous) {
        $ui.Ports.SelectedItem = $previous
    }
    if (!$names) { Set-Status '没有可用串口，请接入 USB 转 TTL 后刷新' }
    elseif ($Port -and $names -notcontains $preferred) { Set-Status "未找到 $Port，请刷新或手动选择串口" }
    else { Set-Status '请选择 A02 所连接的串口并点击连接' }
}

function Initialize-Monitor {
    Add-Type -AssemblyName PresentationFramework, PresentationCore, WindowsBase, System.Data
    $xaml = [IO.File]::ReadAllText((Join-Path $PSScriptRoot 'FollowMeMonitor.xaml'))
    $script:window = [Windows.Markup.XamlReader]::Parse($xaml)
    $script:ui = @{}
    foreach ($key in 'Ports','Refresh','Connect','Rate','Light','Status','Settings','Counters') {
        $ui[$key] = $window.FindName($key)
    }
    $ui.Settings.Text = "只读     $BaudRate bps    ·    8N1    ·    超时 $StaleMs ms"
    # DataRowView notifies WPF of changed fields without replacing the card every tick.
    $table = [Data.DataTable]::new()
    foreach ($column in 'Caption','Unit','Value','Detail','Background','MainColor','CaptionColor') {
        [void]$table.Columns.Add($column, [string])
    }
    $script:cards = @{}
    $captions = 'X 轴','Y 轴','Z 轴','直线距离','方位角','俯仰角'
    for ($i = 0; $i -lt $fields.Count; $i++) {
        $key = $fields[$i]
        $row = $table.NewRow()
        $row.Caption = $captions[$i]
        $row.Unit = if ($i -lt 4) { 'm' } else { '°' }
        $row.Background = if ($key -eq 'Distance') { '#133B54' } else { '#FFFFFF' }
        $row.CaptionColor = if ($key -eq 'Distance') { '#C2E1EB' } else { '#4B657B' }
        $row.MainColor = switch ($key) {
            'Distance'  { '#FFFFFF' }
            'Azimuth'   { '#087C70' }
            'Elevation' { '#2368AC' }
            default     { '#122F46' }
        }
        $table.Rows.Add($row)
        $cards[$key] = $row
        $window.FindName($key).Content = $table.DefaultView[$i]
    }
    $script:timer = [Windows.Threading.DispatcherTimer]::new()
    $timer.Interval = [TimeSpan]::FromMilliseconds(33)
    $timer.Add_Tick({
        try { Read-Receiver; Update-Readings }
        catch {
            $message = $_.Exception.GetBaseException().Message
            Reset-View
            Set-Status "接收已停止，请检查 USB 后重新连接。$message" '#C13E37'
        }
    })
    $ui.Connect.Add_Click({ if ($link) { Reset-View } else { Connect-View } })
    $ui.Refresh.Add_Click({ Update-PortList })
    $window.Add_Closed({ $timer.Stop(); Close-Receiver })
    Reset-View
    Update-PortList
    if ($ui.Ports.SelectedItem) { Connect-View }
}

try {
    Add-Type -Path (Join-Path $PSScriptRoot 'FollowMeProtocol.cs')
    if ($MyInvocation.InvocationName -ne '.') {
        if ($ProbeSeconds) { Start-Probe }
        else {
            Initialize-Monitor
            [void]$window.ShowDialog()
        }
    }
} catch {
    if ($ProbeSeconds -or $MyInvocation.InvocationName -eq '.') { throw }
    Add-Type -AssemblyName PresentationFramework
    [void][Windows.MessageBox]::Show($_.Exception.Message, 'Follow-Me 启动失败')
} finally {
    Close-Receiver
}
