$ErrorActionPreference = 'Stop'
Import-Module (Join-Path $PSScriptRoot 'CoreXY.GCode.psm1') -Force -DisableNameChecking

function Assert-Equal($Actual, $Expected) {
    if ($Actual -cne $Expected) { throw "Expected [$Expected], got [$Actual]." }
}

function Assert-Rejected([scriptblock]$Action, [string]$Message) {
    try {
        & $Action | Out-Null
    } catch {
        if ($_.Exception.Message -notmatch $Message) { throw }
        return
    }
    throw "Expected rejection matching $Message."
}

function New-SimulatedPort([int]$FaultOnMove = 0) {
    $port = [pscustomobject]@{
        Replies = New-Object 'System.Collections.Generic.Queue[string]'
        Sent = New-Object 'System.Collections.Generic.List[string]'
        NextId = 0; FaultOnMove = $FaultOnMove
    }
    $port | Add-Member -MemberType ScriptMethod -Name ReadLine -Value {
        if ($this.Replies.Count -gt 0) { return $this.Replies.Dequeue() }
        Start-Sleep -Milliseconds 5
        throw [TimeoutException]::new()
    }
    $port | Add-Member -MemberType ScriptMethod -Name WriteLine -Value {
        param([string]$Command)
        $this.Sent.Add($Command)
        $this.Replies.Enqueue($Command)
        switch -Regex ($Command) {
            '^V$' {
                $this.Replies.Enqueue('WEB PROTO V=1 CAL=1 XY=1 POS=1 STOP=1')
                $this.Replies.Enqueue('WEB STATE CAL=2 BUSY=0 FAULT=0 ENABLED=1 XMAX=163.67mm YMAX=145.29mm CTH=200 MTH=300 FEED=20')
                $this.Replies.Enqueue('WEB POS VALID=1 X=0.00mm Y=0.00mm')
            }
            '^T\?$' {
                $this.Replies.Enqueue('SERVO TARGET=40')
                $this.Replies.Enqueue('SERVO US=1900 UP=1900 DOWN=1500')
            }
            '^TU$' { $this.Replies.Enqueue('SERVO US=1900 UP=1900 DOWN=1500') }
            '^TD$' { $this.Replies.Enqueue('SERVO US=1500 UP=1900 DOWN=1500') }
            '^G(\d+),(\d+)$' {
                $culture = [Globalization.CultureInfo]::InvariantCulture
                $x = ([decimal]$Matches[1] / 100).ToString('0.00', $culture)
                $y = ([decimal]$Matches[2] / 100).ToString('0.00', $culture)
                $this.NextId++
                $this.Replies.Enqueue("POS ACCEPT ID=$($this.NextId) SRC=WEB/XY X=${x}mm Y=${y}mm")
                if ($this.FaultOnMove -eq $this.NextId) {
                    $this.Replies.Enqueue('POS FAULT BR=8')
                } else {
                    $this.Replies.Enqueue('POS DONE ID=999 ACTUAL X=0.00mm Y=0.00mm')
                    $this.Replies.Enqueue("POS DONE ID=$($this.NextId) ACTUAL X=${x}mm Y=${y}mm")
                }
            }
            '^S$' { $this.Replies.Enqueue('STOP: pending cleared') }
            default { throw "Unexpected command $Command" }
        }
    }
    $port
}

$sample = Join-Path $PSScriptRoot 'stroke-order-shi.gcode'
$sourceText = [IO.File]::ReadAllText($sample).Replace("`r`n", "`n")
$sha = [Security.Cryptography.SHA256]::Create()
try {
    $hash = [BitConverter]::ToString($sha.ComputeHash([Text.Encoding]::UTF8.GetBytes($sourceText)))
    Assert-Equal $hash.Replace('-', '').ToLowerInvariant() '19e05fcc017cd389e628b3fdbb376b95dccac8242034fc2529482281a7869945'
} finally {
    $sha.Dispose()
}
$lines = Get-Content -LiteralPath $sample -Encoding UTF8
$operations = @(Read-StrokeOrderGCode $lines)
$full = @(New-CoreXYPlan $operations 0 0 0)
$plan = @(New-CoreXYPlan $operations 0 0 0.15)
Assert-Equal @($full | Where-Object Kind -eq 'Move').Count 63
Assert-Equal @($plan | Where-Object Kind -eq 'Down').Count 2
Assert-Equal @($plan | Where-Object Kind -eq 'Move').Count 9
Assert-Equal (@(New-CoreXYPlan $operations 10.25 2 0.15 | Where-Object Kind -eq 'Move')[0].Command) 'G2025,1200'
Assert-Rejected { New-CoreXYPlan $operations -11 0 0 } 'outside the STM32 protocol range'
Assert-Rejected { Read-StrokeOrderGCode ($lines -replace '^G21', 'G20') } 'Unsupported command: G20'
Assert-Rejected { Read-StrokeOrderGCode ($lines -replace '^M3 S90', 'M3 S180') } 'Unsupported command: M3 S180'
Assert-Rejected { Read-StrokeOrderGCode ($lines -replace '^G1 X13.156', 'G0 X13.156') } 'G0 requires the pen up'

$port = New-SimulatedPort
$status = Get-CoreXYStatus $port
Assert-Equal ($port.Sent -join ' ') 'V T?'
Assert-Equal $status.PositionValid $true
Assert-Rejected { Assert-CoreXYReady $status $full 2375 500 } 'must match the measured limits'
Assert-Rejected { Assert-CoreXYReady $status @(New-CoreXYPlan $operations 160 0 0) 1900 1500 } 'exceeds calibrated XY bounds'
Assert-Equal ($port.Sent -join ' ') 'V T?'
Assert-CoreXYReady $status $full 1900 1500
Invoke-CoreXYPlot $port $plan $status 320
Assert-Equal ($port.Sent -join ' ') 'V T? TU G1000,1000 G1264,2072 TD G1991,2146 G2743,2146 TU G1928,2815 TD G1970,2904 G2000,2691 G1960,1190 TU G1000,1000'

$failed = New-SimulatedPort -FaultOnMove 3
$status = Get-CoreXYStatus $failed
Assert-Rejected { Invoke-CoreXYPlot $failed $plan $status 320 } 'POS FAULT BR=8'
Assert-Equal ($failed.Sent -join ' ') 'V T? TU G1000,1000 G1264,2072 TD G1991,2146 S'
Write-Host 'PASS: exact export, range and format validation, matched arrival IDs, pen order, and fault stop.'
