Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$script:Culture = [Globalization.CultureInfo]::InvariantCulture
$script:Number = '[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)'

function Convert-Number([string]$Value) {
    [decimal]::Parse($Value, $script:Culture)
}

function Read-StrokeOrderGCode([string[]]$Lines) {
    $operations = New-Object 'System.Collections.Generic.List[object]'
    $metric = $false
    $absolute = $false
    $pen = 'Unset'
    $x = $null
    $y = $null
    $hasDrawing = $false
    $lineNumber = 0
    foreach ($rawLine in $Lines) {
        $lineNumber++
        $line = ($rawLine -split ';', 2)[0].Trim().ToUpperInvariant()
        if (!$line) { continue }
        try {
            switch -Regex ($line) {
                '^G21$' { $metric = $true }
                '^G90$' { $absolute = $true }
                '^M5$' {
                    if ($pen -ne 'Up') {
                        $operations.Add([pscustomobject]@{ Kind = 'Up'; Line = $lineNumber })
                    }
                    $pen = 'Up'
                }
                '^M3\s*S90(?:\.0+)?$' {
                    if ($pen -ne 'Up' -or $null -eq $x -or $null -eq $y) {
                        throw 'M3 S90 requires the pen up and a known stroke start.'
                    }
                    $operations.Add([pscustomobject]@{ Kind = 'Down'; Line = $lineNumber })
                    $pen = 'Down'
                }
                '^G4\s*P([0-9]{1,5})$' {
                    $operations.Add([pscustomobject]@{
                        Kind = 'Wait'; Line = $lineNumber; Milliseconds = [int]$Matches[1]
                    })
                }
                '^G([01])(?=\s|[XYF]|$)(.*)$' {
                    $rapid = $Matches[1] -eq '0'
                    $words = $Matches[2].Trim()
                    if (!$metric -or !$absolute -or $pen -eq 'Unset') {
                        throw 'Set G21, G90 and M5 before moving.'
                    }
                    if ($rapid -and $pen -ne 'Up') { throw 'G0 requires the pen up.' }
                    $axes = @{}
                    while ($words) {
                        $word = [regex]::Match($words, "^([XYF])\s*($script:Number)")
                        if (!$word.Success -or $axes.ContainsKey($word.Groups[1].Value)) {
                            throw 'Expected unique X, Y or F words.'
                        }
                        $axes[$word.Groups[1].Value] = Convert-Number $word.Groups[2].Value
                        $words = $words.Substring($word.Length).TrimStart()
                    }
                    if ($axes.ContainsKey('F') -and $axes.F -le 0) { throw 'F must be positive.' }
                    if (!$axes.ContainsKey('X') -and !$axes.ContainsKey('Y')) {
                        throw 'Expected an XY target.'
                    }
                    if ($axes.ContainsKey('X')) { $x = $axes.X }
                    if ($axes.ContainsKey('Y')) { $y = $axes.Y }
                    if ($null -eq $x -or $null -eq $y) { throw 'The first target needs X and Y.' }
                    $drawing = $pen -eq 'Down'
                    $hasDrawing = $hasDrawing -or $drawing
                    $operations.Add([pscustomobject]@{
                        Kind = 'Move'; Line = $lineNumber; X = $x; Y = $y; Draw = $drawing
                    })
                }
                default { throw "Unsupported command: $line" }
            }
        } catch {
            throw "G-code line ${lineNumber}: $($_.Exception.Message)"
        }
    }
    if (!$hasDrawing -or $pen -ne 'Up') { throw 'The file must draw at least one line and finish with M5.' }
    $operations.ToArray()
}

function Get-PointDistanceSquared($Point, $Start, $End) {
    $dx = [double]($End.X - $Start.X)
    $dy = [double]($End.Y - $Start.Y)
    $px = [double]($Point.X - $Start.X)
    $py = [double]($Point.Y - $Start.Y)
    $lengthSquared = $dx * $dx + $dy * $dy
    $t = 0.0
    if ($lengthSquared -gt 0) {
        $t = [Math]::Min(1.0, [Math]::Max(0.0, ($px * $dx + $py * $dy) / $lengthSquared))
    }
    ($px - $t * $dx) * ($px - $t * $dx) + ($py - $t * $dy) * ($py - $t * $dy)
}

function Compress-Stroke([object[]]$Points, [double]$Tolerance) {
    # Iterative Ramer-Douglas-Peucker. Point 0 is the already visited start.
    $last = $Points.Count - 1
    $keep = New-Object 'bool[]' $Points.Count
    $keep[$last] = $true
    $pending = New-Object System.Collections.Stack
    $pending.Push(@(0, $last))
    while ($pending.Count) {
        $start, $end = $pending.Pop()
        $furthest = -1
        $maxDistance = $Tolerance * $Tolerance
        for ($i = $start + 1; $i -lt $end; $i++) {
            $distance = Get-PointDistanceSquared $Points[$i] $Points[$start] $Points[$end]
            if ($distance -gt $maxDistance) {
                $furthest = $i
                $maxDistance = $distance
            }
        }
        if ($furthest -ge 0) {
            $keep[$furthest] = $true
            $pending.Push(@($start, $furthest))
            $pending.Push(@($furthest, $end))
        }
    }
    for ($i = 1; $i -le $last; $i++) {
        if ($keep[$i]) { $Points[$i] }
    }
}

function New-CoreXYPlan([object[]]$Operations, [decimal]$OffsetX, [decimal]$OffsetY, [double]$SimplifyMm) {
    $mapped = foreach ($op in $Operations) {
        if ($op.Kind -ne 'Move') { $op; continue }
        $x = $op.X + $OffsetX
        $y = $op.Y + $OffsetY
        if ($x -lt 0 -or $x -gt 300 -or $y -lt 0 -or $y -gt 300) {
            throw "G-code line $($op.Line): target outside the STM32 protocol range 0..300 mm."
        }
        $x100 = [int][Math]::Round($x * 100, 0, [MidpointRounding]::AwayFromZero)
        $y100 = [int][Math]::Round($y * 100, 0, [MidpointRounding]::AwayFromZero)
        [pscustomobject]@{
            Kind = 'Move'; Line = $op.Line; Draw = $op.Draw; X = $x; Y = $y
            X100 = $x100; Y100 = $y100; Command = "G$x100,$y100"
        }
    }
    $previous = $null
    for ($i = 0; $i -lt $mapped.Count; $i++) {
        $op = $mapped[$i]
        if ($op.Kind -ne 'Move') { $op; continue }
        if ($op.Draw -and $SimplifyMm -gt 0) {
            $points = New-Object 'System.Collections.Generic.List[object]'
            $points.Add($previous)
            while ($i -lt $mapped.Count -and $mapped[$i].Kind -eq 'Move' -and $mapped[$i].Draw) {
                $points.Add($mapped[$i])
                $i++
            }
            $i--
            Compress-Stroke $points.ToArray() $SimplifyMm
            $previous = $mapped[$i]
        } else {
            $op
            $previous = $op
        }
    }
}

function Open-CoreXYPort([string]$PortName) {
    $port = New-Object System.IO.Ports.SerialPort($PortName, 115200, 'None', 8, 'One')
    $port.NewLine = "`n"
    $port.ReadTimeout = 100
    $port.WriteTimeout = 1000
    try {
        $port.Open()
        $port.DiscardInBuffer()
        $port
    } catch {
        $port.Dispose()
        throw
    }
}

function Read-FirmwareLine($Port) {
    try { $Port.ReadLine().Trim() }
    catch {
        if ($_.Exception.GetBaseException() -isnot [TimeoutException]) { throw }
    }
}

function Assert-FirmwareEvent([string]$Line) {
    if ($Line -match '^(?:POS (?:FAULT|CANCEL|REJECT|QUEUED LAST)|SERVO (?:REJECT|BUSY)|CMD REJECT|BT RX LOST|STOP:|BOUND HIT|WEB CAL REQUEST|HMI CAL REQUEST|=== COREXY BOOT)') {
        throw "STM32: $Line"
    }
}

function Wait-FirmwareReply($Port, [string]$Pattern, [int]$TimeoutMs, [switch]$Running) {
    $timer = [Diagnostics.Stopwatch]::StartNew()
    while ($timer.ElapsedMilliseconds -lt $TimeoutMs) {
        $line = Read-FirmwareLine $Port
        if (!$line) { continue }
        if ($Running) { Assert-FirmwareEvent $line }
        $reply = [regex]::Match($line, $Pattern)
        if ($reply.Success) { return $reply }
        if ($Running -and $line -match '^POS ACCEPT ') {
            throw "Unexpected motion while waiting: $line"
        }
    }
    throw "Timed out waiting for STM32 response matching $Pattern"
}

function Get-CoreXYStatus($Port) {
    $Port.WriteLine('V')
    [void](Wait-FirmwareReply $Port '^WEB PROTO V=1 CAL=1 XY=1 POS=1 STOP=1$' 4000)
    $state = Wait-FirmwareReply $Port '^WEB STATE CAL=(\d+) BUSY=(\d+) FAULT=(\d+) ENABLED=(\d+) XMAX=([0-9.]+)mm YMAX=([0-9.]+)mm(?: .*)?$' 2500
    $position = Wait-FirmwareReply $Port '^WEB POS VALID=([01])(?: |$)' 2500
    $Port.WriteLine('T?')
    [void](Wait-FirmwareReply $Port '^SERVO TARGET=\d+$' 2500)
    $pwm = Wait-FirmwareReply $Port '^SERVO US=(\d+) UP=(\d+) DOWN=(\d+)$' 2500
    [pscustomobject]@{
        Cal = [int]$state.Groups[1].Value; Busy = [int]$state.Groups[2].Value
        Fault = [int]$state.Groups[3].Value; Enabled = [int]$state.Groups[4].Value
        XMax = Convert-Number $state.Groups[5].Value; YMax = Convert-Number $state.Groups[6].Value
        PositionValid = $position.Groups[1].Value -eq '1'
        PulseUs = [int]$pwm.Groups[1].Value; UpUs = [int]$pwm.Groups[2].Value; DownUs = [int]$pwm.Groups[3].Value
    }
}

function Assert-CoreXYReady($Status, [object[]]$Operations, [int]$PenUpUs, [int]$PenDownUs) {
    if ($Status.Cal -ne 2 -or $Status.Busy -ne 0 -or $Status.Fault -ne 0 -or
        $Status.Enabled -ne 1 -or !$Status.PositionValid) {
        throw 'STM32 must be idle, calibrated, enabled and reporting a valid encoder position.'
    }
    if ($PenDownUs -ge $PenUpUs -or $Status.UpUs -ne $PenUpUs -or $Status.DownUs -ne $PenDownUs) {
        throw "Servo limits are UP=$($Status.UpUs) DOWN=$($Status.DownUs) us. They must match the measured limits supplied for this job."
    }
    foreach ($op in $Operations) {
        if ($op.Kind -eq 'Move' -and
            ($op.X -gt $Status.XMax -or $op.Y -gt $Status.YMax -or
             $op.X100 -gt $Status.XMax * 100 -or $op.Y100 -gt $Status.YMax * 100)) {
            throw "G-code line $($op.Line): target exceeds calibrated XY bounds."
        }
    }
}

function Wait-CoreXYDelay($Port, [int]$Milliseconds) {
    $timer = [Diagnostics.Stopwatch]::StartNew()
    while ($timer.ElapsedMilliseconds -lt $Milliseconds) {
        $line = Read-FirmwareLine $Port
        if (!$line) { continue }
        Assert-FirmwareEvent $line
        if ($line -match '^POS ACCEPT ') { throw "Unexpected motion during dwell: $line" }
    }
}

function Invoke-CoreXYPlot($Port, [object[]]$Plan, $Status, [int]$ServoSettleMs) {
    $finished = $false
    $previousTarget = $null
    try {
        foreach ($op in $Plan) {
            switch ($op.Kind) {
                'Wait' { Wait-CoreXYDelay $Port $op.Milliseconds }
                { $_ -eq 'Up' -or $_ -eq 'Down' } {
                    $command = if ($op.Kind -eq 'Up') { 'TU' } else { 'TD' }
                    $target = if ($op.Kind -eq 'Up') { $Status.UpUs } else { $Status.DownUs }
                    Write-Host "L$($op.Line) > $command"
                    $Port.WriteLine($command)
                    $pwm = Wait-FirmwareReply $Port '^SERVO US=(\d+) UP=(\d+) DOWN=(\d+)$' 2500 -Running
                    if ([int]$pwm.Groups[1].Value -ne $target -or
                        [int]$pwm.Groups[2].Value -ne $Status.UpUs -or
                        [int]$pwm.Groups[3].Value -ne $Status.DownUs) {
                        throw 'STM32 reported an unexpected servo target or changed limits.'
                    }
                    Wait-CoreXYDelay $Port $ServoSettleMs
                }
                'Move' {
                    if ($op.Command -eq $previousTarget) { continue }
                    Write-Host "L$($op.Line) > $($op.Command)"
                    $Port.WriteLine($op.Command)
                    $accepted = Wait-FirmwareReply $Port "^POS ACCEPT ID=(\d+) SRC=WEB/XY X=($script:Number)mm Y=($script:Number)mm$" 2500 -Running
                    if ((Convert-Number $accepted.Groups[2].Value) * 100 -ne $op.X100 -or
                        (Convert-Number $accepted.Groups[3].Value) * 100 -ne $op.Y100) {
                        throw 'STM32 accepted an unexpected XY target.'
                    }
                    $id = $accepted.Groups[1].Value
                    $done = Wait-FirmwareReply $Port "^POS DONE ID=$id ACTUAL X=($script:Number)mm Y=($script:Number)mm$" 40000 -Running
                    if ([Math]::Abs((Convert-Number $done.Groups[1].Value) * 100 - $op.X100) -gt 55 -or
                        [Math]::Abs((Convert-Number $done.Groups[2].Value) * 100 - $op.Y100) -gt 55) {
                        throw "STM32 position does not match the expected target: $($done.Value)"
                    }
                    $previousTarget = $op.Command
                    Write-Host "  $($done.Value)"
                }
            }
        }
        $finished = $true
    } finally {
        if (!$finished) {
            try { $Port.WriteLine('S') }
            catch { Write-Warning 'Failed to send S. Check the machine before resuming.' }
        }
    }
}

Export-ModuleMember -Function Read-StrokeOrderGCode, New-CoreXYPlan, Open-CoreXYPort, Get-CoreXYStatus, Assert-CoreXYReady, Invoke-CoreXYPlot
